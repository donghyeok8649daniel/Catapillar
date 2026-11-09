"""Single-producer ingestion and an isolated, explicitly activated SLAM owner."""
from collections import deque
from datetime import datetime, timezone
from pathlib import Path
import threading
import time
import uuid

from .calibration import Calibration
from .dataset import DatasetWriter
from .sync import IMUBuffer


class Runtime:
    def __init__(self, config, demo=False):
        self.config, self.demo = config, demo
        self.calibration = Calibration.load(config["calibration"]) if config["calibration"] else None
        self.condition = threading.Condition(threading.RLock())
        self.stop_event = threading.Event()
        self.thread = None
        self.source_session = None
        self.retired_sessions = deque(maxlen=64)
        self.seq, self.left_t, self.right_t, self.last_ingress = 0, None, None, None
        self.last_timestamp_kind = None
        self.pending = None
        self.epoch = 0
        self.buffer = self._new_buffer()
        self.tracking_requested = demo
        self.state = "DEMO" if demo else "WAITING"
        self.error = None
        self.result = None
        self.last_result = None
        self.images = {}
        self.stats = dict(received=0, processed=0, skipped=0, rejected=0, map_updates=0)
        self.latest_imu = None
        self.writer = None
        self.last_recording = None
        self.backend = None
        self.run_directory = None

    def _new_buffer(self):
        return IMUBuffer(self.config["max_imu_gap_sec"], offset=self.calibration.offset if self.calibration else 0.)

    def readiness(self):
        checks = self.calibration.readiness() if self.calibration else dict(stereo=False, imu_extrinsics=False, timing=False, imu_noise=False)
        checks["native_bridge"] = bool(self.config["bridge_executable"] and Path(self.config["bridge_executable"]).is_file())
        checks["vocabulary"] = bool(self.config["orb_vocabulary"] and Path(self.config["orb_vocabulary"]).is_file())
        return checks

    def start(self):
        target = self._demo_loop if self.demo else self._loop
        self.thread = threading.Thread(target=target, name="stereo-slam", daemon=True)
        self.thread.start()

    def ingest(self, packet):
        now = time.perf_counter()
        with self.condition:
            if packet.skew_ms > self.config["max_stereo_skew_ms"]:
                self.stats["rejected"] += 1
                raise ValueError("Stereo timestamp skew exceeds configured limit")
            if packet.session != self.source_session:
                if packet.session in self.retired_sessions:
                    raise ValueError("Retired source session")
                if self.last_ingress is not None and now-self.last_ingress < 2:
                    raise ValueError("Another source is active; stop it and wait two seconds")
                if self.source_session:
                    self.retired_sessions.append(self.source_session)
                    self.tracking_requested = False
                    if self.writer:
                        self.writer.close()
                        self.writer = None
                self.source_session, self.seq, self.left_t, self.right_t = packet.session, 0, None, None
                self.pending, self.result, self.last_result = None, None, None
                self.images.pop("depth", None)
                self.depth_seq = None
                self.buffer = self._new_buffer()
                self.epoch += 1
                self.error = None
                self.state = "DEMO" if self.demo else "PREVIEW"
            if packet.seq <= self.seq or self.left_t is not None and (packet.left_t <= self.left_t or packet.right_t <= self.right_t):
                raise ValueError("Repeated/reversed source sequence or camera timestamp")
            if self.seq and packet.timestamp_kind != self.last_timestamp_kind:
                raise ValueError("Timestamp provenance changed within a source session")
            try:
                self.buffer.append(packet.imu)
            except ValueError as exc:
                self.error = str(exc)
                self.tracking_requested = False
                self.state = "ERROR"
                self.epoch += 1
                self.buffer = self._new_buffer()
            self.seq, self.left_t, self.right_t = packet.seq, packet.left_t, packet.right_t
            self.last_ingress, self.last_timestamp_kind = now, packet.timestamp_kind
            self.images["left"], self.images["right"] = packet.left, packet.right
            self.latest_imu = dict(t=packet.imu[-1].t, accel=list(packet.imu[-1].accel), gyro=list(packet.imu[-1].gyro))
            self.imu_rate = 1/(packet.imu[-1].t-packet.imu[-2].t) if len(packet.imu) > 1 else getattr(self, "imu_rate", None)
            if self.pending is not None:
                self.stats["skipped"] += 1
            self.pending = (packet, now)
            self.stats["received"] += 1
            self.skew_ms = packet.skew_ms
            if not self.tracking_requested:
                self.buffer.discard_before(packet.left_t-.1)
            if self.writer:
                try:
                    self.writer.write(packet)
                except (OSError, ValueError) as exc:
                    self.error = f"Recording stopped: {exc}"
                    self.writer.close()
                    self.writer = None
            self.condition.notify_all()

    def action(self, action):
        with self.condition:
            if action == "record_start":
                if self.writer is None:
                    self.writer = DatasetWriter(self.config["runs_directory"])
                    self.last_recording = str(self.writer.path)
            elif action == "record_stop":
                if self.writer:
                    self.writer.close()
                    self.writer = None
            elif action in ("start", "reset"):
                if not self.demo and not all(self.readiness().values()):
                    raise ValueError("Complete the calibration checklist and configure ORB-SLAM3 before tracking")
                if not self.demo and self.last_timestamp_kind == "host_read_midpoint" and not self.config["allow_experimental_host_timestamps"]:
                    raise ValueError("Host USB timestamps require explicit allow_experimental_host_timestamps for experimental use")
                self.epoch += 1
                self.buffer = self._new_buffer()
                self.result, self.last_result = None, None
                self.images.pop("depth", None)
                self.depth_seq = None
                self.tracking_requested, self.error = True, None
                self.state = "DEMO" if self.demo else "INITIALIZING"
            elif action == "pause":
                self.tracking_requested = False
                self.epoch += 1
                self.state = "PAUSED"
            else:
                raise ValueError("Unknown UI action")
            self.condition.notify_all()

    def snapshot(self):
        now = time.perf_counter()
        with self.condition:
            age = None if self.last_ingress is None else now-self.last_ingress
            pose_age = None if self.last_result is None else now-self.last_result
            state = self.state
            if age is None:
                state = "WAITING"
            elif age > 1 or self.tracking_requested and pose_age is not None and pose_age > 1:
                state = "STALE"
            return dict(mode="simulation" if self.demo or self.last_timestamp_kind == "demo" else "hardware", state=state, error=self.error,
                tracking_requested=self.tracking_requested, source_session=self.source_session, seq=self.seq,
                source_timestamp=self.left_t, timestamp_kind=self.last_timestamp_kind,
                receive_age_ms=None if age is None else round(age*1000, 1),
                pose_age_ms=None if pose_age is None else round(pose_age*1000, 1),
                stereo_skew_ms=getattr(self, "skew_ms", None), imu=self.latest_imu,
                imu_rate_hz=getattr(self, "imu_rate", None),
                calibration=self.readiness(), stats=self.stats.copy(), result=self.result,
                recording=self.writer is not None, recording_path=self.last_recording,
                run_directory=self.run_directory, depth_seq=getattr(self, "depth_seq", None),
                experimental_timestamps=self.last_timestamp_kind == "host_read_midpoint")

    def export(self, kind):
        with self.condition:
            result = self.result or {}
            if kind == "map.ply":
                points = result.get("points", [])
                header = f"ply\nformat ascii 1.0\ncomment camera-world coordinates in metres\nelement vertex {len(points)}\nproperty float x\nproperty float y\nproperty float z\nend_header\n"
                return (header+"".join(" ".join(map(str, p))+"\n" for p in points)).encode()
            if kind == "trajectory.csv":
                lines = ["# optimized active-map camera keyframe positions; metres\n", "timestamp,x,y,z\n"]
                lines += [f"{k['t']},{k['p'][0]},{k['p'][1]},{k['p'][2]}\n" for k in result.get("keyframes", [])]
                return "".join(lines).encode()
            raise ValueError("Unknown export")

    def _loop(self):
        from .backend import ORBBackend
        backend, engine_epoch, last_t = None, -1, None
        try:
            while not self.stop_event.is_set():
                with self.condition:
                    requested, epoch = self.tracking_requested, self.epoch
                if backend is not None and (not requested or epoch != engine_epoch):
                    backend.close()
                    backend, self.backend, last_t = None, None, None
                if not requested:
                    self.stop_event.wait(.05)
                    continue
                try:
                    if backend is None:
                        stamp = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ")
                        directory = Path(self.config["runs_directory"]).resolve()/f"slam-{stamp}-{uuid.uuid4().hex[:8]}"
                        directory.mkdir(parents=True, exist_ok=False)
                        with self.condition:
                            self.run_directory = str(directory)
                        backend = ORBBackend(self.config, self.calibration, directory, stop_event=self.stop_event)
                        self.backend, engine_epoch = backend, epoch
                        continue
                    with self.condition:
                        if self.pending is None:
                            self.condition.wait(.05)
                            continue
                        packet, arrived = self.pending
                        if time.perf_counter()-arrived > self.config["max_processing_age_sec"]:
                            self.pending = None
                            self.stats["skipped"] += 1
                            continue
                        if packet.timestamp_kind == "host_read_midpoint" and not self.config["allow_experimental_host_timestamps"]:
                            raise ValueError("USB host timestamps require explicit experimental configuration")
                        if not self.buffer.samples:
                            self.condition.wait(.05)
                            continue
                        begin = last_t if last_t is not None else max(self.buffer.samples[0].t, packet.left_t-.03)
                        if self.buffer.samples[-1].t < packet.left_t or begin >= packet.left_t:
                            self.condition.wait(.02)
                            continue
                        samples = self.buffer.interval(begin, packet.left_t)
                        self.pending = None
                    event, depth = backend.process_frame(packet, samples, self.config["depth_preview"])
                    with self.condition:
                        if engine_epoch != self.epoch or not self.tracking_requested:
                            continue
                        self.result, self.last_result = event, time.perf_counter()
                        self.stats["processed"] += 1
                        self.stats["map_updates"] += int(event.get("map_changed", False))
                        self.state = "TRACKING" if event["pose_valid"] and event["imu_initialized"] else "VISUAL_INITIALIZING" if event["pose_valid"] else "LOST" if event["tracking_state"] >= 3 else "INITIALIZING"
                        last_t = packet.left_t
                        self.buffer.discard_before(last_t)
                        if depth:
                            self.images["depth"], self.depth_seq = depth, packet.seq
                except Exception as exc:
                    with self.condition:
                        self.error, self.state = str(exc), "ERROR"
                        self.tracking_requested = False
                        self.epoch += 1
        finally:
            if backend is not None:
                backend.close()

    def _demo_loop(self):
        from .demo import Demo
        demo = Demo()
        observed_epoch = self.epoch
        deadline = time.perf_counter()
        while not self.stop_event.is_set():
            with self.condition:
                if self.epoch != observed_epoch:
                    if self.tracking_requested:
                        demo.reset_map()
                    observed_epoch = self.epoch
            packet, result, depth = demo.next()
            self.ingest(packet)
            with self.condition:
                if self.tracking_requested:
                    self.result, self.last_result = result, time.perf_counter()
                    self.images["depth"], self.depth_seq = depth, packet.seq
                    self.state = "DEMO"
                    self.stats["processed"] += 1
                self.pending = None
                self.buffer.discard_before(packet.left_t)
            deadline = max(deadline+.1, time.perf_counter())
            self.stop_event.wait(max(0, deadline-time.perf_counter()))

    def close(self):
        self.stop_event.set()
        with self.condition:
            self.condition.notify_all()
            if self.writer:
                self.writer.close()
                self.writer = None
        if self.thread:
            self.thread.join(timeout=15)
            if self.thread.is_alive() and self.backend is not None:
                self.backend.process.terminate()
                self.thread.join(timeout=12)
