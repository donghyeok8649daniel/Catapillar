"""Headless stereo capture and paired JPEG delivery through a loopback SSH forward."""
import collections
import base64
import json
import os
from pathlib import Path
import signal
import socketserver
import struct
import subprocess
import threading
import time
import uuid

import gi
import cv2
import numpy as np
gi.require_version("Gst", "1.0")
from gi.repository import Gst


def tailnet_tx_bytes():
    try:
        return int(Path("/sys/class/net/tailscale0/statistics/tx_bytes").read_text())
    except (OSError, ValueError):
        return None


def main():
    Gst.init(None)
    quality = int(os.environ["JPEG_QUALITY"])
    tolerance = int(os.environ["SKEW_MS"]) * 1_000_000
    offset = int(os.environ["OFFSET_A_MS"]) * 1_000_000
    limit = int(os.environ["PAIR_HZ"])
    if not (1 <= quality <= 100 and 1 <= limit <= 30 and tolerance > 0):
        raise ValueError("Invalid camera settings")
    revision = subprocess.check_output(["git", "rev-parse", "--short", "HEAD"], text=True).strip()
    session = str(uuid.uuid4())
    boot_id = Path("/proc/sys/kernel/random/boot_id").read_text().strip()
    started = time.monotonic_ns()
    stop = threading.Event()
    signal.signal(signal.SIGTERM, lambda *_: stop.set())
    fifo = [collections.deque(maxlen=4), collections.deque(maxlen=4)]
    counts = [0, 0, 0, 0, 0]
    latest = [0, 0]
    snapshots = [None, None]
    queue_locks = [threading.Lock(), threading.Lock()]
    ready = threading.Event()
    available = threading.Condition()
    newest = [None]
    workers = []
    failures = []

    class PairReader(socketserver.StreamRequestHandler):
        def handle(self):
            self.connection.settimeout(12)
            previous = -1
            try:
                while (command := self.rfile.read(1)) in (b"N", b"F", b"M"):
                    def has_frame():
                        item = newest[0]
                        return item and item[0] != previous and (command != b"N" or (item[1] and item[2]))

                    with available:
                        item = newest[0] if available.wait_for(has_frame, timeout=1) else None
                    if not item or item[0] == previous:
                        self.wfile.write(struct.pack("!QII", 0, 0, 0))
                        if command == b"M":
                            self.wfile.write(bytes(16))
                        continue
                    previous, a, b, stamps = item
                    self.wfile.write(struct.pack("!QII", previous, len(a), len(b)))
                    if command == b"M":
                        self.wfile.write(struct.pack("!QQ", *stamps))
                    self.wfile.write(a)
                    self.wfile.write(b)
            except (OSError, TimeoutError):
                pass

    class LocalServer(socketserver.ThreadingTCPServer):
        allow_reuse_address = True
        daemon_threads = True

    server = None
    def capture(sink, i, cam):
        try:
            sample = sink.emit("pull-sample")
            if sample is None:
                return Gst.FlowReturn.EOS
            buf = sample.get_buffer()
            stamp = cam.get_base_time() + buf.pts
            with queue_locks[i]:
                counts[i] += 1
                latest[i] = time.monotonic_ns()
                snapshots[i] = buf.copy()
                fifo[i].append((stamp, buf.copy()))
            ready.set()
            return Gst.FlowReturn.OK
        except Exception as error:
            print(f"Camera {i} capture error: {error}", flush=True)
            return Gst.FlowReturn.ERROR

    def run_camera(i, device):
        while not stop.is_set():
            cam = sink = handler = None
            try:
                if not Path(device).exists():
                    raise FileNotFoundError(device)
                cam = Gst.parse_launch(
                    f'v4l2src device="{device}" ! image/jpeg,width=1280,height=720,framerate=30/1 '
                    f'! jpegdec ! jpegenc quality={quality} ! appsink name=cap emit-signals=true '
                    'sync=false max-buffers=1 drop=true')
                sink = cam.get_by_name("cap")
                handler = sink.connect("new-sample", capture, i, cam)
                opened = time.monotonic_ns()
                if cam.set_state(Gst.State.PLAYING) == Gst.StateChangeReturn.FAILURE:
                    raise RuntimeError("Camera failed to start")
                bus = cam.get_bus()
                while not stop.is_set():
                    msg = bus.timed_pop_filtered(Gst.SECOND // 4, Gst.MessageType.ERROR | Gst.MessageType.EOS)
                    if msg:
                        raise RuntimeError(msg.parse_error() if msg.type == Gst.MessageType.ERROR else "EOS")
                    with queue_locks[i]:
                        last = latest[i] or opened
                    if time.monotonic_ns() - last > 8_000_000_000:
                        raise RuntimeError("Camera stalled")
            except Exception as error:
                print(f"Camera {'AB'[i]} ({device}): {error}", flush=True)
            finally:
                if cam is not None:
                    cam.set_state(Gst.State.NULL)
                    if sink is not None and handler:
                        sink.disconnect(handler)
                with queue_locks[i]:
                    fifo[i].clear()
                    latest[i] = 0
                    snapshots[i] = None
                ready.set()
            stop.wait(1)

    def match():
        last_slot = -1
        try:
            while not stop.is_set():
                ready.wait()
                ready.clear()
                while not stop.is_set():
                    with queue_locks[0], queue_locks[1]:
                        if fifo[0] and fifo[1]:
                            ta, tb = fifo[0][0][0], fifo[1][0][0]
                            delta = ta + offset - tb
                            if abs(delta) > tolerance:
                                fifo[int(delta > 0)].popleft()
                                continue
                            frames = [q.popleft()[1] for q in fifo]
                            elapsed = max(ta, tb) - started
                            stamps = (ta, tb)
                            paired = True
                        else:
                            i = 0 if fifo[0] else 1
                            if not fifo[i] or time.monotonic_ns() - latest[1-i] < 250_000_000:
                                break
                            stamp, frame = fifo[i].pop()
                            fifo[i].clear()
                            frames = [None, None]
                            frames[i] = frame
                            elapsed = stamp - started
                            stamps = (0, stamp) if i else (stamp, 0)
                            paired = False
                    if paired:
                        with available:
                            counts[2] += 1
                            counts[4] += int(abs(ta-tb) <= 10_000_000)
                    slot = elapsed * limit // Gst.SECOND
                    if slot <= last_slot:
                        continue
                    last_slot = slot
                    item = (elapsed, *(frame.extract_dup(0, frame.get_size()) if frame is not None else b"" for frame in frames), stamps)
                    with available:
                        newest[0] = item
                        counts[3] += int(paired)
                        available.notify_all()
        except Exception as error:
            failures.append(str(error))
            stop.set()

    matcher = threading.Thread(target=match, name="stereo-matcher")
    try:
        server = LocalServer(("127.0.0.1", 18766), PairReader)
        threading.Thread(target=server.serve_forever, daemon=True).start()
        matcher.start()
        for i, key in enumerate(("CAM_A", "CAM_B")):
            worker = threading.Thread(target=run_camera, args=(i, os.environ[key]), name=key)
            worker.start()
            workers.append(worker)
        prev = [0]*5
        clock = time.monotonic()
        prev_bytes = tailnet_tx_bytes()
        while not stop.wait(1):
            now = time.monotonic()
            period = now - clock
            captured, seen, images = [], [], []
            for i, channel_lock in enumerate(queue_locks):
                with channel_lock:
                    captured.append(counts[i])
                    seen.append(latest[i])
                    images.append(snapshots[i])
            with available:
                current = captured + counts[2:]
            age = [(now-v/1e9 if v else now-started/1e9) for v in seen]
            tx = tailnet_tx_bytes()
            mbps = None
            if tx is not None and prev_bytes is not None and tx >= prev_bytes:
                mbps = round((tx-prev_bytes)*8/period/1e6, 2)
            packet = dict(session=session, version=revision, quality=quality, transport="ssh", motion_timestamps=True, boot_id=boot_id,
                          offset_ms=offset//1000000, skew_ms=tolerance//1000000,
                          rates=[round((v-w)/period,2) for v,w in zip(current,prev)],
                          capture_age_ms=[round(x*1000) for x in age],
                          tailnet_mbps=mbps,
                          uptime_s=round(now-started/1e9), imu=None, encoder=None)
            packet["cpu_temp_c"] = int(Path("/sys/class/thermal/thermal_zone0/temp").read_text()) / 1000
            # Low-rate maintenance previews remain available even when no pair matches.
            packet["previews"] = []
            for buf in images:
                small = None
                if buf is not None:
                    frame = cv2.imdecode(np.frombuffer(buf.extract_dup(0, buf.get_size()), np.uint8),
                                         cv2.IMREAD_REDUCED_COLOR_4)
                    if frame is not None:
                        ok, jpg = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, 45])
                        if ok:
                            small = base64.b64encode(jpg).decode()
                packet["previews"].append(small)
            directory = Path(os.environ["RUNTIME_DIRECTORY"])
            temporary = directory/"status.tmp"
            temporary.write_text(json.dumps(packet))
            temporary.replace(directory/"status.json")
            clock, prev, prev_bytes = now, current, tx
        if failures:
            raise RuntimeError(failures[0])
    finally:
        stop.set()
        ready.set()
        if matcher.ident is not None:
            matcher.join()
        for worker in workers:
            worker.join()
        if server:
            server.shutdown()
            server.server_close()


if __name__ == "__main__":
    main()
