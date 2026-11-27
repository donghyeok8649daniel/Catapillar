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
    cameras = []
    failures = []

    class PairReader(socketserver.StreamRequestHandler):
        def handle(self):
            self.connection.settimeout(12)
            previous = -1
            try:
                while self.rfile.read(1) == b"N":
                    with available:
                        available.wait_for(lambda: newest[0] and newest[0][0] != previous, timeout=1)
                        item = newest[0]
                    if not item or item[0] == previous:
                        self.wfile.write(struct.pack("!QII", 0, 0, 0))
                        continue
                    previous, a, b = item
                    self.wfile.write(struct.pack("!QII", previous, len(a), len(b)))
                    self.wfile.write(a)
                    self.wfile.write(b)
            except (OSError, TimeoutError):
                pass

    class LocalServer(socketserver.ThreadingTCPServer):
        allow_reuse_address = True
        daemon_threads = True

    server = None
    def capture(sink, i):
        try:
            sample = sink.emit("pull-sample")
            if sample is None:
                return Gst.FlowReturn.EOS
            buf = sample.get_buffer()
            stamp = cameras[i].get_base_time() + buf.pts
            with queue_locks[i]:
                counts[i] += 1
                latest[i] = time.monotonic_ns()
                snapshots[i] = buf.copy()
                fifo[i].append((stamp, buf.copy()))
            ready.set()
            return Gst.FlowReturn.OK
        except Exception as error:
            failures.append(str(error))
            stop.set()
            return Gst.FlowReturn.ERROR

    def match():
        last_slot = -1
        try:
            while not stop.is_set():
                ready.wait()
                ready.clear()
                while not stop.is_set():
                    with queue_locks[0], queue_locks[1]:
                        if not fifo[0] or not fifo[1]:
                            break
                        ta, tb = fifo[0][0][0], fifo[1][0][0]
                        delta = ta + offset - tb
                        if abs(delta) > tolerance:
                            fifo[int(delta > 0)].popleft()
                            continue
                        pair = [q.popleft()[1] for q in fifo]
                    with available:
                        counts[2] += 1
                        counts[4] += int(abs(ta-tb) <= 10_000_000)
                    elapsed = max(ta, tb) - started
                    slot = elapsed * limit // Gst.SECOND
                    if slot <= last_slot:
                        continue
                    last_slot = slot
                    item = (elapsed, *(frame.extract_dup(0, frame.get_size()) for frame in pair))
                    with available:
                        newest[0] = item
                        counts[3] += 1
                        available.notify_all()
        except Exception as error:
            failures.append(str(error))
            stop.set()

    matcher = threading.Thread(target=match, name="stereo-matcher")
    try:
        server = LocalServer(("127.0.0.1", 18766), PairReader)
        threading.Thread(target=server.serve_forever, daemon=True).start()
        for i, key in enumerate(("CAM_A", "CAM_B")):
            device = os.environ[key]
            if not Path(device).exists():
                raise FileNotFoundError(device)
            cam = Gst.parse_launch(
                f'v4l2src device="{device}" ! image/jpeg,width=1280,height=720,framerate=30/1 '
                f'! jpegdec ! jpegenc quality={quality} ! appsink name=cap emit-signals=true '
                'sync=false max-buffers=1 drop=true')
            cameras.append(cam)
            cam.get_by_name("cap").connect("new-sample", capture, i)
        matcher.start()
        for p in cameras:
            if p.set_state(Gst.State.PLAYING) == Gst.StateChangeReturn.FAILURE:
                raise RuntimeError("Camera pipeline failed to start")
        prev = [0]*5
        clock = time.monotonic()
        prev_bytes = tailnet_tx_bytes()
        while not stop.wait(1):
            for p in cameras:
                msg = p.get_bus().pop_filtered(Gst.MessageType.ERROR | Gst.MessageType.EOS)
                if msg:
                    raise RuntimeError(str(msg.parse_error()) if msg.type == Gst.MessageType.ERROR else "EOS")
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
            if max(age) > 8:
                raise RuntimeError("Camera frames stalled")
            tx = tailnet_tx_bytes()
            mbps = None
            if tx is not None and prev_bytes is not None and tx >= prev_bytes:
                mbps = round((tx-prev_bytes)*8/period/1e6, 2)
            packet = dict(session=session, version=revision, quality=quality, transport="ssh",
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
        for p in cameras:
            p.set_state(Gst.State.NULL)
        if server:
            server.shutdown()
            server.server_close()


if __name__ == "__main__":
    main()
