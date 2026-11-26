"""Headless stereo capture and paired RTP/JPEG transmission on wlan0."""
import collections
import base64
import fcntl
import ipaddress
import json
import os
from pathlib import Path
import signal
import socket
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


def wlan_address(sock):
    request = struct.pack("256s", b"wlan0")
    return socket.inet_ntoa(fcntl.ioctl(sock.fileno(), 0x8915, request)[20:24])


def main():
    Gst.init(None)
    receiver_file = Path.home()/".config/catapillar/receiver-ip"
    def destination():
        value = receiver_file.read_text().strip() if receiver_file.exists() else os.environ["LAPTOP_IP"]
        return str(ipaddress.IPv4Address(value))
    peer = destination()
    quality = int(os.environ["JPEG_QUALITY"])
    tolerance = int(os.environ["SKEW_MS"]) * 1_000_000
    offset = int(os.environ["OFFSET_A_MS"]) * 1_000_000
    limit = int(os.environ["PAIR_HZ"])
    transport = os.environ.get("MEDIA_TRANSPORT", "rtp")
    if transport not in ("rtp", "ssh"):
        raise ValueError("Unknown media transport")
    if not (1 <= quality <= 100 and 1 <= limit <= 30 and tolerance > 0):
        raise ValueError("Invalid camera settings")
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    local = wlan_address(sock)
    sock.bind((local, 0))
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
    cameras, senders, sources = [], [], []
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
                    if transport == "ssh":
                        item = (elapsed, *(frame.extract_dup(0, frame.get_size()) for frame in pair))
                        with available:
                            newest[0] = item
                            counts[3] += 1
                            available.notify_all()
                        continue
                    if any(src.get_property("current-level-buffers") >= 2 for src in sources):
                        continue
                    for src, frame in zip(sources, pair):
                        out = frame.copy_deep()
                        out.pts = out.dts = elapsed
                        if src.emit("push-buffer", out) != Gst.FlowReturn.OK:
                            raise RuntimeError("RTP output stopped")
                    with available:
                        counts[3] += 1
        except Exception as error:
            failures.append(str(error))
            stop.set()

    matcher = threading.Thread(target=match, name="stereo-matcher")
    try:
        if transport == "ssh":
            server = LocalServer(("127.0.0.1", 18766), PairReader)
            threading.Thread(target=server.serve_forever, daemon=True).start()
        for i, key in enumerate(("CAM_A", "CAM_B")):
            device = os.environ[key]
            if not Path(device).exists():
                raise FileNotFoundError(device)
            sender = Gst.parse_launch(
                f'appsrc name=src is-live=true format=time max-buffers=2 '
                f'caps="image/jpeg,width=1280,height=720,framerate={limit}/1" '
                f'! rtpjpegpay timestamp-offset=0 perfect-rtptime=false '
                f'! udpsink host={peer} bind-address={local} port={5000+2*i} sync=false async=false')
            if transport == "rtp":
                senders.append(sender)
                sources.append(sender.get_by_name("src"))
            cam = Gst.parse_launch(
                f'v4l2src device="{device}" ! image/jpeg,width=1280,height=720,framerate=30/1 '
                f'! jpegdec ! jpegenc quality={quality} ! appsink name=cap emit-signals=true '
                'sync=false max-buffers=1 drop=true')
            cameras.append(cam)
            cam.get_by_name("cap").connect("new-sample", capture, i)
        matcher.start()
        for p in senders + cameras:
            if p.set_state(Gst.State.PLAYING) == Gst.StateChangeReturn.FAILURE:
                raise RuntimeError("Camera or RTP pipeline failed to start")
        prev = [0]*5
        clock = time.monotonic()
        prev_bytes = int(Path("/sys/class/net/wlan0/statistics/tx_bytes").read_text())
        while not stop.wait(1):
            for p in cameras + senders:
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
            if wlan_address(sock) != local:
                raise RuntimeError("wlan0 address changed")
            if destination() != peer:
                raise RuntimeError("Laptop receiver address changed")
            tx = int(Path("/sys/class/net/wlan0/statistics/tx_bytes").read_text())
            wireless = Path("/proc/net/wireless").read_text().splitlines()
            signal_dbm = next((float(r.split()[3]) for r in wireless if "wlan0:" in r), None)
            packet = dict(session=session, version=revision, pi=local, quality=quality, transport=transport,
                          offset_ms=offset//1000000, skew_ms=tolerance//1000000,
                          rates=[round((v-w)/period,2) for v,w in zip(current,prev)],
                          capture_age_ms=[round(x*1000) for x in age],
                          wlan_mbps=round((tx-prev_bytes)*8/period/1e6,2), signal_dbm=signal_dbm,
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
        for p in cameras + senders:
            p.set_state(Gst.State.NULL)
        sock.close()
        if server:
            server.shutdown()
            server.server_close()


if __name__ == "__main__":
    main()
