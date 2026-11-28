"""Windows localhost dashboard for Catapillar stereo video and Pi telemetry over Tailscale SSH."""
import argparse
import base64
from contextlib import contextmanager
from collections import OrderedDict, deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import queue
from pathlib import Path
import subprocess
import shlex
import struct
import threading
import time
from urllib.parse import parse_qs, urlsplit


if __package__:
    from .display_roll import DisplayRoll
    from .crop_semantics import CropSemantics, split_for_time
else:
    from display_roll import DisplayRoll
    from crop_semantics import CropSemantics, split_for_time


SSH = ("ssh", "-T", "-o", "BatchMode=yes", "-o", "StrictHostKeyChecking=yes",
       "-o", "ConnectTimeout=5", "-o", "ServerAliveInterval=3", "-o", "ServerAliveCountMax=2")


class Monitor:
    def __init__(self, roll_weights=None, crop_hz=4., notch_hz=None):
        self.lock = threading.Lock()
        self.pair_ready = threading.Condition(self.lock)
        self.sequence = 0
        self.decoded_total = [0, 0]
        self.crop_recorder = None
        self.motion = None
        self.semantics = CropSemantics(roll_weights,crop_hz)
        self.roll = DisplayRoll(self.semantics,crop_hz if notch_hz is None else notch_hz)
        self.connections = set()
        self.telemetry = {}
        self.status_time = 0
        self.pipeline_errors = [0, 0]
        self.previews = [None, None]
        self.pair_total = self.stalls = 0
        self.max_gap = 0
        self.reset()

    def reset(self):
        self.frames = [b"", b""]
        self.frame_bits = [0,0]
        self.preview_bit = self.pair_bit = self.display_bit = 0
        self.decoded = [deque(maxlen=300), deque(maxlen=300)]
        self.waiting = [OrderedDict(), OrderedDict()]
        self.latest_display = self.latest_pair = None
        self.pair_sequence = 0
        self.complete = deque(maxlen=300)
        self.gaps = deque(maxlen=300)

    def frame(self, channel, key, jpeg):
        now = time.monotonic()
        with self.lock:
            self.frames[channel] = jpeg
            bit = int(self.roll.display_inverted)
            self.frame_bits[channel] = bit
            self.decoded[channel].append(now)
            self.decoded_total[channel] += 1
            if key is None:
                self.latest_display = (b"", jpeg) if channel else (jpeg, b"")
                self.display_bit = bit
                self.sequence += 1
                self.pair_ready.notify_all()
                return
            other = self.waiting[1-channel]
            if key in other:
                counterpart = other.pop(key)
                self.latest_pair = (counterpart, jpeg) if channel else (jpeg, counterpart)
                self.latest_display = self.latest_pair
                self.pair_bit = self.display_bit = bit
                self.sequence += 1
                self.pair_sequence = self.sequence
                self.pair_ready.notify_all()
                if self.complete:
                    gap = now-self.complete[-1]
                    self.gaps.append((now, gap))
                    self.stalls += int(gap >= .1)
                    self.max_gap = max(self.max_gap, gap)
                self.pair_total += 1
                self.complete.append(now)
            else:
                pending = self.waiting[channel]
                pending[key] = jpeg
                while len(pending) > 120:
                    pending.popitem(last=False)

    @contextmanager
    def ssh_process(self, args, **options):
        with self.lock:
            proc = subprocess.Popen([*SSH, *args], stdout=subprocess.PIPE,
                                    stderr=subprocess.DEVNULL, **options)
            self.connections.add(proc)
        try:
            yield proc
        finally:
            with self.lock:
                self.connections.discard(proc)
            proc.kill()
            proc.communicate()

    def reconnect(self):
        with self.lock:
            for proc in self.connections:
                proc.kill()
            self.connections.clear()
            self.status_time = 0

    def motor_log_loop(self, login):
        # Follow new MCU acknowledgements only. Log timestamps and frame timestamps are both on Pi.
        while True:
            try:
                with self.ssh_process([login, "tail -n 0 -F --sleep-interval=.05 ~/.local/state/catapillar/motor.jsonl"]) as proc:
                    for line in proc.stdout:
                        try:
                            self.motion.command(json.loads(line))
                        except (KeyError, ValueError, TypeError, OverflowError):
                            continue
            except OSError:
                pass
            time.sleep(1)

    def telemetry_loop(self, login):
        # mtime changes only on publication. A stalled service cannot replay its last heartbeat.
        remote = """import os,time,pathlib,json,subprocess
p=pathlib.Path('/run/catapillar-camera-'+os.environ['USER']+'/status.json')
unit='catapillar-camera@'+os.environ['USER']
last=None; check=0; health={}
while True:
 if time.monotonic()>=check:
  fields=subprocess.check_output(['systemctl','show',unit,'-p','SubState','-p','NRestarts'],text=True)
  health=dict(line.split('=',1) for line in fields.splitlines() if '=' in line)
  check=time.monotonic()+2
 try:
  ts=p.stat().st_mtime
  if time.time()-ts>4: raise FileNotFoundError
  if ts!=last:
   value=json.loads(p.read_text());value['service']=health
   print(json.dumps(value),flush=True);last=ts
 except FileNotFoundError:
  print(json.dumps(dict(session=None,service=health,previews=[None,None])),flush=True)
  time.sleep(1)
 time.sleep(.35)
"""
        while True:
            try:
                with self.ssh_process([login, "python3 -u -c "+shlex.quote(remote)]) as proc:
                    for line in proc.stdout:
                        packet = json.loads(line)
                        images = [base64.b64decode(s) if s else None for s in packet.pop("previews")]
                        with self.lock:
                            if proc not in self.connections:
                                break
                            if self.telemetry.get("session") != packet["session"]:
                                self.reset()
                                self.pipeline_errors = [0, 0]
                                self.pair_total = self.stalls = 0
                                self.max_gap = 0
                            self.previews = images
                            self.preview_bit = int(self.roll.display_inverted)
                            self.telemetry, self.status_time = packet, time.monotonic()
            except (OSError, ValueError, KeyError):
                pass
            time.sleep(1)

    def status(self):
        now = time.monotonic()
        with self.lock:
            def age(series):
                return round((now-series[-1])*1000) if series else None
            return dict(motion=self.motion.status() if self.motion else None,
                        roll_object_detector=self.semantics.states["yolo"], vision=self.semantics.status(),
                        orientation=self.roll.orientation(), notch_hz=self.roll.notch.hz,
                        display_inverted=self.roll.display_inverted, pi=self.telemetry, heartbeat_ms=round((now-self.status_time)*1000)
                        if self.status_time else None,
                        fps=[sum(now-t < 2 for t in s)/2 for s in self.decoded],
                        age_ms=[age(s) for s in self.decoded],
                        pairs_hz=sum(now-t < 2 for t in self.complete)/2,
                        pair_age_ms=age(self.complete), errors=self.pipeline_errors.copy(),
                        decoded_total=self.decoded_total.copy(), total_pairs=self.pair_total, stalls=self.stalls, max_gap_ms=round(self.max_gap*1000),
                        gap_ms=round(1000*max((v for t,v in self.gaps if now-t<10), default=0)))


def stream_ssh_pairs(proc, monitor):
    import cv2
    import numpy as np

    pending = queue.Queue(maxsize=4)
    timed = monitor.telemetry.get("motion_timestamps")
    session = object()
    if monitor.motion:
        monitor.motion.reset()

    def decode():
        reference_camera, last_reference = None, 0.
        while True:
            item = pending.get()
            if item is None:
                return
            key, images, stamps = item
            if monitor.crop_recorder:
                monitor.crop_recorder.submit(key, images, time.monotonic(), monitor.telemetry.get("session"))
            valid = []
            roll_inputs = {}
            observations = []
            for channel, jpeg in enumerate(images):
                if not jpeg:
                    continue
                try:
                    frame = cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_REDUCED_COLOR_2)
                except cv2.error:
                    frame = None
                if frame is None:
                    with monitor.lock:
                        monitor.pipeline_errors[channel] += 1
                else:
                    if monitor.motion and stamps and stamps[channel]:
                        observations.append((channel, stamps[channel]*1e-9, frame))
                    stamp = (stamps[channel] if stamps and stamps[channel] else key)*1e-9
                    monitor.semantics.submit(channel,frame,stamp,session,key*1e-9)
                    roll_inputs[channel] = (frame,stamp)
                    valid.append((channel, jpeg))
            now = time.monotonic()
            if roll_inputs and reference_camera not in roll_inputs and now-last_reference >= .5:
                reference_camera = next(iter(roll_inputs))
            if reference_camera in roll_inputs:
                frame,stamp = roll_inputs[reference_camera]
                monitor.roll.submit(reference_camera,frame,stamp,session,split_for_time(key*1e-9)=="train")
                last_reference = now
            if observations:
                monitor.motion.submit(observations, monitor.telemetry.get("boot_id"))
            for channel, jpeg in valid:
                monitor.frame(channel, key if len(valid) == 2 else None, jpeg)

    def request():
        proc.stdin.write(b"M" if timed else b"F")
        proc.stdin.flush()

    worker = threading.Thread(target=decode, name="stereo-jpeg-decode", daemon=True)
    worker.start()
    try:
        request()
        while True:
            header = proc.stdout.read(16)
            if len(header) != 16:
                break
            key, left_size, right_size = struct.unpack("!QII", header)
            stamps = None
            if timed:
                data = proc.stdout.read(16)
                if len(data) != 16:
                    break
                stamps = struct.unpack("!QQ", data)
            elif monitor.telemetry.get("motion_timestamps"):
                break  # Reopen with timestamp metadata after discovery.
            if not left_size and not right_size:
                request()
                continue
            images = []
            for size in (left_size, right_size):
                if size > 4194304:
                    raise ValueError("Invalid JPEG length")
                jpeg = proc.stdout.read(size)
                if len(jpeg) != size:
                    raise OSError("Interrupted pair")
                images.append(jpeg)
            try:
                request()
            finally:
                # Preserve the fully received pair even if the next request fails.
                pending.put((key, images, stamps))
    finally:
        pending.put(None)
        worker.join()


def receive_ssh_pairs(monitor, login):
    while True:
        try:
            with monitor.ssh_process(["-W", "127.0.0.1:18766", login], stdin=subprocess.PIPE) as proc:
                stream_ssh_pairs(proc, monitor)
        except (OSError, ValueError, IndexError, KeyError, subprocess.SubprocessError):
            pass
        time.sleep(1)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--ssh", required=True, help="Pi SSH login and hostname")
    parser.add_argument("--port", type=int, default=8765)
    parser.add_argument("--roll-weights", type=Path, help="Local YOLO detection weights for background estimation")
    parser.add_argument("--crop-hz", type=float, default=4., help="Target crop batches per second per camera")
    parser.add_argument("--notch-hz", type=float, help="Roll rate notch frequency (default: crop cadence, 0: bypass)")
    parser.add_argument("--stereo-calibration", type=Path)
    parser.add_argument("--crop-log", type=Path)
    parser.add_argument("--motion-calibration", type=Path, help="Per-camera floor calibration and optional measured motor model")
    parser.add_argument("--calibration-left", choices=("A", "B"))
    args = parser.parse_args()
    if args.roll_weights and not args.roll_weights.is_file():
        parser.error("Roll detector weights file not found")
    if not 0 < args.crop_hz <= 30 or (args.notch_hz is not None and not 0 <= args.notch_hz < 15):
        parser.error("Crop rate must be in (0,30] Hz and notch in [0,15) Hz")
    monitor = Monitor(args.roll_weights,args.crop_hz,args.notch_hz)
    monitor.semantics.start()
    if args.motion_calibration:
        from laptop.motion_fusion import MotionFusion
        monitor.motion = MotionFusion(args.motion_calibration)
        threading.Thread(target=monitor.motion.run, name="motion-kalman", daemon=True).start()
        threading.Thread(target=monitor.motor_log_loop, args=(args.ssh,), name="motor-history", daemon=True).start()
    if any((args.stereo_calibration, args.crop_log, args.calibration_left)):
        if not all((args.stereo_calibration, args.crop_log, args.calibration_left)):
            parser.error("Specify stereo calibration, its reference channel, and a new crop log path together")
        from laptop.crop_recorder import CropRecorder
        monitor.crop_recorder = CropRecorder(args.stereo_calibration, args.crop_log, args.calibration_left)
    threading.Thread(target=monitor.roll.run, name="display-roll", daemon=True).start()
    threading.Thread(target=monitor.telemetry_loop, args=(args.ssh,), daemon=True).start()
    threading.Thread(target=receive_ssh_pairs, args=(monitor, args.ssh), daemon=True).start()
    with ThreadingHTTPServer(("127.0.0.1", args.port), dashboard_handler(monitor,args)) as server:
        server.serve_forever()


def dashboard_handler(monitor, args):
    html = Path(__file__).with_name("status_ui.html").read_bytes()

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *args):
            pass
        def do_POST(self):
            if self.path not in ("/reconnect","/upright-reference"):
                self.send_error(404)
                return
            if (self.headers.get("X-Dashboard-Action") != self.path[1:] or
                    self.headers.get("Host") not in (f"127.0.0.1:{args.port}", f"localhost:{args.port}")):
                self.send_error(403)
                return
            if self.path == "/reconnect":
                monitor.reconnect()
            elif time.monotonic()-monitor.roll.live <= .5:
                monitor.roll.anchor.set()
            else:
                self.send_error(409,"Waiting for reliable camera motion")
                return
            self.send_response(204)
            self.end_headers()

        def do_GET(self):
            url = urlsplit(self.path)
            route = url.path
            query = parse_qs(url.query)
            bit = None
            if route == "/":
                body, mime = html, "text/html; charset=utf-8"
            elif route in ("/pair", "/display"):
                try:
                    after = int(query.get("after", ["0"])[0])
                except ValueError:
                    self.send_error(400)
                    return
                with monitor.pair_ready:
                    if route == "/pair":
                        ready = monitor.pair_ready.wait_for(
                            lambda: monitor.latest_pair and monitor.pair_sequence != after, timeout=2)
                        if ready:
                            seq, (left, right) = monitor.pair_sequence, monitor.latest_pair
                            bit = monitor.pair_bit
                    else:
                        ready = monitor.pair_ready.wait_for(
                            lambda: monitor.latest_display and monitor.sequence != after, timeout=2)
                        if ready:
                            seq, (left, right) = monitor.sequence, monitor.latest_display
                            bit = monitor.display_bit
                if not ready:
                    self.send_response(204)
                    self.send_header("Cache-Control", "no-store")
                    self.end_headers()
                    return
                body = struct.pack("!I", len(left)) + left + right
                mime = "application/octet-stream"
            elif route == "/status":
                body, mime = json.dumps(dict(monitor.status(), ssh_target=args.ssh)).encode(), "application/json"
            elif route in ("/A.jpg", "/B.jpg", "/preview-A.jpg", "/preview-B.jpg"):
                with monitor.lock:
                    channel = int(route.endswith("B.jpg"))
                    if route.startswith("/preview-"):
                        body,bit = monitor.previews[channel],monitor.preview_bit
                    else:
                        body,bit = monitor.frames[channel],monitor.frame_bits[channel]
                if not body:
                    self.send_error(503); return
                mime = "image/jpeg"
            else:
                self.send_error(404); return
            self.send_response(200)
            if bit is not None:
                self.send_header("X-Frame-Inverted", str(bit))
            if route in ("/pair", "/display"):
                self.send_header("X-Pair-Sequence", str(seq))
            self.send_header("Content-Type", mime)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)
    return Handler



if __name__ == "__main__":
    main()
