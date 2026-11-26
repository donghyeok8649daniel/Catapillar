"""Windows localhost dashboard for Catapillar RTP/JPEG and Pi telemetry."""
import argparse
import base64
from collections import OrderedDict, deque
import ctypes as C
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import os
import queue
from pathlib import Path
import shutil
import subprocess
import shlex
import struct
import threading
import time


class Monitor:
    def __init__(self):
        self.lock = threading.Lock()
        self.telemetry = {}
        self.status_time = 0
        self.pipeline_errors = [0, 0]
        self.previews = [None, None]
        self.pair_total = self.stalls = 0
        self.max_gap = 0
        self.reset()

    def reset(self):
        self.frames = [b"", b""]
        self.decoded = [deque(maxlen=300), deque(maxlen=300)]
        self.waiting = [OrderedDict(), OrderedDict()]
        self.complete = deque(maxlen=300)
        self.gaps = deque(maxlen=300)

    def frame(self, channel, key, jpeg):
        now = time.monotonic()
        with self.lock:
            self.frames[channel] = jpeg
            self.decoded[channel].append(now)
            other = self.waiting[1-channel]
            if key in other:
                del other[key]
                if self.complete:
                    gap = now-self.complete[-1]
                    self.gaps.append((now, gap))
                    self.stalls += int(gap >= .1)
                    self.max_gap = max(self.max_gap, gap)
                self.pair_total += 1
                self.complete.append(now)
            else:
                pending = self.waiting[channel]
                pending[key] = now
                while len(pending) > 120:
                    pending.popitem(last=False)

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
                with subprocess.Popen(["ssh", "-T", "-o", "BatchMode=yes", "-o", "StrictHostKeyChecking=yes",
                                       "-o", "ConnectTimeout=4", "-o", "ServerAliveInterval=3",
                                       "-o", "ServerAliveCountMax=2", login,
                                       "python3 -u -c "+shlex.quote(remote)], stdout=subprocess.PIPE,
                                      stderr=subprocess.DEVNULL) as proc:
                    for line in proc.stdout:
                        packet = json.loads(line)
                        images = [base64.b64decode(s) if s else None for s in packet.pop("previews")]
                        with self.lock:
                            if self.telemetry.get("session") != packet["session"]:
                                self.reset()
                                self.pipeline_errors = [0, 0]
                                self.pair_total = self.stalls = 0
                                self.max_gap = 0
                            self.previews = images
                            self.telemetry, self.status_time = packet, time.monotonic()
            except (OSError, ValueError, KeyError):
                pass
            time.sleep(1)

    def status(self):
        now = time.monotonic()
        with self.lock:
            def age(series):
                return round((now-series[-1])*1000) if series else None
            return dict(pi=self.telemetry, heartbeat_ms=round((now-self.status_time)*1000)
                        if self.status_time else None,
                        fps=[sum(now-t < 2 for t in s)/2 for s in self.decoded],
                        age_ms=[age(s) for s in self.decoded],
                        pairs_hz=sum(now-t < 2 for t in self.complete)/2,
                        pair_age_ms=age(self.complete), errors=self.pipeline_errors.copy(),
                        total_pairs=self.pair_total, stalls=self.stalls, max_gap_ms=round(self.max_gap*1000),
                        gap_ms=round(1000*max((v for t,v in self.gaps if now-t<10), default=0)))


class Receiver:
    """Observe RTP frame boundaries and copy only small decoded preview JPEGs."""
    def __init__(self, monitor, address):
        exe = shutil.which("gst-launch-1.0.exe")
        if not exe:
            raise RuntimeError("Add the GStreamer bin directory to PATH")
        folder = Path(exe).parent
        self.dll_dir = os.add_dll_directory(str(folder))
        self.gst = C.CDLL(str(next(folder.glob("*gstreamer-1.0-0.dll"))))
        ptr = C.c_void_p
        def bind(name, result, *args):
            f = getattr(self.gst, name)
            f.argtypes, f.restype = args, result
            return f
        bind("gst_init", None, ptr, ptr)(None, None)
        parse = bind("gst_parse_launch", ptr, C.c_char_p, ptr)
        element = bind("gst_bin_get_by_name", ptr, ptr, C.c_char_p)
        pad = bind("gst_element_get_static_pad", ptr, ptr, C.c_char_p)
        callback = C.CFUNCTYPE(C.c_int, ptr, ptr, ptr)
        probe = bind("gst_pad_add_probe", C.c_ulong, ptr, C.c_int, callback, ptr, ptr)
        buffer = bind("gst_pad_probe_info_get_buffer", ptr, ptr)
        extract = bind("gst_buffer_extract", C.c_size_t, ptr, C.c_size_t, ptr, C.c_size_t)
        size = bind("gst_buffer_get_size", C.c_size_t, ptr)
        self.set_state = bind("gst_element_set_state", C.c_int, ptr, C.c_int)
        self.refs, self.pipelines = [], []

        def hooks(i):
            key, sequence, valid, complete = None, 0, False, False
            header = C.create_string_buffer(20)
            def packet(_, info, user):
                nonlocal key, sequence, valid, complete
                if extract(buffer(info), 0, header, 20) != 20:
                    valid = complete = False
                    return 1
                h = header.raw
                stamp = int.from_bytes(h[4:8], "big")
                seq = int.from_bytes(h[2:4], "big")
                # Fixed-header RTP/JPEG emitted by this sender.
                valid = ((h[0] == 128 and h[13:16] == bytes(3)) if key != stamp
                         else valid and seq == (sequence+1) % 65536)
                complete = valid and bool(h[1] & 128)
                if h[1] & 128 and not valid:
                    with monitor.lock:
                        monitor.pipeline_errors[i] += 1
                key, sequence = stamp, seq
                return 1
            def preview(_, info, user):
                if complete:
                    b = buffer(info)
                    out = C.create_string_buffer(size(b))
                    extract(b, 0, out, len(out))
                    monitor.frame(i, key, out.raw)
                return 1
            return callback(packet), callback(preview)

        for i in range(2):
            description = (f'udpsrc name=input address={address} port={5000+2*i} reuse=false '
                           'caps="application/x-rtp,media=video,encoding-name=JPEG,payload=26,clock-rate=90000" '
                           '! rtpjpegdepay ! jpegdec ! videoscale ! video/x-raw,width=480,height=270 '
                           '! jpegenc name=preview quality=65 ! fakesink sync=false')
            p = parse(description.encode(), None)
            if not p:
                raise RuntimeError("GStreamer pipeline unavailable")
            self.pipelines.append(p)
            for name, func in zip((b"input", b"preview"), hooks(i)):
                self.refs.append(func)
                if not probe(pad(element(p,name), b"src"), 16, func, None, None):
                    raise RuntimeError("GStreamer frame monitor unavailable")
            if not self.set_state(p, 4):
                raise RuntimeError(f"Cannot receive UDP port {5000+2*i}")


def stream_ssh_pairs(proc, monitor):
    import cv2
    import numpy as np

    pending = queue.Queue(maxsize=4)

    def decode():
        while True:
            item = pending.get()
            if item is None:
                return
            key, images = item
            for channel, jpeg in enumerate(images):
                try:
                    frame = cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_REDUCED_COLOR_2)
                except cv2.error:
                    frame = None
                if frame is None:
                    with monitor.lock:
                        monitor.pipeline_errors[channel] += 1
                else:
                    monitor.frame(channel, key, jpeg)

    def request():
        proc.stdin.write(b"N")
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
            if not left_size and not right_size:
                request()
                continue
            images = []
            for size in (left_size, right_size):
                if not 0 < size <= 4194304:
                    raise ValueError("Invalid JPEG length")
                jpeg = proc.stdout.read(size)
                if len(jpeg) != size:
                    raise OSError("Interrupted pair")
                images.append(jpeg)
            try:
                request()
            finally:
                # Preserve the fully received pair even if the next request fails.
                pending.put((key, images))
    finally:
        pending.put(None)
        worker.join()


def receive_ssh_pairs(monitor, login):
    # A single outstanding request bounds backlog on congested hotspots.
    # Discover wlan0 through mDNS SSH, then force the media connection to its Wi-Fi address.
    options = ["ssh", "-T", "-o", "BatchMode=yes", "-o", "StrictHostKeyChecking=yes",
               "-o", "ConnectTimeout=4", "-o", "ServerAliveInterval=3", "-o", "ServerAliveCountMax=2"]
    user, host = login.rsplit("@", 1)
    while True:
        proc = None
        try:
            addresses = subprocess.check_output(options+[login, "ip -j -4 addr show wlan0"],
                                                timeout=8, stderr=subprocess.DEVNULL)
            peer = json.loads(addresses)[0]["addr_info"][0]["local"]
            proc = subprocess.Popen(options+["-o", "HostKeyAlias="+host, "-W", "127.0.0.1:18766",
                                             user+"@"+peer], stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                    stderr=subprocess.DEVNULL)
            stream_ssh_pairs(proc, monitor)
        except (OSError, ValueError, IndexError, KeyError, subprocess.SubprocessError):
            pass
        finally:
            if proc:
                proc.kill()
                proc.communicate()
        time.sleep(1)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--bind", required=True, help="Laptop Wi-Fi IPv4")
    parser.add_argument("--ssh", required=True, help="Pi SSH login and hostname")
    parser.add_argument("--transport", choices=("ssh","rtp"), default="ssh")
    parser.add_argument("--port", type=int, default=8765)
    args = parser.parse_args()
    monitor = Monitor()
    threading.Thread(target=monitor.telemetry_loop, args=(args.ssh,), daemon=True).start()
    receiver = None
    if args.transport == "rtp":
        receiver = Receiver(monitor, args.bind)
    else:
        threading.Thread(target=receive_ssh_pairs,args=(monitor,args.ssh),daemon=True).start()
    html = Path(__file__).with_name("status_ui.html").read_bytes()

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *args):
            pass
        def do_GET(self):
            route = self.path.split("?")[0]
            if route == "/":
                body, mime = html, "text/html; charset=utf-8"
            elif route == "/status":
                body, mime = json.dumps(monitor.status()).encode(), "application/json"
            elif route in ("/A.jpg", "/B.jpg", "/preview-A.jpg", "/preview-B.jpg"):
                with monitor.lock:
                    source = monitor.previews if route.startswith("/preview-") else monitor.frames
                    body = source[int(route.endswith("B.jpg"))]
                if not body:
                    self.send_error(503); return
                mime = "image/jpeg"
            else:
                self.send_error(404); return
            self.send_response(200)
            self.send_header("Content-Type", mime)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)
    try:
        ThreadingHTTPServer(("127.0.0.1", args.port), Handler).serve_forever()
    finally:
        if receiver:
            for p in receiver.pipelines:
                receiver.set_state(p, 1)


if __name__ == "__main__":
    main()
