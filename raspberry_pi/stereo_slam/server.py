"""Local HTTP UI, authenticated sensor ingress and bounded exports."""
import hmac
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import os
from pathlib import Path
import secrets
import threading
from urllib.parse import urlsplit

from .model import MAX_BODY, decode_packet, strict_json
from .runtime import Runtime

STATIC = Path(__file__).with_name("static")


def serve(config, host="127.0.0.1", port=8890, demo=False, seconds=0.):
    ui_token = os.environ.get("STEREO_UI_TOKEN") or secrets.token_urlsafe(24)
    sensor_token = os.environ.get("STEREO_SENSOR_TOKEN", "")
    if len(ui_token) < 24 or not ui_token.isascii():
        raise ValueError("STEREO_UI_TOKEN requires >=24 ASCII characters")
    if not demo and (len(sensor_token) < 24 or not sensor_token.isascii() or hmac.compare_digest(ui_token, sensor_token)):
        raise ValueError("Set a separate STEREO_SENSOR_TOKEN with >=24 ASCII characters")
    if demo and host not in ("localhost", "127.0.0.1", "::1"):
        raise ValueError("Anonymous demo UI must bind to loopback")
    runtime = Runtime(config, demo)

    class Handler(BaseHTTPRequestHandler):
        def setup(self):
            super().setup()
            self.connection.settimeout(6)

        def log_message(self, format, *args):
            pass

        def _auth(self, sensor=False):
            if demo and not sensor:
                return True
            expected = sensor_token if sensor else ui_token
            key = "X-Slam-Sensor-Token" if sensor else "X-Slam-Token"
            actual = self.headers.get(key, "")
            return bool(expected) and actual.isascii() and hmac.compare_digest(expected, actual)

        def _reply(self, status, body, content_type="application/json", filename=None, frame=None):
            if not isinstance(body, bytes):
                body = json.dumps(body, allow_nan=False).encode()
            self.send_response(status)
            self.send_header("Content-Type", content_type)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.send_header("X-Content-Type-Options", "nosniff")
            self.send_header("Referrer-Policy", "no-referrer")
            if filename:
                self.send_header("Content-Disposition", f'attachment; filename="{filename}"')
            if frame is not None:
                self.send_header("X-Slam-Frame-Seq", str(frame[0]))
                self.send_header("X-Slam-Source", frame[1] or "")
            self.end_headers()
            try:
                self.wfile.write(body)
            except (BrokenPipeError, ConnectionResetError):
                pass

        def do_GET(self):
            route = urlsplit(self.path).path
            static = {"/": "index.html", "/app.js": "app.js", "/app.css": "app.css"}
            if route in static:
                file = STATIC/static[route]
                mime = {".html": "text/html; charset=utf-8", ".js": "text/javascript; charset=utf-8", ".css": "text/css; charset=utf-8"}[file.suffix]
                return self._reply(200, file.read_bytes(), mime)
            if not self._auth():
                return self._reply(401, dict(error="UI token required"))
            if route == "/api/state":
                return self._reply(200, runtime.snapshot())
            if route in ("/frames/left.jpg", "/frames/right.jpg", "/frames/depth.jpg"):
                role = route.split("/")[-1].split(".")[0]
                with runtime.condition:
                    image = runtime.images.get(role)
                    identity = (getattr(runtime, "depth_seq", 0) if role == "depth" else runtime.seq, runtime.source_session)
                return self._reply(200, image, "image/jpeg", frame=identity) if image else self._reply(404, dict(error="Frame pending"))
            if route in ("/export/map.ply", "/export/trajectory.csv"):
                name = route.rsplit("/", 1)[-1]
                return self._reply(200, runtime.export(name), "application/octet-stream", name)
            return self._reply(404, dict(error="Unknown endpoint"))

        def do_POST(self):
            route = urlsplit(self.path).path
            sensor = route == "/api/ingest"
            if sensor and demo:
                return self._reply(409, dict(error="Demo owns its synthetic source"))
            if not self._auth(sensor):
                return self._reply(401, dict(error="Token required"))
            try:
                if self.headers.get("Transfer-Encoding"):
                    raise ValueError("Content-Length required")
                length = int(self.headers.get("Content-Length", "-1"))
                if not 0 < length <= (MAX_BODY if sensor else 1024):
                    return self._reply(413, dict(error="Body size invalid"))
                body = self.rfile.read(length)
                if len(body) != length:
                    raise ValueError("Incomplete request body")
                if sensor:
                    if self.headers.get_content_type() != "application/octet-stream":
                        raise ValueError("Binary stereo packet required")
                    packet = decode_packet(body)
                    runtime.ingest(packet)
                    return self._reply(202, dict(accepted_seq=packet.seq))
                if route == "/api/control":
                    if self.headers.get_content_type() != "application/json":
                        raise ValueError("JSON control required")
                    command = strict_json(body)
                    if set(command) != {"action"} or not isinstance(command["action"], str):
                        raise ValueError("Expected one action")
                    runtime.action(command["action"])
                    return self._reply(200, runtime.snapshot())
                return self._reply(404, dict(error="Unknown endpoint"))
            except (ValueError, KeyError, TypeError, OSError) as exc:
                return self._reply(422, dict(error=str(exc)))

    class Server(ThreadingHTTPServer):
        daemon_threads = True

    server = Server((host, port), Handler)
    runtime.start()
    print(f"Stereo SLAM UI http://{host}:{server.server_port}", flush=True)
    print("SIMULATION / synthetic rig" if demo else f"UI token {ui_token}", flush=True)
    if seconds:
        timer = threading.Timer(seconds, server.shutdown)
        timer.daemon = True
        timer.start()
    try:
        server.serve_forever(poll_interval=.1)
    except KeyboardInterrupt:
        pass
    finally:
        server.server_close()
        runtime.close()
