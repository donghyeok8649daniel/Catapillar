"""Local web UI and 50 Hz host loop. Default execution is simulation only."""
from __future__ import annotations

import argparse
import hmac
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import math
import multiprocessing as mp
import os
from pathlib import Path
import queue
import secrets
import signal
import threading
import time
from urllib.parse import parse_qs, urlsplit

from .config import load_config
from .clock import monotonic
from .control import RobotController
from .hardware import SimPair, imu_worker, next_deadline
from .vision import camera_worker, demo_camera_worker, detector_worker

STATIC = Path(__file__).with_name("static")


def strict_json(data):
    def pairs(items):
        result = {}
        for k, v in items:
            if k in result:
                raise ValueError("Duplicate JSON key")
            result[k] = v
        return result
    def invalid(x):
        raise ValueError("Nonfinite JSON value")
    value = json.loads(data, object_pairs_hook=pairs, parse_constant=invalid)
    if type(value) is not dict:
        raise ValueError("JSON object required")
    return value


class Runtime:
    def __init__(self, config, *, hardware=False, allow_motors=False, token=None, range_token=None):
        self.config, self.hardware, self.allow_motors = config, hardware, allow_motors
        self.token, self.range_token = token or secrets.token_urlsafe(24), range_token
        if (len(self.token) < 24 or not self.token.isascii()
                or (range_token and (len(range_token) < 24 or not range_token.isascii() or range_token == self.token))):
            raise ValueError("UI token >=24 characters; range sensor needs a DIFFERENT >=24 character token")
        if not hardware and config["motors"]["kinematics"] is None:
            config["motors"]["kinematics"] = [[.08, 0], [0, .35]]  # SIMULATION ONLY, never saved.
        self.core = RobotController(config, demo=not hardware)
        self.lock, self.stop_event = threading.RLock(), threading.Event()
        self.jpeg, self.analysis_jpeg, self.errors, self.imu_info = {}, {}, {}, {}
        self.workers, self.queues = [], []
        self.worker_stop, self.loop_thread = None, None
        self.started = monotonic()
        self.demo_target_roll, self.demo_roll, self.demo_pitch = 0., 0., 0.
        self.demo_grade, self.demo_obstacle = 0., False
        self.demo_previous = None
        self.frame_counter, self.last_preview = 0, -math.inf
        self.demo_obstacle_flag = None
        self.backend = None
        if hardware:
            from .motors import SerialPair
            self.backend = SerialPair(config["motors"])
        else:
            self.backend = SimPair()

    def start(self):
        context = mp.get_context("spawn")
        self.worker_stop = context.Event()
        if self.hardware:
            incoming = context.Queue(maxsize=4) if self.config["vision"]["yolo"] else None
            self.inference_input = incoming
            specs = [(imu_worker, (self.config["imu"],))]
            specs += [(camera_worker, (role, cfg, self.config["vision"])) for role, cfg in self.config["cameras"].items()]
            if incoming is not None:
                specs.append((detector_worker, (self.config["vision"], incoming)))
            for function, prefix in specs:
                output = context.Queue(maxsize=4)
                args = prefix + ((output, incoming, self.worker_stop) if function is camera_worker else (output, self.worker_stop))
                process = context.Process(target=function, args=args, daemon=True)
                self.queues.append(output)
                process.start()
                self.workers.append(process)
        else:
            self.demo_obstacle_flag = context.Value("b", False)
            output = context.Queue(maxsize=4)
            process = context.Process(target=demo_camera_worker, args=(output, self.worker_stop, self.demo_obstacle_flag), daemon=True)
            self.queues.append(output)
            process.start()
            self.workers.append(process)
        self.loop_thread = threading.Thread(target=self._loop, name="tank-control", daemon=True)
        self.loop_thread.start()

    def _message(self, message):
        kind = message.get("kind")
        if kind == "imu":
            self.core.imu(message["accel"], message["gyro"], message["timestamp"])
            self.imu_info = {k: v for k, v in message.items() if k not in ("accel", "gyro")}
        elif kind == "frame":
            self.jpeg[message["role"]] = message["jpeg"]
            current = self.core.frames.setdefault(message["role"], {})
            current.update({k: v for k, v in message.items() if k != "jpeg"})
            if message.get("synthetic"):
                self.analysis_jpeg[message["role"]] = message["jpeg"]
            self.errors.pop(message["role"], None)
        elif kind == "detection":
            self.analysis_jpeg[message["role"]] = message["jpeg"]
            current = self.core.frames.setdefault(message["role"], {})
            current.update({k: v for k, v in message.items() if k not in ("jpeg", "kind")})
        elif kind in ("imu_error", "camera_error", "vision_error"):
            self.errors[message.get("role", kind)] = message.get("error", "unknown worker error")

    def _demo(self, now):
        from .attitude import exp_q, multiply, rotation
        import numpy as np
        dt = .02 if self.demo_previous is None else max(.001, min(.1, now-self.demo_previous))
        self.demo_previous = now
        old_roll, old_pitch = self.demo_roll, self.demo_pitch
        self.demo_roll += max(-.9*dt, min(.9*dt, self.demo_target_roll-self.demo_roll))
        self.demo_pitch += max(-.2*dt, min(.2*dt, self.demo_grade-self.demo_pitch))
        q = multiply(exp_q(np.array([0., self.demo_pitch, 0.])), exp_q(np.array([self.demo_roll, 0., 0.])))
        pitch_rate = (self.demo_pitch-old_pitch)/dt
        self.core.imu(rotation(q).T[:, 2], [math.degrees((self.demo_roll-old_roll)/dt),
                      math.degrees(pitch_rate*math.cos(self.demo_roll)),
                      math.degrees(-pitch_rate*math.sin(self.demo_roll))], now)
        self.frame_counter += 1
        for role in ("front", "rear"):
            self.core.range_sample(role, .3 if self.demo_obstacle else 3., self.frame_counter, now)

    def _loop(self):
        deadline = monotonic()
        try:
            while not self.stop_event.is_set():
                now = monotonic()
                with self.lock:
                    if not self.hardware:
                        self._demo(now)
                    for output in self.queues:
                        for _ in range(8):
                            try:
                                self._message(output.get_nowait())
                            except queue.Empty:
                                break
                    self.backend.poll(now)
                    commands = self.core.tick(now, self.backend.measured(), self.backend.problem(now))
                    if self.core.arm_requested:
                        self.backend.send(commands, now)
                    else:
                        self.backend.stop()
                finished = monotonic()
                deadline = next_deadline(deadline, finished)
                self.stop_event.wait(deadline-finished)
        except Exception as exc:
            with self.lock:
                self.errors["control"] = str(exc)
                self.core.stop("control_exception")
            self.stop_event.set()
        finally:
            self.backend.stop()

    def state(self):
        now = monotonic()
        with self.lock:
            result = self.core.snapshot()
            result.update(uptime_s=now-self.started, hardware=self.hardware, allow_motors=self.allow_motors,
                cameras={role: dict(self.core.frames.get(role, {}),
                    fresh=0 <= now-self.core.frames.get(role, {}).get("timestamp", -math.inf) < .6,
                    detection_fresh=0 <= now-self.core.frames.get(role, {}).get("detection_timestamp", -math.inf) < 1.5,
                    base_rotation_deg=cfg["rotation_deg"]) for role, cfg in self.config["cameras"].items()},
                backend=self.backend.snapshot(), errors=self.errors.copy(), imu=self.imu_info.copy(),
                imu_fresh=0 <= now-self.core.attitude.get("timestamp", -math.inf) < .12,
                ranges=self.core.ranges.copy(), geofence_m=self.config["control"]["geofence_m"])
            return result

    def request(self, route, data):
        now = monotonic()
        with self.lock:
            if self.stop_event.is_set() and route != "/api/stop":
                raise ValueError("Application is shutting down; no new control request")
            if route == "/api/stop":
                self.core.stop("operator_stop")
                self.backend.stop()
                return {"ok": True, "physical_stop_confirmed": False}
            if route == "/api/arm":
                if self.hardware and not self.allow_motors:
                    raise ValueError("Receive-only launch: restart explicitly with --allow-motors after commissioning")
                lease = self.core.arm(data.get("client_id"), now)
                try:
                    self.backend.arm(now)
                except BaseException:
                    self.core.stop("zero_handshake_rejected")
                    self.backend.stop()
                    raise
                return {"lease": lease, "logical_arm_requested": True, "physical_armed": None}
            if route == "/api/command":
                self.core.command(data, now)
                return {"ok": True}
            if route == "/api/range":
                self.core.range_sample(data.get("role"), data.get("distance_m"), data.get("seq"), now)
                return {"ok": True, "source_time_verified": False}
            if route == "/api/demo" and not self.hardware:
                if set(data)-{"inverted", "grade_deg", "obstacle"}:
                    raise ValueError("Unknown demo option")
                if "inverted" in data:
                    if type(data["inverted"]) is not bool:
                        raise ValueError("inverted must be boolean")
                    self.demo_target_roll = math.pi if data["inverted"] else 0.
                if "grade_deg" in data:
                    from .config import number
                    self.demo_grade = math.radians(number(data["grade_deg"], "grade", -30, 30))
                if "obstacle" in data:
                    if type(data["obstacle"]) is not bool:
                        raise ValueError("obstacle must be boolean")
                    self.demo_obstacle = data["obstacle"]
                    if self.demo_obstacle_flag is not None:
                        self.demo_obstacle_flag.value = self.demo_obstacle
                return {"ok": True, "simulation_only": True}
            raise ValueError("Unknown or unavailable route")

    def close(self):
        self.stop_event.set()
        if self.loop_thread is not None:
            self.loop_thread.join(timeout=1)
        with self.lock:
            self.core.stop("application_shutdown")
            self.backend.close()
        if self.worker_stop is not None:
            self.worker_stop.set()
        for worker in self.workers:
            worker.join(timeout=2)
            if worker.is_alive():
                worker.terminate()  # This process object was created exclusively by this Runtime.
                worker.join(timeout=2)
        for output in self.queues:
            output.cancel_join_thread()
            output.close()
        if getattr(self, "inference_input", None) is not None:
            self.inference_input.cancel_join_thread()
            self.inference_input.close()


class WebServer(ThreadingHTTPServer):
    daemon_threads = True
    request_queue_size = 16

    def __init__(self, address, runtime):
        self.runtime = runtime
        self.slots = threading.BoundedSemaphore(16)
        super().__init__(address, Handler)

    def process_request(self, request, client_address):
        if not self.slots.acquire(blocking=False):
            request.close()
            return
        try:
            super().process_request(request, client_address)
        except BaseException:
            self.slots.release()
            raise

    def process_request_thread(self, request, client_address):
        try:
            super().process_request_thread(request, client_address)
        finally:
            self.slots.release()


class Handler(BaseHTTPRequestHandler):
    def setup(self):
        super().setup()
        self.connection.settimeout(2)

    def log_message(self, *args):
        pass  # Never log tokens, sensor payloads or camera URLs.

    def reply(self, code, data, content_type="application/json"):
        if not isinstance(data, bytes):
            data = json.dumps(data, allow_nan=False).encode("utf-8")
        self.send_response(code)
        self.send_header("Content-Type", content_type)
        self.send_header("Content-Length", str(len(data)))
        self.send_header("Cache-Control", "no-store")
        self.send_header("X-Content-Type-Options", "nosniff")
        self.send_header("Referrer-Policy", "no-referrer")
        self.send_header("Content-Security-Policy", "default-src 'self'; img-src 'self' blob:; style-src 'self'; script-src 'self'; frame-ancestors 'none'")
        self.end_headers()
        self.wfile.write(data)

    def authorized(self, *, sensor=False):
        expected = self.server.runtime.range_token if sensor else self.server.runtime.token
        given = self.headers.get("X-Tank-Token", "")
        origin = self.headers.get("Origin")
        try:
            if origin and urlsplit(origin).netloc != self.headers.get("Host"):
                return False
        except ValueError:
            return False
        return bool(expected and hmac.compare_digest(expected.encode("utf-8"), given.encode("utf-8")))

    def do_GET(self):
        route = urlsplit(self.path).path
        static = {"/": ("index.html", "text/html; charset=utf-8"), "/app.js": ("app.js", "text/javascript"), "/app.css": ("app.css", "text/css")}
        if route in static:
            name, mime = static[route]
            return self.reply(200, (STATIC/name).read_bytes(), mime)
        if not self.authorized():
            return self.reply(401, {"error": "UI token required"})
        if route == "/api/state":
            return self.reply(200, self.server.runtime.state())
        if route in ("/api/frame/front", "/api/frame/rear"):
            role = route.rsplit("/", 1)[1]
            with self.server.runtime.lock:
                analysis = parse_qs(urlsplit(self.path).query).get("analysis") == ["1"]
                frame = (self.server.runtime.analysis_jpeg if analysis else self.server.runtime.jpeg).get(role)
            return self.reply(200, frame, "image/jpeg") if frame else self.reply(503, {"error": "No frame"})
        return self.reply(404, {"error": "Not found"})

    def do_POST(self):
        route = urlsplit(self.path).path
        if not self.authorized(sensor=route == "/api/range"):
            return self.reply(403, {"error": "Token or origin rejected"})
        try:
            length = self.headers.get("Content-Length", "")
            if not length.isdigit() or not 1 <= int(length) <= 8192:
                raise ValueError("JSON body must be 1..8192 bytes")
            if self.headers.get("Content-Type", "").split(";", 1)[0] != "application/json":
                raise ValueError("application/json required")
            body = strict_json(self.rfile.read(int(length)))
            return self.reply(200, self.server.runtime.request(route, body))
        except (ValueError, OSError, TypeError, KeyError) as exc:
            return self.reply(400, {"error": str(exc)})


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    modes = parser.add_mutually_exclusive_group()
    modes.add_argument("--demo", action="store_true", help="default: synthetic sensors and motors")
    modes.add_argument("--hardware", action="store_true", help="open explicitly configured cameras/I2C/serial")
    parser.add_argument("--allow-motors", action="store_true", help="permit UI arm only after commissioning; no startup motion")
    parser.add_argument("--config")
    parser.add_argument("--bind", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=8870)
    parser.add_argument("--run-seconds", type=float)
    args = parser.parse_args(argv)
    if args.allow_motors and not args.hardware:
        parser.error("--allow-motors is only meaningful with --hardware")
    if args.hardware and not args.config:
        parser.error("--hardware requires an explicit config file")
    if args.run_seconds is not None and (not math.isfinite(args.run_seconds) or args.run_seconds <= 0):
        parser.error("--run-seconds must be positive and finite")
    runtime = server = http_thread = None
    try:
        runtime = Runtime(load_config(args.config), hardware=args.hardware, allow_motors=args.allow_motors,
                          token=os.environ.get("TANK_UI_TOKEN"), range_token=os.environ.get("TANK_RANGE_TOKEN"))
        server = WebServer((args.bind, args.port), runtime)
        runtime.start()
        http_thread = threading.Thread(target=server.serve_forever, name="tank-http", daemon=True)
        http_thread.start()
        print(f"{'HARDWARE / NOT AUTOMATICALLY ARMED' if args.hardware else 'SIMULATION / NO HARDWARE'}", flush=True)
        print(f"UI: http://{args.bind}:{server.server_port}  UI token: {runtime.token}", flush=True)
        signal.signal(signal.SIGTERM, lambda *_: runtime.stop_event.set())
        runtime.stop_event.wait(args.run_seconds)
        return 0
    except KeyboardInterrupt:
        return 0
    except (ValueError, OSError, ImportError) as exc:
        print(f"STARTUP ERROR: {exc}", flush=True)
        return 1
    finally:
        if runtime is not None:
            runtime.close()
        if server is not None:
            if http_thread is not None:
                server.shutdown()
            server.server_close()


if __name__ == "__main__":
    raise SystemExit(main())
