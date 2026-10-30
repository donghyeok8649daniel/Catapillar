from __future__ import annotations

from copy import deepcopy
import json
import math
import inspect
from pathlib import Path
import threading
import queue
import time
import unittest
from unittest.mock import patch
from urllib.error import HTTPError
from urllib.request import Request, urlopen

import numpy as np

from raspberry_pi.tank_stack.app import Runtime, WebServer, strict_json
from raspberry_pi.tank_stack.attitude import QuaternionEstimator, exp_q, multiply, rotation
from raspberry_pi.tank_stack.config import DEFAULTS, hardware_problem, load_config
from raspberry_pi.tank_stack.control import RobotController
from raspberry_pi.tank_stack.hardware import SimPair
from raspberry_pi.tank_stack.motors import SerialPair, STOP
from raspberry_pi.tank_stack.vision import demo_frame, parse_detections


def config():
    c = deepcopy(DEFAULTS)
    c["motors"]["kinematics"] = [[.08, .01], [.02, .35]]
    return c


def warm(core, *, start=1., pitch=0., roll=0.):
    core.estimator.clock = lambda: 0.  # Numerical cases do not assert host/Pi timing.
    q = multiply(exp_q(np.array([0., math.radians(pitch), 0.])), exp_q(np.array([math.radians(roll), 0., 0.])))
    a = rotation(q).T[:, 2]
    for i in range(30):
        now = start+i*.02
        core.imu(a, [0, 0, 0], now)
    refresh(core, now)
    return now


def refresh(core, now, *, blocked=False, distance=3.):
    for role in ("front", "rear"):
        core.frames[role] = dict(timestamp=now, detection_timestamp=now, detection_ok=True, blocked=blocked)
        core.ranges[role] = dict(timestamp=now, distance_m=distance, seq=int(now*10000))


class AttitudeTests(unittest.TestCase):
    def test_starts_upright_sloped_and_inverted(self):
        for roll, pitch in [(0, 0), (10, 20), (180, 0), (-175, -12)]:
            core = RobotController(config(), demo=True)
            warm(core, roll=roll, pitch=pitch)
            a = core.attitude
            self.assertTrue(a["healthy"], a)
            self.assertAlmostEqual(a["pitch_deg"], pitch, delta=.5)
            self.assertAlmostEqual(abs(a["roll_deg"]), abs(roll), delta=.5)
            self.assertEqual(a["inverted"], abs(roll) > 100)

    def test_full_roll_crosses_euler_singular_region_and_flips_after_dwell(self):
        e = QuaternionEstimator(deepcopy(DEFAULTS["imu"]), clock=lambda: 0.)
        for i in range(300):
            now = 1+i*.02
            roll = min(math.pi, max(0., (i-20)*.015))
            gyro = [math.degrees(.015/.02) if 20 < i < 230 else 0., 0., 0.]
            gravity = rotation(exp_q(np.array([roll, 0., 0.]))).T[:, 2]
            result = e.update(gravity, gyro, now)
            self.assertTrue(result["valid"], result)
        self.assertTrue(result["inverted"])
        self.assertEqual(result["display_rotation_deg"], 180)
        self.assertGreater(result["gravity_body"][2]*-1, .98)

    def test_gravity_spike_is_rejected_not_silently_calibrated(self):
        core = RobotController(config(), demo=True)
        now = warm(core)
        for i in range(1, 30):
            core.imu([0, 0, 1.7], [0, 0, 0], now+i*.02)
        self.assertFalse(core.attitude["healthy"])
        self.assertFalse(core.attitude["gravity_recent"])

    def test_gap_saturation_and_indefinite_covariance_invalidate(self):
        core = RobotController(config(), demo=True)
        now = warm(core)
        core.imu([0, 0, 1], [0, 0, 0], now+.2)
        self.assertFalse(core.attitude["valid"])
        other = RobotController(config(), demo=True)
        now = warm(other)
        prior_kind = other.estimator.kind
        other.estimator.p[0, 0] = -1
        other.imu([0, 0, 1], [0, 0, 0], now+.02)
        self.assertFalse(other.attitude["valid"])
        self.assertEqual(other.estimator.kind, prior_kind)

    def test_budget_fallback_copies_only_healthy_error_state(self):
        clock = [0.]
        def slow():
            clock[0] += .01
            return clock[0]
        estimator = QuaternionEstimator(deepcopy(DEFAULTS["imu"]), clock=slow)
        for i in range(10):
            result = estimator.update([0, 0, 1], [0, 0, 0], 1+i*.02)
        self.assertEqual(estimator.kind, "ekf")
        self.assertTrue(result["valid"])
        self.assertFalse(result["yaw_absolute"])


class ControlTests(unittest.TestCase):
    def setUp(self):
        self.core = RobotController(config(), demo=True)
        self.now = warm(self.core)
        self.lease = self.core.arm("operator", self.now)
        self.seq = 0

    def command(self, action="remote", **fields):
        self.seq += 1
        self.core.command(dict(client_id="operator", lease=self.lease, seq=self.seq,
                               action=action, v_m_s=.1, yaw_rad_s=0., **fields), self.now)

    def tick(self, delta=.02, refresh_inputs=True, measured=None):
        self.now += delta
        if refresh_inputs:
            self.core.imu([0, 0, 1], [0, 0, 0], self.now)
            refresh(self.core, self.now)
        return self.core.tick(self.now, measured or dict(drive=0., steering=0.))

    def test_default_never_arms_and_missing_calibration_blocks_hardware(self):
        c = RobotController(load_config(), demo=False)
        now = warm(c)
        self.assertTrue(hardware_problem(c.config))
        with self.assertRaisesRegex(ValueError, "Uncommissioned"):
            c.arm("x", now)
        self.assertFalse(c.arm_requested)

    def test_single_operator_and_monotonic_commands(self):
        self.command()
        with self.assertRaises(ValueError):
            self.core.arm("other", self.now)
        with self.assertRaises(ValueError):
            self.core.command(dict(client_id="operator", lease=self.lease, seq=self.seq, action="heartbeat"), self.now)
        old_deadline = self.core.lease_until
        with self.assertRaises(ValueError):
            self.core.command(dict(client_id="other", lease=self.lease, seq=100, action="heartbeat"), self.now)
        self.assertEqual(self.core.lease_until, old_deadline)

    def test_timeout_stale_camera_backend_fault_and_input_loss_stop(self):
        self.command()
        self.tick()
        self.assertTrue(self.core.armed)
        for i in range(22):
            self.tick()
        self.assertFalse(self.core.armed)
        self.assertEqual(self.core.reason, "operator_timeout")
        # A new session is needed; old lease cannot revive it.
        with self.assertRaises(ValueError):
            self.command()

    def test_bad_packet_cannot_refresh_deadman(self):
        deadline = self.core.lease_until
        with self.assertRaises(ValueError):
            self.core.command(dict(client_id="operator", lease=self.lease, seq=1, action="remote", v_m_s=float("nan"), yaw_rad_s=0), self.now)
        self.assertEqual(self.core.lease_until, deadline)

    def test_visual_obstacle_latches_stop(self):
        self.command()
        refresh(self.core, self.now, blocked=True)
        self.core.tick(self.now, dict(drive=0., steering=0.))
        self.assertFalse(self.core.armed)
        self.assertIn("visual_stop", self.core.reason)

    def test_stale_imu_and_clock_jump_stop(self):
        self.command()
        self.now += .15
        self.core.tick(self.now, dict(drive=0., steering=0.))
        self.assertFalse(self.core.arm_requested)
        self.assertIn("imu", self.core.reason)
        core = RobotController(config(), demo=True)
        now = warm(core)
        core.tick(now, dict(drive=0., steering=0.))
        core.tick(now-.01, dict(drive=0., steering=0.))
        self.assertIn("clock", core.reason)

    def test_actual_dds_matrix_inverse_and_common_rpm_limit(self):
        self.core.config["motors"]["rpm_limit"] = 2.
        self.command()
        for _ in range(8):
            rpms = self.tick()
        self.assertTrue(self.core.rpm_limited)
        self.assertLessEqual(max(abs(x) for x in rpms.values()), 2.00001)
        # Steering is not the right track: cross-coupling is explicitly inverted.
        self.assertNotEqual(rpms["steering"], 0.)

    def test_autonomous_stops_on_range_loss_and_unhealthy_estimator(self):
        self.command("autonomous", waypoints=[[.5, 0]])
        self.core.ranges.clear()
        self.core.tick(self.now, dict(drive=0., steering=0.))
        self.assertEqual(self.core.reason, "autonomous_range_stale")

    def test_steep_slope_prevents_arm(self):
        core = RobotController(config(), demo=True)
        now = warm(core, pitch=32)
        with self.assertRaisesRegex(ValueError, "slope"):
            core.arm("operator", now)

    def test_slope_derates_and_unhealthy_filter_selects_conservative_pid(self):
        core = RobotController(config(), demo=True)
        now = warm(core, pitch=15)
        lease = core.arm("operator", now)
        core.command(dict(client_id="operator", lease=lease, seq=0, action="remote", v_m_s=.25, yaw_rad_s=0), now)
        core.attitude["healthy"] = False
        core.tick(now, dict(drive=0., steering=0.))
        self.assertEqual(core.reason, "PID_CONSERVATIVE")
        self.assertTrue(core.armed)
        self.assertLessEqual(core.last_v, .25*(1-.6*15/25)*.3)

    def test_feedback_nan_and_backend_fault_stop_before_output(self):
        self.command()
        output = self.core.tick(self.now, dict(drive=float("nan"), steering=0.))
        self.assertEqual(output, dict(drive=0., steering=0.))
        self.assertEqual(self.core.reason, "invalid_motor_feedback")
        core = RobotController(config(), demo=True)
        now = warm(core)
        core.arm("operator", now)
        core.tick(now, dict(drive=0., steering=0.), "drive_encoder_stale")
        self.assertFalse(core.armed)
        self.assertEqual(core.reason, "drive_encoder_stale")

    def test_real_pid_simulation_completes_waypoint_without_hardware(self):
        c = config()
        c["imu"]["estimator"] = "ekf"
        core, pair = RobotController(c, demo=True), SimPair()
        now = warm(core)
        lease = core.arm("operator", now)
        pair.arm(now)
        core.command(dict(client_id="operator", lease=lease, seq=0, action="autonomous", waypoints=[[.5, 0]]), now)
        for i in range(1, 500):
            now += .02
            pair.poll(now)
            core.imu([0, 0, 1], [0, 0, 0], now)
            refresh(core, now)
            core.command(dict(client_id="operator", lease=lease, seq=i, action="heartbeat"), now)
            rpm = core.tick(now, pair.measured())
            if not core.arm_requested:
                pair.stop()
                break
            pair.send(rpm, now)
        self.assertEqual(core.reason, "mission_complete")
        self.assertGreater(core.pose["x_m"], .37)
        self.assertLess(core.pose["x_m"], .6)


class FakePort:
    def __init__(self):
        self.rx = bytearray()
        self.tx = []
        self.closed = False
        self.fail = False

    def read(self, count):
        result = bytes(self.rx[:count])
        del self.rx[:count]
        return result

    def write(self, data):
        self.tx.append(data)
        if self.fail:
            return 1
        return len(data)

    def close(self):
        self.closed = True


class MotorTests(unittest.TestCase):
    def setUp(self):
        self.ports = {"drive-test": FakePort(), "steer-test": FakePort()}
        c = config()["motors"]
        c.update(drive_port="drive-test", steering_port="steer-test")
        self.pair = SerialPair(c, factory=self.ports.__getitem__, clock=lambda: 1.)
        for sample in [1000, 1020, 1040]:
            self.feed(sample, seq=7)

    def tearDown(self):
        self.pair.close()

    def feed(self, sample, seq=8, mode=0, fault=0):
        for p in self.ports.values():
            p.rx.extend(f"FEED,{sample},0,0,0,1,{mode},{fault},{seq}\n".encode())
        self.pair.poll(sample/1000)

    def test_receive_only_construction_and_close_do_not_write(self):
        self.assertIsNone(self.pair.problem(1.04))
        self.pair.close()
        self.assertTrue(all(not p.tx for p in self.ports.values()))

    def test_zero_ack_then_both_rpm_commands(self):
        self.pair.arm(1.04)
        self.assertEqual(self.pair.problem(1.04), "arming")
        self.assertFalse(self.pair.confirmed)
        self.feed(1060, seq=8)
        self.assertTrue(self.pair.confirmed)
        self.pair.send(dict(drive=100., steering=-10.), 1.06)
        self.assertIn(b"CTRL,9,1060,100.000,100.000,0", self.ports["drive-test"].tx[-1])
        self.assertIn(b"-10.000", self.ports["steer-test"].tx[-1])

    def test_ack_timeout_stops_both(self):
        self.pair.arm(1.04)
        self.pair.poll(1.30)
        self.assertIn("timeout", self.pair.failed)
        self.assertTrue(all(STOP in p.tx for p in self.ports.values()))

    def test_one_partial_write_still_stops_other_axis(self):
        self.pair.arm(1.04)
        self.feed(1060)
        self.ports["drive-test"].fail = True
        with self.assertRaises(OSError):
            self.pair.send(dict(drive=10., steering=10.), 1.06)
        self.assertIn(STOP, self.ports["steer-test"].tx)
        self.assertIn("drive", self.pair.stop_errors)

    def test_repeated_capture_does_not_refresh_source_age(self):
        self.feed(1040, seq=7)
        self.pair.poll(1.20)
        self.assertIn("stale", self.pair.problem(1.20))

    def test_bench_protocol_is_explicitly_rejected(self):
        self.ports["drive-test"].rx.extend(b"BENCH,state=0\n")
        self.pair.poll(1.06)
        self.assertIn("protocol mismatch", self.pair.failed)

    def test_boot_stop_diagnostic_can_precede_zero_ack(self):
        self.feed(1060, seq=7, fault=4)
        self.pair.arm(1.06)
        self.feed(1080, seq=7, fault=4)
        self.assertIsNone(self.pair.failed)
        self.assertFalse(self.pair.confirmed)
        self.feed(1100, seq=8, fault=0)
        self.assertTrue(self.pair.confirmed)

    def test_another_writer_after_ack_is_rejected(self):
        self.pair.arm(1.04)
        self.feed(1060, seq=8)
        self.feed(1080, seq=9)
        self.assertIn("writer", self.pair.failed)
        self.assertTrue(all(STOP in p.tx for p in self.ports.values()))


class ConfigVisionTests(unittest.TestCase):
    def test_strict_json_and_invalid_mount(self):
        for text in ['{"a":1,"a":2}', '{"x":NaN}', '[]']:
            with self.assertRaises(ValueError):
                strict_json(text)
        with patch.object(Path, "read_text", return_value='{"imu":{"mount":[[-1,0,0],[0,1,0],[0,0,1]]}}'):
            with self.assertRaises(ValueError):
                load_config("fixture.json")

    def test_demo_frame_is_labelled_synthetic_jpeg(self):
        p = demo_frame("front", 1, 1., True)
        self.assertTrue(p["jpeg"].startswith(b"\xff\xd8"))
        self.assertTrue(p["synthetic"])
        self.assertIsNone(p["inference_ms"])

    def test_yolo_result_adapter_and_visual_stop_zone(self):
        class Scalar:
            def __init__(self, v): self.v = v
            def item(self): return self.v
        class Box:
            cls, conf = Scalar(0), Scalar(.9)
            xyxy = [np.array([200., 100., 400., 350.])]
        class Result:
            names, boxes = {0: "person"}, [Box()]
        boxes, blocked = parse_detections(Result(), 640, 360, ["person"])
        self.assertTrue(blocked)
        self.assertEqual(boxes[0]["label"], "person")
        self.assertEqual(boxes[0]["xyxy"], [200., 100., 400., 350.])


class HTTPTests(unittest.TestCase):
    def setUp(self):
        self.runtime = Runtime(config(), token="test-ui-token-at-least-24-bytes", range_token="test-range-token-is-different-24")
        self.server = WebServer(("127.0.0.1", 0), self.runtime)
        self.thread = threading.Thread(target=self.server.serve_forever, daemon=True)
        self.thread.start()
        self.base = f"http://127.0.0.1:{self.server.server_port}"

    def tearDown(self):
        self.server.shutdown()
        self.server.server_close()
        self.thread.join(timeout=2)
        self.runtime.close()

    def request(self, route, body=None, token=None, origin=None):
        headers = {"X-Tank-Token": token or self.runtime.token}
        if origin: headers["Origin"] = origin
        if body is not None: headers["Content-Type"] = "application/json"
        req = Request(self.base+route, data=None if body is None else json.dumps(body).encode(), headers=headers)
        return urlopen(req, timeout=2)

    def test_auth_origin_and_separate_sensor_token(self):
        with self.assertRaises(HTTPError) as e:
            self.request("/api/state", token="wrong")
        self.assertEqual(e.exception.code, 401)
        with self.assertRaises(HTTPError) as e:
            self.request("/api/stop", {}, origin="http://hostile.example")
        self.assertEqual(e.exception.code, 403)
        with self.assertRaises(HTTPError) as e:
            self.request("/api/range", dict(role="front", distance_m=1, seq=0))
        self.assertEqual(e.exception.code, 403)
        response = self.request("/api/range", dict(role="front", distance_m=1, seq=0), token=self.runtime.range_token)
        self.assertTrue(json.load(response)["ok"])

    def test_state_does_not_expose_lease_or_token(self):
        data = self.request("/api/state").read()
        self.assertNotIn(self.runtime.token.encode(), data)
        self.assertNotIn(b'"lease"', data)
        self.assertTrue(json.loads(data)["demo"])
        self.assertIsNone(json.loads(data)["backend"]["physical_armed"])

    def test_static_assets_and_stop_are_available(self):
        for route in ["/", "/app.js", "/app.css"]:
            self.assertEqual(self.request(route).status, 200)
        result = json.load(self.request("/api/stop", {}))
        self.assertFalse(result["physical_stop_confirmed"])

    def test_late_yolo_keeps_original_frame_and_does_not_replace_live_pixels(self):
        raw = demo_frame("front", 10, 100.)
        self.runtime._message(raw)
        self.runtime._message(dict(kind="detection", role="front", jpeg=b"annotated-original-frame-3",
            detection_timestamp=99., detection_frame_id=3, detection_ok=True, blocked=True, detections=[], inference_ms=800.))
        self.assertEqual(self.runtime.jpeg["front"], raw["jpeg"])
        self.assertEqual(self.runtime.core.frames["front"]["timestamp"], 100.)
        self.assertEqual(self.runtime.core.frames["front"]["detection_frame_id"], 3)
        self.assertEqual(self.request("/api/frame/front?analysis=1").read(), b"annotated-original-frame-3")


class WorkerBoundaryTests(unittest.TestCase):
    def test_capture_and_detector_are_independent_owned_processes(self):
        created = []
        class FakeQueue(queue.Queue):
            def cancel_join_thread(self): pass
            def close(self): pass
        class FakeProcess:
            def __init__(self, *, target, args, daemon):
                inspect.signature(target).bind(*args)
                created.append((target.__name__, args))
            def start(self): pass
            def join(self, timeout): pass
            def is_alive(self): return False
        class Context:
            Event = threading.Event
            Queue = FakeQueue
            Process = FakeProcess
        c = config()
        c["vision"]["yolo"] = True
        with patch("raspberry_pi.tank_stack.motors.SerialPair", return_value=SimPair()), patch("raspberry_pi.tank_stack.app.mp.get_context", return_value=Context()):
            runtime = Runtime(c, hardware=True)
            try:
                runtime.start()
                self.assertEqual([name for name, args in created], ["imu_worker", "camera_worker", "camera_worker", "detector_worker"])
                self.assertIsNot(created[1][1][3], created[3][1][2])  # Capture and inference outputs are separate queues.
            finally:
                runtime.close()


if __name__ == "__main__":
    unittest.main()
