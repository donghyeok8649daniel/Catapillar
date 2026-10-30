"""Single-owner remote/autonomous arbitration and bounded DDS velocity control.

No motor I/O here. UKF/EKF estimates attitude; PID controls velocity. All units
are SI except the two independent motor RPM commands returned by tick().
"""
from __future__ import annotations

import math
import secrets

import numpy as np

from .attitude import QuaternionEstimator
from .config import hardware_problem, number


def clip(x, maximum):
    return max(-maximum, min(maximum, x))


def wrap(x):
    return (x+math.pi) % (2*math.pi)-math.pi


class RobotController:
    def __init__(self, config, *, demo=False):
        self.config, self.demo = config, demo
        self.estimator = QuaternionEstimator(config["imu"])
        self.attitude = self.estimator.last_result
        self.armed = self.arm_requested = False
        self.mode, self.reason = "IDLE", "not_armed"
        self.owner = self.lease = None
        self.sequence, self.lease_until = -1, -math.inf
        self.request = (0., 0.)
        self.pose = {"x_m": 0., "y_m": 0., "yaw_rad": 0., "v_m_s": 0., "yaw_rad_s": 0.}
        self.last_tick = None
        self.integral, self.last_v, self.last_w = 0., 0., 0.
        self.mission, self.waypoint = [], 0
        self.frames, self.ranges = {}, {}
        self.last_rpms = {"drive": 0., "steering": 0.}
        self.stall_since = None
        self.rpm_limited = False
        self.odometry_started = self.odometry_valid = self.odometry_lost = False
        self.timing_fault = None

    def imu(self, accel, gyro, now):
        self.attitude = self.estimator.update(accel, gyro, now)

    def arm(self, owner, now):
        if type(now) not in (int, float) or not math.isfinite(now):
            raise ValueError("Invalid monotonic time")
        if type(owner) is not str or not 1 <= len(owner) <= 80:
            raise ValueError("client_id required")
        if self.arm_requested:
            raise ValueError("Already owned; STOP before acquiring a new lease")
        if self.odometry_lost:
            raise ValueError("odometry_reference_lost_restart_required")
        if not self.demo and (problem := hardware_problem(self.config)):
            raise ValueError("Uncommissioned: " + problem)
        if problem := self._imu_problem(now):
            raise ValueError(problem)
        self.owner, self.lease = owner, secrets.token_urlsafe(24)
        self.sequence, self.lease_until = -1, now+.4
        self.arm_requested, self.armed = True, False
        self.mode, self.reason = "REMOTE", "awaiting_zero_handshake"
        self.request = (0., 0.)
        return self.lease

    def command(self, message, now):
        if type(now) not in (int, float) or not math.isfinite(now):
            self.stop("invalid_monotonic_time")
            raise ValueError("Invalid monotonic time")
        if not self.arm_requested or message.get("lease") != self.lease or message.get("client_id") != self.owner:
            raise ValueError("No matching active operator lease")
        if now >= self.lease_until:
            self.stop("operator_timeout")
            raise ValueError("Operator lease expired")
        seq = message.get("seq")
        if type(seq) is not int or not self.sequence < seq < 2**53:
            raise ValueError("Command sequence must advance")
        action = message.get("action", "heartbeat")
        if action not in ("heartbeat", "remote", "autonomous"):
            raise ValueError("Unknown control action")
        # Validate the entire packet before refreshing ownership or changing mode.
        if action == "remote":
            v = number(message.get("v_m_s"), "v_m_s", -.5, .5)
            w = number(message.get("yaw_rad_s"), "yaw_rad_s", -1., 1.)
        elif action == "autonomous":
            if not self.demo and (problem := hardware_problem(self.config, autonomous=True)):
                raise ValueError("Autonomous commissioning: " + problem)
            if not self.attitude.get("healthy"):
                raise ValueError("Autonomous mode requires healthy attitude")
            points = message.get("waypoints")
            if type(points) is not list or not 1 <= len(points) <= 30:
                raise ValueError("Provide 1..30 local [x_m,y_m] waypoints")
            bound = self.config["control"]["geofence_m"]
            parsed = []
            for p in points:
                if type(p) is not list or len(p) != 2:
                    raise ValueError("Waypoint needs [x,y]")
                x, y = [number(x, "waypoint", -bound, bound) for x in p]
                if math.hypot(x, y) > bound:
                    raise ValueError("Waypoint outside local geofence")
                parsed.append((x, y))
        self.sequence, self.lease_until = seq, now+.4
        if action == "remote":
            self.request, self.mode = (v, w), "REMOTE"
            self.mission = []
        elif action == "autonomous":
            self.mission, self.waypoint, self.mode = parsed, 0, "AUTONOMOUS"

    def range_sample(self, role, distance_m, seq, now):
        if type(now) not in (int, float) or not math.isfinite(now):
            raise ValueError("Invalid range receipt time")
        if role not in ("front", "rear"):
            raise ValueError("Range role must be front or rear")
        d = number(distance_m, "range_m", .02, 30)
        if type(seq) is not int or not 0 <= seq < 2**53 or seq <= self.ranges.get(role, {}).get("seq", -1):
            raise ValueError("Range sequence must advance")
        self.ranges[role] = dict(distance_m=d, seq=seq, timestamp=now)

    def stop(self, reason="operator_stop"):
        self.armed = self.arm_requested = False
        self.owner = self.lease = None
        self.mode, self.reason = "IDLE", str(reason)
        self.request, self.last_v, self.last_w, self.integral = (0., 0.), 0., 0., 0.
        self.mission, self.stall_since = [], None
        self.last_rpms = {"drive": 0., "steering": 0.}
        return self.last_rpms.copy()

    def _imu_problem(self, now):
        a = self.attitude
        if not a.get("valid") or not 0 <= now-a.get("timestamp", -math.inf) < .12:
            return "imu_invalid_or_stale"
        if not a.get("gravity_recent"):
            return "gravity_observation_stale"
        control = self.config["control"]
        if a["inverted"] and not control["allow_inverted_drive"]:
            return "inverted_drive_not_commissioned"
        roll = abs(a["roll_deg"])
        if control["allow_inverted_drive"]:
            roll = min(roll, abs(180-roll))
        if roll > control["max_roll_deg"] or abs(a["pitch_deg"]) > control["max_pitch_deg"]:
            return "slope_or_roll_limit"
        return None

    def _vision_problem(self, now, direction, autonomous):
        role = "front" if direction >= 0 else "rear"
        frame = self.frames.get(role, {})
        if not 0 <= now-frame.get("timestamp", -math.inf) < .6:
            return role + "_camera_stale"
        if frame.get("blocked") and 0 <= now-frame.get("detection_timestamp", -math.inf) < 1.5:
            return role + "_visual_stop_zone"
        if autonomous:
            if not frame.get("detection_ok") or not 0 <= now-frame.get("detection_timestamp", -math.inf) < 1.5:
                return "autonomous_perception_unavailable"
            measured = self.ranges.get(role, {})
            if not 0 <= now-measured.get("timestamp", -math.inf) < .3:
                return "autonomous_range_stale"
            if measured["distance_m"] < .6:
                return "autonomous_range_stop"
        return None

    def _waypoint_reference(self):
        while self.waypoint < len(self.mission):
            x, y = self.mission[self.waypoint]
            dx, dy = x-self.pose["x_m"], y-self.pose["y_m"]
            distance = math.hypot(dx, dy)
            if distance > .12:
                error = wrap(math.atan2(dy, dx)-self.pose["yaw_rad"])
                return min(.12, .5*distance)*max(0., math.cos(error))**2, clip(1.2*error, .5)
            self.waypoint += 1
        self.stop("mission_complete")
        return 0., 0.

    def tick(self, now, measured_rpms, backend_problem=None):
        previous = self.last_tick
        dt = .02 if previous is None else now-previous
        self.last_tick = now
        if not math.isfinite(now) or not 0 < dt <= .1:
            self.timing_fault = dict(now=now, previous=previous, dt_sec=dt)
            self.odometry_valid = False
            self.odometry_lost |= self.odometry_started
            return self.stop("control_deadline_or_clock_reversal")
        if (set(measured_rpms) != {"drive", "steering"}
                or any(type(v) not in (int, float) or not math.isfinite(v) for v in measured_rpms.values())):
            self.odometry_valid = False
            self.odometry_lost |= self.odometry_started
            return self.stop("invalid_motor_feedback")
        if any(abs(v) > self.config["motors"]["rpm_limit"]*1.5+50 for v in measured_rpms.values()):
            return self.stop("motor_overspeed")
        matrix = self.config["motors"]["kinematics"]
        source_ok = backend_problem in (None, "arming")
        if self.odometry_started and not source_ok:
            self.odometry_lost = True
        self.odometry_valid = matrix is not None and source_ok and not self.odometry_lost
        if self.odometry_valid:
            v, w = np.asarray(matrix) @ (np.array([measured_rpms["drive"], measured_rpms["steering"]])/60)
            yaw_mid = self.pose["yaw_rad"]+float(w)*dt/2
            self.pose["x_m"] += float(v)*math.cos(yaw_mid)*dt
            self.pose["y_m"] += float(v)*math.sin(yaw_mid)*dt
            self.pose["yaw_rad"] = wrap(self.pose["yaw_rad"]+float(w)*dt)
            self.pose["v_m_s"], self.pose["yaw_rad_s"] = float(v), float(w)
            self.odometry_started = True
        if not self.arm_requested:
            return self.last_rpms.copy()
        problem = self._imu_problem(now)
        if not self.demo:
            problem = problem or hardware_problem(self.config, autonomous=self.mode == "AUTONOMOUS")
        if now >= self.lease_until:
            problem = "operator_timeout"
        if backend_problem not in (None, "arming"):
            problem = backend_problem
        if problem:
            return self.stop(problem)
        if self.odometry_lost:
            return self.stop("odometry_reference_lost_restart_required")
        if backend_problem == "arming":
            self.reason = "awaiting_zero_handshake"
            return {"drive": 0., "steering": 0.}
        self.armed = True
        if matrix is None:
            return self.stop("kinematics_unavailable")
        if math.hypot(self.pose["x_m"], self.pose["y_m"]) > self.config["control"]["geofence_m"]:
            return self.stop("local_geofence")
        if self.mode == "AUTONOMOUS":
            if not self.attitude.get("healthy"):
                return self.stop("autonomous_estimator_unhealthy")
            v, w = self._waypoint_reference()
            if not self.arm_requested:
                return self.last_rpms.copy()
        else:
            v, w = self.request
        if (v != 0 or w != 0) and (problem := self._vision_problem(now, v, self.mode == "AUTONOMOUS")):
            return self.stop(problem)
        c = self.config["control"]
        slope = abs(self.attitude["pitch_deg"])/c["max_pitch_deg"]
        derate = max(.3, 1-.6*slope)
        conservative = not self.attitude["healthy"]
        speed_cap = c["max_speed_m_s"]*derate*(.3 if conservative else 1.)
        target_v, target_w = clip(v, speed_cap), clip(w, c["max_yaw_rad_s"]*(.3 if conservative else 1.))
        error = target_v-self.pose["v_m_s"]
        tentative = clip(self.integral+c["speed_ki"]*error*dt, .08) if target_v else 0.
        feedforward = c["grade_feedforward_m_s"]*math.sin(math.radians(self.attitude["pitch_deg"])) if target_v else 0.
        unconstrained = target_v+c["speed_kp"]*error+tentative+feedforward if target_v else 0.
        desired_v = clip(unconstrained, speed_cap)
        # Conditional integration at the FINAL velocity saturation.
        if abs(unconstrained) <= speed_cap or error*unconstrained <= 0:
            self.integral = tentative
        desired_w = clip(target_w+c["yaw_kp"]*(target_w-self.pose["yaw_rad_s"]), c["max_yaw_rad_s"])
        self.last_v += clip(desired_v-self.last_v, c["max_accel_m_s2"]*dt)
        self.last_w += clip(desired_w-self.last_w, 1.0*dt)
        rpms = np.linalg.solve(np.asarray(matrix), np.array([self.last_v, self.last_w]))*60
        scale = max(1., float(np.max(np.abs(rpms)))/self.config["motors"]["rpm_limit"])
        rpms /= scale
        self.rpm_limited = scale > 1
        if self.rpm_limited:
            self.integral = 0.
            self.last_v /= scale
            self.last_w /= scale
        if abs(target_v) > .08 and abs(self.pose["v_m_s"]) < .02:
            if self.stall_since is None:
                self.stall_since = now
            if now-self.stall_since > 1.5:
                return self.stop("drive_stall_or_slip")
        else:
            self.stall_since = None
        self.reason = "PID_CONSERVATIVE" if conservative else "VELOCITY_PID"
        self.last_rpms = dict(zip(("drive", "steering"), map(float, rpms)))
        return self.last_rpms.copy()

    def snapshot(self):
        return dict(demo=self.demo, armed=self.armed, arm_requested=self.arm_requested,
                    mode=self.mode, reason=self.reason, attitude=self.attitude, pose=self.pose.copy(),
                    target_rpm=self.last_rpms.copy(), waypoint=self.waypoint, waypoints=len(self.mission),
                    pose_valid=self.odometry_valid, odometry_continuity_lost=self.odometry_lost,
                    timing_fault=self.timing_fault,
                    rpm_limited=self.rpm_limited, motor_arming_is_physical_confirmation=False,
                    odometry_is_local_dead_reckoning=True)
