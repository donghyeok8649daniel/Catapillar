"""Multiplicative quaternion UKF/EKF. Gravity observes tilt, never absolute yaw.

q rotates body coordinates into the world frame. Error state is rotation-vector
XYZ and gyro bias XYZ; no Euler-angle state or ±90 degree pitch singularity.
"""
from __future__ import annotations

import math
import time

import numpy as np


def unit(q):
    a = np.asarray(q, dtype=float)
    norm = np.linalg.norm(a)
    if not np.isfinite(a).all() or norm < 1e-10:
        raise ValueError("invalid quaternion")
    return a / norm


def multiply(a, b):
    w, x, y, z = a
    v, i, j, k = b
    return np.array([w*v-x*i-y*j-z*k, w*i+x*v+y*k-z*j,
                     w*j-x*k+y*v+z*i, w*k+x*j-y*i+z*v])


def conjugate(q):
    return np.asarray(q) * np.array([1, -1, -1, -1])


def exp_q(v):
    n = np.linalg.norm(v)
    return unit(np.r_[math.cos(n / 2), v * (0.5 if n < 1e-10 else math.sin(n / 2) / n)])


def log_q(q):
    q = unit(q)
    if q[0] < 0:
        q = -q
    n = np.linalg.norm(q[1:])
    return 2 * q[1:] if n < 1e-10 else 2 * math.atan2(n, q[0]) * q[1:] / n


def rotation(q):
    w, x, y, z = unit(q)
    return np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
                     [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
                     [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])


def initial_q(accel):
    # Arbitrary initial yaw=0. Handles an upside-down initial placement.
    ax, ay, az = accel / np.linalg.norm(accel)
    roll, pitch = math.atan2(ay, az), math.atan2(-ax, math.hypot(ay, az))
    return multiply(exp_q(np.array([0., pitch, 0.])), exp_q(np.array([roll, 0., 0.])))


def skew(v):
    x, y, z = v
    return np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])


def covariance(p):
    p = (p + p.T) / 2
    if p.shape != (6, 6) or not np.isfinite(p).all() or np.linalg.eigvalsh(p)[0] < -1e-9:
        raise ValueError("invalid covariance")
    return p + np.eye(6) * max(0., 1e-12 - float(np.linalg.eigvalsh(p)[0]))


class QuaternionEstimator:
    def __init__(self, config, *, clock=time.perf_counter):
        self.config, self.clock = config, clock
        self.kind = "ekf" if config["estimator"] == "ekf" else "ukf"
        self.q, self.bias = None, np.zeros(3)
        self.p = np.diag(np.deg2rad([5, 5, 30, 1, 1, 1]) ** 2)
        self.last = None
        self.filtered_a = self.filtered_g = None
        self.accepted = self.rejected = self.overruns = 0
        self.last_gravity = -math.inf
        self.inverted, self.flip_candidate, self.flip_since = False, None, 0.
        self.last_result = {"valid": False, "healthy": False, "reason": "waiting_imu", "inverted": False}

    def _step(self, gyro, accel, dt, gravity_ok):
        process = np.diag(np.deg2rad([.5, .5, .5, .03, .03, .03]) ** 2) * dt
        if self.kind == "ukf":
            offsets = np.linalg.cholesky(6 * covariance(self.p)).T
            points = np.vstack([np.zeros(6), offsets, -offsets])
            wm, wc = np.r_[0., np.full(12, 1/12)], np.r_[2., np.full(12, 1/12)]
            qs = [unit(multiply(multiply(self.q, exp_q(d[:3])), exp_q((gyro-self.bias-d[3:])*dt))) for d in points]
            biases = self.bias + points[:, 3:]
            mean = qs[0]
            for _ in range(8):
                error = sum(w * log_q(multiply(conjugate(mean), q)) for w, q in zip(wm, qs))
                mean = unit(multiply(mean, exp_q(error)))
                if np.linalg.norm(error) < 1e-10:
                    break
            self.q, self.bias = mean, wm @ biases
            delta = np.array([np.r_[log_q(multiply(conjugate(mean), q)), b-self.bias] for q, b in zip(qs, biases)])
            self.p = covariance((delta.T * wc) @ delta + process)
        else:
            self.q = unit(multiply(self.q, exp_q((gyro-self.bias)*dt)))
            f = np.eye(6)
            f[:3, :3] -= skew(gyro-self.bias)*dt
            f[:3, 3:] = -np.eye(3)*dt
            self.p = covariance(f @ self.p @ f.T + process)
        if not gravity_ok:
            return False, None
        observation = accel / np.linalg.norm(accel)
        noise = np.eye(3) * .04**2
        if self.kind == "ukf":
            offsets = np.linalg.cholesky(6*self.p).T
            points = np.vstack([np.zeros(6), offsets, -offsets])
            zs = np.array([rotation(multiply(self.q, exp_q(d[:3]))).T[:, 2] for d in points])
            predicted = wm @ zs
            dz = zs - predicted
            s = (dz.T * wc) @ dz + noise
            cross = (points.T * wc) @ dz
        else:
            predicted = rotation(self.q).T[:, 2]
            h = np.zeros((3, 6))
            h[:, :3] = skew(predicted)
            cross = self.p @ h.T
            s = h @ cross + noise
        innovation = observation - predicted
        nis = float(innovation @ np.linalg.solve(s, innovation))
        if not math.isfinite(nis) or nis > 16.27:
            return False, nis
        k = np.linalg.solve(s, cross.T).T
        error = k @ innovation
        self.q = unit(multiply(self.q, exp_q(error[:3])))
        self.bias += error[3:]
        updated = self.p - k @ s @ k.T
        # Error-state reset after injection; Joseph form in the EKF branch.
        if self.kind == "ekf":
            ikh = np.eye(6)-k@h
            updated = ikh@self.p@ikh.T+k@noise@k.T
        reset = np.eye(6)
        reset[:3, :3] -= .5*skew(error[:3])
        self.p = covariance(reset @ updated @ reset.T)
        return True, nis

    def update(self, accel_g, gyro_dps, stamp):
        started = self.clock()
        try:
            a, g = np.asarray(accel_g, dtype=float), np.asarray(gyro_dps, dtype=float)
            if a.shape != (3,) or g.shape != (3,) or not np.isfinite(np.r_[a, g, stamp]).all():
                raise ValueError("nonfinite_imu")
            dt = .02 if self.last is None else stamp-self.last
            if not 0 < dt <= .1:
                raise ValueError("imu_gap_or_clock_reversal")
            if max(abs(a)) >= 1.99 or max(abs(g)) >= 249:
                raise ValueError("imu_saturated")
            mount = np.asarray(self.config["mount"], dtype=float)
            a, g = mount@a, mount@(g-np.asarray(self.config["gyro_bias_dps"]))
            raw_norm = float(np.linalg.norm(a))
            if raw_norm < .1:
                raise ValueError("gravity_unavailable")
            if self.filtered_a is None:
                self.filtered_a, self.filtered_g = a.copy(), g.copy()
            for name, value, hz in [("filtered_a", a, "accel_lpf_hz"), ("filtered_g", g, "gyro_lpf_hz")]:
                old = getattr(self, name)
                setattr(self, name, old + (-math.expm1(-2*math.pi*self.config[hz]*dt))*(value-old))
            gravity_ok = .8 <= raw_norm <= 1.2
            self.last = stamp
            nis = None
            if self.q is None:
                if not gravity_ok:
                    raise ValueError("awaiting_gravity")
                self.q = initial_q(self.filtered_a)
                ok = True
            else:
                ok, nis = self._step(np.deg2rad(self.filtered_g), self.filtered_a, dt, gravity_ok)
            self.rejected = 0 if ok else self.rejected+1
            self.accepted += int(ok)
            if ok:
                self.last_gravity = stamp
            gb = rotation(self.q).T[:, 2]
            roll, pitch = math.atan2(gb[1], gb[2]), math.atan2(-gb[0], math.hypot(gb[1], gb[2]))
            tilt_std = math.degrees(math.sqrt(float(max(self.p[0, 0], self.p[1, 1]))))
            healthy = self.accepted >= 4 and self.rejected < 5 and tilt_std < 15
            elapsed = (self.clock()-started)*1000
            self.overruns = self.overruns+1 if elapsed > self.config["budget_ms"] else 0
            switched = False
            if self.overruns >= 3 and self.kind == "ukf" and self.config["estimator"] == "auto" and healthy:
                self.kind, self.overruns, switched = "ekf", 0, True
            elif self.overruns >= 3:
                healthy = False
            gravity_recent = 0 <= stamp-self.last_gravity < .5
            candidate = True if gb[2] < -.35 else False if gb[2] > .35 else None
            if candidate != self.flip_candidate:
                self.flip_candidate, self.flip_since = candidate, stamp
            if candidate is not None and stamp-self.flip_since >= .5 and gravity_recent and tilt_std < 15:
                self.inverted = candidate
            result = dict(valid=True, healthy=healthy, reason="ok" if healthy else "estimator_degraded",
                algorithm=self.kind, switched_to_ekf=switched, timestamp=stamp, elapsed_ms=elapsed,
                quaternion=self.q.tolist(), roll_deg=math.degrees(roll), pitch_deg=math.degrees(pitch),
                gravity_body=gb.tolist(), linear_accel_body_m_s2=((self.filtered_a-gb)*9.80665).tolist(),
                gyro_dps=self.filtered_g.tolist(), tilt_std_deg=tilt_std, nis=nis,
                gravity_recent=gravity_recent, inverted=self.inverted, display_rotation_deg=180 if self.inverted else 0,
                yaw_absolute=False)
        except (ValueError, TypeError, np.linalg.LinAlgError, FloatingPointError) as exc:
            result = dict(valid=False, healthy=False, reason=str(exc), timestamp=stamp,
                          inverted=self.inverted, display_rotation_deg=180 if self.inverted else 0)
        self.last_result = result
        return result
