"""Planar ego-motion from independent, rigidly mounted cameras and acknowledged drive commands."""
from collections import deque
from concurrent.futures import ThreadPoolExecutor
import json
import math
import threading
import time

import cv2
import numpy as np


def array(value, shape):
    result = np.asarray(value, dtype=float)
    if result.shape != shape or not np.isfinite(result).all():
        raise ValueError(f"Expected {shape} finite calibration values")
    return result


class GroundCamera:
    def __init__(self, cfg):
        uv = array(cfg["ground_uv"], (4, 2)).astype("float32")
        xy = array(cfg["ground_xy_m"], (4, 2)).astype("float32")
        if (np.any((uv < 0) | (uv > 1)) or not cv2.isContourConvex(uv)
                or not cv2.isContourConvex(xy)):
            raise ValueError("Ground references must be convex quadrilaterals in perimeter order")
        self.uv = uv
        self.ground = cv2.getPerspectiveTransform(uv, xy)
        # Ground-to-image projection plus the measured camera centre defines all bearing rays.
        centre = array(cfg["center_xyz_m"], (3,))
        if centre[2] <= 0:
            raise ValueError("Camera height must be positive")
        projection = np.linalg.inv(self.ground)
        vertical = -(projection @ [*centre[:2], 1]) / centre[2]
        self.bearings = np.linalg.inv(np.column_stack((projection[:, :2], vertical)))
        # Choose the sign pointing from the lens toward the calibrated floor.
        if (self.bearings @ [*uv.mean(axis=0), 1])[2] > 0:
            self.bearings *= -1
        self.centre = centre
        self.previous = None

    def observe(self, stamp, image):
        gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
        previous = self.previous
        self.previous = stamp, gray
        if previous is None:
            return None
        old_stamp, old = previous
        dt = stamp - old_stamp
        if not .005 < dt < .45 or old.shape != gray.shape:
            return None
        size = np.array(gray.shape[::-1], dtype=np.float32) - 1
        mask = np.zeros_like(gray)
        cv2.fillConvexPoly(mask, np.rint(self.uv * size).astype("int32"), 255)
        start = cv2.goodFeaturesToTrack(old, 180, .015, 6, mask=mask)
        if start is None or len(start) < 8:
            return None
        floor_count = len(start)
        outside = cv2.goodFeaturesToTrack(old, 140, .015, 6, mask=cv2.bitwise_not(mask))
        if outside is not None:
            start = np.concatenate((start, outside))
        end, valid, _ = cv2.calcOpticalFlowPyrLK(old, gray, start, None)
        if end is None:
            return None
        back, reverse, _ = cv2.calcOpticalFlowPyrLK(gray, old, end, None)
        if back is None:
            return None
        a, b = start.reshape(-1, 2), end.reshape(-1, 2)
        inside = np.all((b >= 0) & (b <= size), axis=1)
        keep = np.flatnonzero(inside & valid.ravel().astype(bool) & reverse.ravel().astype(bool)
                              & (np.linalg.norm(a-back.reshape(-1, 2), axis=1) < 1.0))
        pixels = np.rint(b[keep]).astype(int)
        other = keep[keep >= floor_count]
        other_a, other_b = a[other]/size, b[other]/size
        keep = keep[(keep < floor_count) & (mask[pixels[:, 1], pixels[:, 0]] != 0)]
        if len(keep) < 8:
            return None
        a, b = a[keep]/size, b[keep]/size
        p, q = [cv2.perspectiveTransform(pts[:, None], self.ground)[:, 0] for pts in (a, b)]
        affine, support = cv2.estimateAffinePartial2D(q, p, ransacReprojThreshold=.025)
        if affine is None:
            return None
        good = support.ravel().astype(bool)
        if good.sum() < max(8, .55*len(p)) or not .95 < np.linalg.norm(affine[:, 0]) < 1.05:
            return None
        p, q = p[good], q[good]
        x, y = p-p.mean(axis=0), q-q.mean(axis=0)
        spread = np.sqrt(np.mean(np.sum(y*y, axis=1)))
        if spread < .08:
            return None
        angle = math.atan2(np.sum(y[:, 0]*x[:, 1]-y[:, 1]*x[:, 0]), np.sum(x*y))
        c, s = math.cos(angle), math.sin(angle)
        rot = np.array([[c, -s], [s, c]])
        displacement = (p - q @ rot.T).mean(axis=0)
        residual = np.sqrt(np.mean((x-y @ rot.T)**2))
        noise = max(.002, residual) / (dt * math.sqrt(good.mean()))
        chord = np.dot(displacement, [math.cos(angle/2), math.sin(angle/2)])
        speed = chord / (dt*np.sinc(angle/(2*np.pi)))
        return (old_stamp, stamp, np.array([speed, angle/dt]),
                np.array([noise**2, (noise/spread)**2]), other_a, other_b)

    def ranges(self, obs, velocity):
        """Two-time triangulation of off-floor-ROI tracks, conditional on scene rigidity."""
        start, end, _, _, a, b = obs
        distance, angle = velocity*(end-start)
        c, s = math.cos(angle), math.sin(angle)
        rotation = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])
        chord = distance*np.sinc(angle/(2*np.pi))
        baseline = np.array([chord*math.cos(angle/2), chord*math.sin(angle/2), 0])
        baseline += rotation @ self.centre - self.centre
        rays = []
        for uv in (a, b):
            directions = np.column_stack((uv, np.ones(len(uv)))) @ self.bearings.T
            rays.append(directions/np.linalg.norm(directions, axis=1)[:, None])
        first, second = rays[0], rays[1] @ rotation.T
        cosines = np.sum(first*second, axis=1)
        denom = 1-cosines**2
        ok = denom > math.sin(math.radians(1.5))**2
        if not ok.any():
            return None
        f, g, cosines, denom = first[ok], second[ok], cosines[ok], denom[ok]
        r1 = (f@baseline - cosines*(g@baseline))/denom
        r2 = cosines*r1 - g@baseline
        error = np.linalg.norm(r1[:, None]*f-baseline-r2[:, None]*g, axis=1)
        good = (r1 > 0) & (r2 > 0) & (error < .02)
        return float(np.median(r2[good])) if good.sum() >= 4 else None


class VelocityFilter:
    def __init__(self):
        self.x = np.zeros(2)
        self.p = np.ones(2)
        self.stamp = None
        self.valid = False
        self.last_input = None

    def step(self, stamp, target, obs):
        dt = 0 if self.stamp is None else stamp-self.stamp
        if dt < 0:
            return None
        if dt > .6:
            self.__init__()
            dt = 0
        self.stamp = stamp
        if target is None and obs is None:
            if self.last_input is None or stamp-self.last_input > .6:
                self.valid = False
        else:
            self.last_input = stamp
        if target is not None:
            keep = math.exp(-dt/.3)
            self.x = keep*self.x + (1-keep)*target if self.valid else target.copy()
            self.p *= keep**2
            self.valid = True
        self.p += dt*(np.array([.3, .7]) if target is not None else np.array([.8, 1.5]))**2
        if obs is None:
            return None
        value, variance = obs
        gain = self.p/(self.p+variance)
        self.x += gain*(value-self.x)
        self.p *= 1-gain
        self.valid = True
        return gain.tolist()


class MotionFusion:
    def __init__(self, path):
        cfg = json.loads(path.read_text(encoding="utf-8"))
        self.cameras = [GroundCamera(cfg[c]) for c in "AB"]
        motor = cfg.get("motor")
        self.model = None
        if motor is not None:
            # Rows map the three bridge outputs to effective motor shaft rev/s.
            shaft = array(motor["shaft_rps_per_command"], (2, 3))
            output = array(motor["body_per_output_rev"], (2, 2))
            self.model = output @ np.diag([1/12, 1/15]) @ shaft
            self.neutral = array(motor["neutral"], (3,))
        self.commands = deque(maxlen=1024)
        self.condition = threading.Condition()
        self.closed = False
        self.generation = 0
        self.pending = None
        self.result = {}
        self.updated = 0.

    def reset(self):
        with self.condition:
            self.generation += 1
            self.pending = None
            self.result = {}
            self.updated = 0.

    def command(self, packet):
        if packet.get("type") != "node_accepted":
            return
        stamp = packet["sent_ns"]*1e-9
        ack = packet["ack_ns"]*1e-9
        values = array(packet["outputs"], (3,))
        if not math.isfinite(stamp) or not 0 <= ack-stamp <= .5:
            return
        with self.condition:
            self.commands.append((stamp, values, packet["boot_id"]))

    def submit(self, frames, boot):
        with self.condition:
            self.pending = self.generation, frames, boot
            self.condition.notify()

    def status(self):
        with self.condition:
            return self.result if time.monotonic()-self.updated < 1 else {}

    def close(self):
        with self.condition:
            self.closed = True
            self.condition.notify()

    def run(self):
        epoch = None
        with ThreadPoolExecutor(1, "motion-camera-A") as a, ThreadPoolExecutor(1, "motion-camera-B") as b:
            while True:
                with self.condition:
                    self.condition.wait_for(lambda: self.pending is not None or self.closed)
                    if self.closed:
                        return
                    generation, frames, boot = self.pending
                    self.pending = None
                if generation != epoch:
                    for camera in self.cameras:
                        camera.previous = None
                    kalman = VelocityFilter()
                    epoch = generation
                pools = (a, b)
                futures = [(i, stamp, pools[i].submit(self.cameras[i].observe, stamp, frame))
                           for i, stamp, frame in frames]
                events = []
                for i, stamp, job in futures:
                    try:
                        observation = job.result()
                    except (cv2.error, ValueError, np.linalg.LinAlgError):
                        observation = None
                    events.append((stamp, i, observation))
                gains, ranges, used = {}, {}, False
                for stamp, i, obs in sorted(events):
                    prior = kalman.stamp if kalman.stamp is not None else stamp
                    with self.condition:
                        records = ((t,v) for t,v,key in self.commands if key == boot and t <= prior and 0 <= stamp-t < .3)
                        record = max(records, key=lambda row: row[0], default=None)
                    cmd = record[1] if record else None
                    target = self.model @ (cmd-self.neutral) if self.model is not None and cmd is not None else None
                    used |= target is not None
                    gain = kalman.step(stamp, target, obs[2:4] if obs else None)
                    if gain is not None:
                        gains["AB"[i]] = gain
                        ranges["AB"[i]] = self.cameras[i].ranges(obs, kalman.x)
                result = dict(velocity=kalman.x.tolist() if kalman.valid else None, camera_gain=gains,
                              motor_used=used, range_m=ranges, variance=kalman.p.tolist())
                with self.condition:
                    if generation == self.generation:
                        self.result, self.updated = result, time.monotonic()
