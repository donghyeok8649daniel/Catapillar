"""Estimate camera roll relative to the first view for the operator display."""
from concurrent.futures import ThreadPoolExecutor
import math
import queue
import threading
import time

import cv2
import numpy as np


def crop_points(args):
    gray, x, y = args
    crop = gray[y:y+45, x:x+40]
    pts = cv2.goodFeaturesToTrack(crop, 12, 0.02, 4)
    return pts + np.float32([x, y]) if pts is not None else None


def keep_latest(buffer, item):
    # Each queue has one producer. Replace pending work without waiting on inference.
    try:
        buffer.put_nowait(item)
    except queue.Full:
        try:
            buffer.get_nowait()
        except queue.Empty:
            pass
        buffer.put_nowait(item)


class RateNotch:
    """Prewarped state-variable notch on angular rate; bypass under-sampled intervals."""
    def __init__(self, hz, q=8):
        self.hz, self.q = hz,q
        self.low = None
        self.band = 0.

    def apply(self, rate, dt):
        if self.hz <= 0 or dt <= 0 or dt*self.hz >= .45 or self.low is None:
            self.low, self.band = rate,0.
            return rate
        g = math.tan(math.pi*self.hz*dt)
        band = (self.band+g*(rate-self.low))/(1+g*(g+1/self.q))
        low = self.low+g*band
        self.band, self.low = 2*band-self.band, 2*low-self.low
        return rate-band/self.q


class DisplayRoll:
    reference_camera = 1  # B is the sole camera used for the upright/inverted bit.

    def __init__(self, semantics=None, notch_hz=0):
        self.pending = queue.Queue(maxsize=1)
        self.crops = ThreadPoolExecutor(max_workers=3, thread_name_prefix="roll-crop")
        self.semantics = semantics
        self.notch = RateNotch(notch_hz)
        self.session = None
        self.anchor = threading.Event()
        self.referenced = False
        self.last_fit = -math.inf
        self.live = 0.
        # A logistic patch classifier, updated from reliable geometric consensus.
        # Features: bias, object confidence, crop agreement, forward/backward error.
        self.coefficients = np.array([0., -2., 1., -1.])
        self.previous = None
        self.source = None
        self.last_time = 0
        self.angle = 0.0
        self.inverted = False
        self.display_inverted = False
        self.initial_reference = True

    def submit(self, channel, frame, timestamp, session=None, train=True):
        if channel == self.reference_camera:
            keep_latest(self.pending, (channel, frame, timestamp, session, train))

    def orientation(self):
        if not self.referenced or time.monotonic()-self.live > .5:
            return "unknown"
        return "inverted" if self.inverted else "upright"

    def run(self):
        while True:
            channel, frame, timestamp, session, train = self.pending.get()
            try:
                self.observe(channel, frame, timestamp, session, train)
            except cv2.error:
                self.previous = None

    def observe(self, channel, frame, timestamp, session=None, train=True):
        if channel != self.reference_camera:
            return
        gray = cv2.cvtColor(cv2.resize(frame, (320, 180)), cv2.COLOR_BGR2GRAY)
        old = self.previous
        adjacent = session is self.session and channel == self.source and 0 < timestamp - self.last_time < 0.5
        self.session = session
        previous_time = self.last_time
        self.previous, self.source, self.last_time = gray, channel, timestamp
        if not adjacent or timestamp-self.last_fit > .5:
            self.referenced = False
            self.notch.low = None
        if self.anchor.is_set():
            self.anchor.clear()
            self.angle, self.inverted, self.referenced = 0.,False,True
            self.initial_reference = False
            self.display_inverted = False
            self.last_fit, self.live = timestamp,time.monotonic()
            self.notch.low = None
            return
        if old is None or not adjacent:
            return
        tiles = ((old, x, y) for y in range(0, 180, 45) for x in range(0, 320, 40))
        batches = [pts for pts in self.crops.map(crop_points, tiles) if pts is not None]
        if not batches:
            return
        points = np.concatenate(batches)
        if len(points) < 12:
            return
        tracked, valid, _ = cv2.calcOpticalFlowPyrLK(old, gray, points, None)
        back, back_valid, _ = cv2.calcOpticalFlowPyrLK(gray, old, tracked, None)
        good = (valid.ravel() > 0) & (back_valid.ravel() > 0)
        fb = np.linalg.norm((back - points).reshape(-1, 2), axis=1)
        good &= fb < 1.5
        a, b = points[good], tracked[good]
        if len(a) < 12:
            return
        a, b = a.reshape(-1, 2), b.reshape(-1, 2)
        cell = a[:, 0].astype(int)//40 + 8*(a[:, 1].astype(int)//45)
        counts = np.bincount(cell, minlength=32)
        object_conf = np.zeros(len(a))
        object_weight = np.ones(len(a))
        if self.semantics:
            tracks = self.semantics.recent("yolo", channel, previous_time, session)
            for track in tracks or []:
                x1, y1, x2, y2 = track["box"]
                inside = (a[:, 0]>=x1) & (a[:, 0]<=x2) & (a[:, 1]>=y1) & (a[:, 1]<=y2)
                prob = track["background"]
                object_conf[inside] = np.maximum(object_conf[inside], 1-prob)
                object_weight[inside] = np.minimum(object_weight[inside], prob)
        # Seed the background hypothesis using balanced crops and low object confidence.
        seed = object_conf <= 0.7
        if seed.sum() < 12 or len(np.unique(cell[seed])) < 6:
            return
        matrix, _ = cv2.estimateAffinePartial2D(a[seed], b[seed], ransacReprojThreshold=2)
        if matrix is None:
            return
        residual = np.linalg.norm(a @ matrix[:, :2].T + matrix[:, 2] - b, axis=1)
        agrees = residual < 2.0
        votes = np.bincount(cell, weights=agrees, minlength=32) / np.maximum(counts, 1)
        covered = counts >= 2
        support = covered & (votes >= 0.6)
        if support.sum() < max(6, covered.sum()*0.6):
            return
        if np.any(np.ptp(a[agrees], axis=0) < [90, 55]):
            return

        features = np.column_stack((np.ones(len(a)), object_conf, votes[cell], fb[good]))
        prob = 1 / (1 + np.exp(-np.clip(features @ self.coefficients, -16, 16)))
        balance = 1 / counts[cell]
        weights = balance * prob * agrees * object_weight
        weights /= weights.sum()
        # Weighted 2D similarity fit. Translation is removed before estimating roll.
        ac = a - weights @ a
        bc = b - weights @ b
        dot = weights @ np.sum(ac*bc, axis=1)
        cross = weights @ (ac[:, 0]*bc[:, 1] - ac[:, 1]*bc[:, 0])
        scale = math.hypot(dot, cross) / max(weights @ np.sum(ac*ac, axis=1), 1e-8)
        delta = math.degrees(math.atan2(cross, dot))
        if not 0.8 <= scale <= 1.25 or abs(delta) > 35:
            return
        if train and support.sum() >= 0.75 * covered.sum():
            gradient = features.T @ ((agrees - prob)*balance) / balance.sum()
            self.coefficients = np.clip(self.coefficients + 0.03*gradient, -5, 5)
        dt = timestamp-previous_time
        if self.initial_reference:
            self.angle, self.inverted, self.referenced = 0.,False,True
            self.initial_reference = False
        delta = self.notch.apply(delta/dt, dt)*dt
        self.last_fit, self.live = timestamp,time.monotonic()
        self.angle = (self.angle + delta + 180) % 360 - 180
        if abs(self.angle) > 105:
            self.inverted = True
        elif abs(self.angle) < 75:
            self.inverted = False
        if self.referenced:
            self.display_inverted = self.inverted
