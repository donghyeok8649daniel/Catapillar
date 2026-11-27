"""Estimate camera roll relative to the first view for the operator display."""
from concurrent.futures import ThreadPoolExecutor
import math
import queue
import threading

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


class DisplayRoll:
    def __init__(self, weights=None):
        self.pending = queue.Queue(maxsize=1)
        self.crops = ThreadPoolExecutor(max_workers=3, thread_name_prefix="roll-crop")
        self.weights = weights
        self.semantic_queue = queue.Queue(maxsize=1)
        self.semantic_result = None
        self.semantic_state = "off"
        self.last_submission = -math.inf
        # A logistic patch classifier, updated from reliable geometric consensus.
        # Features: bias, object confidence, crop agreement, forward/backward error.
        self.coefficients = np.array([0., -2., 1., -1.])
        self.previous = None
        self.source = None
        self.last_time = 0
        self.angle = 0.0
        self.inverted = False

    def submit(self, channel, frame, timestamp):
        keep_latest(self.pending, (channel, frame, timestamp))
        if self.weights and timestamp - self.last_submission >= 0.25:
            self.last_submission = timestamp
            keep_latest(self.semantic_queue, (channel, frame, timestamp))

    def detect_objects(self):
        try:
            from ultralytics import YOLO
            model = YOLO(str(self.weights), task="detect")
            while True:
                channel, frame, stamp = self.semantic_queue.get()
                image = cv2.resize(frame, (320, 180))
                result = model.predict(image, imgsz=320, device="cpu", verbose=False,
                                       classes=[0, 1, 2, 3, 5, 7, 15, 16, 73])[0]
                self.semantic_result = (channel, stamp, result.boxes.data.cpu().numpy())
                self.semantic_state = "ready"
        except Exception as error:
            self.semantic_state = "unavailable"
            print(f"Display roll object weighting unavailable: {error}", flush=True)

    def run(self):
        if self.weights:
            self.semantic_state = "loading"
            threading.Thread(target=self.detect_objects, name="roll-yolo", daemon=True).start()
        while True:
            channel, frame, timestamp = self.pending.get()
            try:
                self.observe(channel, frame, timestamp)
            except cv2.error:
                self.previous = None

    def observe(self, channel, frame, timestamp):
        gray = cv2.cvtColor(cv2.resize(frame, (320, 180)), cv2.COLOR_BGR2GRAY)
        old = self.previous
        adjacent = channel == self.source and 0 < timestamp - self.last_time < 0.5
        previous_time = self.last_time
        self.previous, self.source, self.last_time = gray, channel, timestamp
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
        semantic = self.semantic_result
        if semantic and semantic[0] == channel and 0 <= previous_time-semantic[1] <= 0.35:
            for x1, y1, x2, y2, conf, _ in semantic[2]:
                inside = (a[:, 0]>=x1) & (a[:, 0]<=x2) & (a[:, 1]>=y1) & (a[:, 1]<=y2)
                object_conf[inside] = np.maximum(object_conf[inside], conf)
        # Seed the background hypothesis using balanced crops and low object confidence.
        seed = object_conf < 0.5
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
        weights = balance * prob * agrees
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
        if support.sum() >= 0.75 * covered.sum():
            gradient = features.T @ ((agrees - prob)*balance) / balance.sum()
            self.coefficients = np.clip(self.coefficients + 0.03*gradient, -5, 5)
        self.angle = (self.angle + delta + 180) % 360 - 180
        if abs(self.angle) > 105:
            self.inverted = True
        elif abs(self.angle) < 75:
            self.inverted = False
