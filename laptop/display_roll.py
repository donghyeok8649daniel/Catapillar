"""Estimate camera roll relative to the first view for the operator display."""
import math
import queue
import threading

import cv2
import numpy as np


class DisplayRoll:
    def __init__(self):
        self.pending = queue.Queue(maxsize=1)
        self.previous = None
        self.source = None
        self.last_time = 0
        self.angle = 0.0
        self.inverted = False

    def submit(self, channel, frame, timestamp):
        # Drop analysis work under load so it never holds up the JPEG receiver.
        if not self.pending.full():
            self.pending.put_nowait((channel, frame, timestamp))

    def run(self):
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
        self.previous, self.source, self.last_time = gray, channel, timestamp
        if old is None or not adjacent:
            return
        points = cv2.goodFeaturesToTrack(old, 120, 0.015, 9)
        if points is None or len(points) < 12:
            return
        tracked, valid, _ = cv2.calcOpticalFlowPyrLK(old, gray, points, None)
        back, back_valid, _ = cv2.calcOpticalFlowPyrLK(gray, old, tracked, None)
        good = (valid.ravel() > 0) & (back_valid.ravel() > 0)
        good &= np.linalg.norm((back - points).reshape(-1, 2), axis=1) < 1.5
        a, b = points[good], tracked[good]
        if len(a) < 12:
            return
        matrix, mask = cv2.estimateAffinePartial2D(a, b, ransacReprojThreshold=2)
        if matrix is None or mask.sum() < max(12, 0.65 * len(a)):
            return
        spread = np.ptp(a[mask.ravel() > 0].reshape(-1, 2), axis=0)
        if spread[0] < 90 or spread[1] < 55:
            return
        scale = math.hypot(matrix[0, 0], matrix[1, 0])
        delta = math.degrees(math.atan2(matrix[1, 0], matrix[0, 0]))
        if not 0.8 <= scale <= 1.25 or abs(delta) > 35:
            return
        self.angle = (self.angle + delta + 180) % 360 - 180
        if abs(self.angle) > 105:
            self.inverted = True
        elif abs(self.angle) < 75:
            self.inverted = False
