"""Preserve IMU continuity even when a slow SLAM worker skips camera frames."""
from collections import deque

from .model import IMUSample


class IMUBuffer:
    def __init__(self, max_gap=.05, capacity=4000, offset=0.):
        self.samples = deque()
        self.max_gap, self.capacity, self.offset = max_gap, capacity, offset

    def append(self, incoming):
        # Validate the whole append before changing the buffer.
        new = []
        last = self.samples[-1] if self.samples else None
        known = {s.t: s for s in self.samples}
        for sample in incoming:
            sample = IMUSample(sample.t + self.offset, sample.accel, sample.gyro)
            if last is not None and sample.t <= last.t:
                if sample.t in known and sample != known[sample.t]:
                    raise ValueError("Conflicting repeated IMU sample")
                continue
            if last is not None and sample.t - last.t > self.max_gap + 1e-7:
                raise ValueError("IMU sample gap exceeds configured limit")
            new.append(sample)
            last = sample
        if len(self.samples) + len(new) > self.capacity:
            raise ValueError("IMU buffer overflow; restart tracking to reinitialize")
        self.samples.extend(new)

    def interval(self, start, end):
        samples = list(self.samples)
        if start >= end or not samples or samples[0].t > start or samples[-1].t < end:
            raise ValueError("IMU does not bracket the camera interval")

        def interpolate(t):
            for sample in samples:
                if sample.t == t:
                    return sample
            for a, b in zip(samples, samples[1:]):
                if a.t < t < b.t:
                    fraction = (t-a.t)/(b.t-a.t)
                    accel = tuple(x + fraction*(y-x) for x, y in zip(a.accel, b.accel))
                    gyro = tuple(x + fraction*(y-x) for x, y in zip(a.gyro, b.gyro))
                    return IMUSample(t, accel, gyro)
            raise ValueError("Cannot interpolate IMU boundary")

        window = [interpolate(start)] + [s for s in samples if start < s.t < end] + [interpolate(end)]
        if any(b.t-a.t > self.max_gap + 1e-7 for a, b in zip(window, window[1:])):
            raise ValueError("IMU gap in preintegration interval")
        return window

    def discard_before(self, t):
        # Keep one sample preceding t to interpolate the next interval boundary.
        while len(self.samples) > 1 and self.samples[1].t <= t:
            self.samples.popleft()
