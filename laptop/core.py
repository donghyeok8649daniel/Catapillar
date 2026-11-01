"""Dependency-free frame handoff and scheduling, shared by live and test sources."""
from collections import deque
from dataclasses import dataclass
from threading import Lock
from time import monotonic_ns
from typing import Any


@dataclass(frozen=True)
class Frame:
    camera_id: str
    stream_session_id: str
    frame_id: int
    recv_monotonic_ns: int
    width: int
    height: int
    image: Any

    def age_ms(self, now_ns=None):
        now_ns = monotonic_ns() if now_ns is None else now_ns
        return (now_ns - self.recv_monotonic_ns) / 1_000_000


@dataclass(frozen=True)
class DetectionResult:
    frame: Frame
    infer_start_monotonic_ns: int
    infer_end_monotonic_ns: int
    model_id: str
    detections: tuple


class CameraState:
    """One pending input and one result. Readers never mutate image buffers."""

    def __init__(self, camera_id):
        self.camera_id = camera_id
        self.lock = Lock()
        self.pending = None
        self.latest = None
        self.result = None
        self.session = None
        self.error = None
        self.received = self.dropped = self.stale_dropped = 0
        self.inferred = self.read_errors = 0
        self.compressed_dropped = 0
        self.received_at = deque(maxlen=120)
        self.inferred_at = deque(maxlen=120)
        self.latencies = deque(maxlen=300)

    def new_session(self, session):
        with self.lock:
            self.session = session
            self.pending = self.latest = self.result = None
            self.received_at.clear()
            self.inferred_at.clear()

    def publish(self, frame):
        with self.lock:
            if frame.stream_session_id != self.session:
                return
            if self.pending is not None:
                self.dropped += 1
            self.pending = self.latest = frame
            self.received += 1
            self.received_at.append(frame.recv_monotonic_ns)
            self.error = None

    def take(self, max_age_ms, now_ns=None):
        with self.lock:
            frame, self.pending = self.pending, None
            if frame is not None and frame.age_ms(now_ns) > max_age_ms:
                self.stale_dropped += 1
                return None
            return frame

    def complete(self, result, max_age_ms):
        with self.lock:
            if result.frame.stream_session_id != self.session:
                return False
            self.inferred += 1
            self.inferred_at.append(result.infer_end_monotonic_ns)
            self.latencies.append((result.infer_end_monotonic_ns -
                                   result.infer_start_monotonic_ns) / 1e6)
            if result.frame.age_ms(result.infer_end_monotonic_ns) > max_age_ms:
                self.stale_dropped += 1
                return False
            self.result = result
            return True

    def fail(self, error):
        with self.lock:
            self.error = str(error)
            self.read_errors += 1
            self.pending = self.result = None

    def preview(self, max_age_ms):
        with self.lock:
            if self.result and self.result.frame.age_ms() <= max_age_ms:
                return self.result.frame, self.result.detections
            return self.latest, ()

    def health(self, now_ns=None):
        now_ns = monotonic_ns() if now_ns is None else now_ns
        def rate(times):
            recent = [t for t in times if now_ns - t <= 2_000_000_000]
            return ((len(recent) - 1) * 1e9 / (recent[-1] - recent[0])
                    if len(recent) > 1 and recent[-1] > recent[0] else 0.0)
        with self.lock:
            values = sorted(self.latencies)
            return dict(camera_id=self.camera_id, session=self.session,
                        last_frame_age_ms=self.latest.age_ms(now_ns) if self.latest else None,
                        receive_fps=rate(self.received_at), inference_fps=rate(self.inferred_at),
                        received=self.received, inferred=self.inferred,
                        overwritten_frames=self.dropped, stale_dropped=self.stale_dropped,
                        compressed_overwritten_frames=self.compressed_dropped,
                        read_errors=self.read_errors, error=self.error,
                        inference_p95_ms=values[int((len(values)-1)*.95)] if values else None)


class FairScheduler:
    def __init__(self, states):
        self.states = states
        self.cursor = 0

    def next(self, max_age_ms):
        for _ in self.states:
            state = self.states[self.cursor]
            self.cursor = (self.cursor + 1) % len(self.states)
            frame = state.take(max_age_ms)
            if frame is not None:
                return state, frame
        return None
