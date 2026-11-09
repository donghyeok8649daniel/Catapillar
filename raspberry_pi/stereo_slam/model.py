"""One source clock, SI IMU units and bounded, versioned stereo packets."""
from __future__ import annotations

from dataclasses import dataclass
import json
import math
import struct

MAX_JPEG = 4 * 1024 * 1024
MAX_META = 512 * 1024
MAX_BODY = 2 * MAX_JPEG + MAX_META + 16
HEADER = struct.Struct("!4sIII")


def strict_json(data):
    def unique(items):
        result = {}
        for key, value in items:
            if key in result:
                raise ValueError("Duplicate JSON key")
            result[key] = value
        return result

    def invalid(value):
        raise ValueError("Nonfinite JSON number")

    result = json.loads(data, object_pairs_hook=unique, parse_constant=invalid)
    if not isinstance(result, dict):
        raise ValueError("JSON object required")
    return result


def finite(value):
    if type(value) not in (int, float) or not math.isfinite(value):
        raise ValueError("Finite numeric value required")
    return float(value)


@dataclass(frozen=True)
class IMUSample:
    t: float
    accel: tuple[float, float, float]
    gyro: tuple[float, float, float]

    @classmethod
    def from_row(cls, row):
        if not isinstance(row, (list, tuple)) or len(row) != 7:
            raise ValueError("IMU row requires t, ax, ay, az, gx, gy, gz")
        values = [finite(v) for v in row]
        if values[0] < 0 or any(abs(v) > 200 for v in values[1:4]) or any(abs(v) > 40 for v in values[4:]):
            raise ValueError("IMU timestamp/range invalid; expected m/s² and rad/s")
        return cls(values[0], tuple(values[1:4]), tuple(values[4:]))

    def row(self):
        return [self.t, *self.accel, *self.gyro]


@dataclass(frozen=True)
class StereoPacket:
    session: str
    seq: int
    left_t: float
    right_t: float
    timestamp_kind: str
    imu: tuple[IMUSample, ...]
    left: bytes
    right: bytes

    @property
    def skew_ms(self):
        return abs(self.left_t - self.right_t) * 1000

    def encode(self):
        meta = json.dumps(dict(version=1, session=self.session, seq=self.seq,
            left_t=self.left_t, right_t=self.right_t, timestamp_kind=self.timestamp_kind,
            imu=[s.row() for s in self.imu]), allow_nan=False, separators=(",", ":")).encode()
        body = HEADER.pack(b"CSV1", len(meta), len(self.left), len(self.right)) + meta + self.left + self.right
        # Use identical validation for files, sender and network ingress.
        decode_packet(body)
        return body


def decode_packet(body):
    if not HEADER.size <= len(body) <= MAX_BODY:
        raise ValueError("Stereo packet size invalid")
    magic, meta_size, left_size, right_size = HEADER.unpack_from(body)
    if magic != b"CSV1" or not 0 < meta_size <= MAX_META:
        raise ValueError("Stereo packet header invalid")
    if not 0 < left_size <= MAX_JPEG or not 0 < right_size <= MAX_JPEG:
        raise ValueError("JPEG size invalid")
    if len(body) != HEADER.size + meta_size + left_size + right_size:
        raise ValueError("Stereo packet length mismatch")
    start = HEADER.size
    meta = strict_json(body[start:start+meta_size])
    if set(meta) != {"version", "session", "seq", "left_t", "right_t", "timestamp_kind", "imu"} or type(meta["version"]) is not int or meta["version"] != 1:
        raise ValueError("Unsupported stereo packet schema")
    session, seq = meta["session"], meta["seq"]
    if not isinstance(session, str) or not session.isascii() or not 1 <= len(session) <= 64 or not all(c.isalnum() or c in "-_" for c in session):
        raise ValueError("Invalid source session")
    if type(seq) is not int or not 1 <= seq < 2**53:
        raise ValueError("Invalid source sequence")
    left_t, right_t = finite(meta["left_t"]), finite(meta["right_t"])
    if min(left_t, right_t) < 0:
        raise ValueError("Negative camera timestamp")
    kind = meta["timestamp_kind"]
    if kind not in ("sensor", "host_read_midpoint", "dataset", "demo"):
        raise ValueError("Unknown timestamp provenance")
    rows = meta["imu"]
    if not isinstance(rows, list) or not 1 <= len(rows) <= 3000:
        raise ValueError("Expected 1..3000 IMU samples")
    imu = tuple(IMUSample.from_row(row) for row in rows)
    if any(a.t >= b.t for a, b in zip(imu, imu[1:])):
        raise ValueError("IMU timestamps must strictly increase")
    start += meta_size
    left, right = body[start:start+left_size], body[start+left_size:]
    if any(not image.startswith(b"\xff\xd8") or not image.endswith(b"\xff\xd9") for image in (left, right)):
        raise ValueError("JPEG framing invalid")
    return StereoPacket(session, seq, left_t, right_t, kind, imu, left, right)
