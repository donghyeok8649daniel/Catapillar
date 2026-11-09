"""EuRoC-layout recording/replay, retaining raw SI IMU measurements."""
import csv
from datetime import datetime, timezone
import json
from pathlib import Path
import uuid

from .model import IMUSample, StereoPacket


class DatasetWriter:
    def __init__(self, parent):
        stamp = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ")
        self.path = Path(parent) / f"recording-{stamp}-{uuid.uuid4().hex[:8]}"
        self.path.mkdir(parents=True, exist_ok=False)
        self.files, self.writers = [], []
        for role in ("cam0", "cam1", "imu0"):
            folder = self.path / "mav0" / role
            (folder / "data").mkdir(parents=True)
            stream = (folder / "data.csv").open("x", newline="", encoding="utf-8")
            self.files.append(stream)
            self.writers.append(csv.writer(stream))
        self.writers[0].writerow(["#timestamp [ns]", "filename"])
        self.writers[1].writerow(["#timestamp [ns]", "filename"])
        self.writers[2].writerow(["#timestamp [ns]", "w_x [rad/s]", "w_y [rad/s]", "w_z [rad/s]", "a_x [m/s^2]", "a_y [m/s^2]", "a_z [m/s^2]"])
        self.last_imu, self.session = -1., None

    def write(self, packet):
        if self.session is None:
            self.session = packet.session
            (self.path / "source.json").write_text(json.dumps(dict(session=packet.session,
                timestamp_kind=packet.timestamp_kind, imu_units="m/s2, rad/s", version=1), indent=2), encoding="utf-8")
        if packet.session != self.session:
            raise ValueError("Recording session changed; start a new recording")
        for i, (role, timestamp, image) in enumerate((("cam0", packet.left_t, packet.left), ("cam1", packet.right_t, packet.right))):
            ns = round(timestamp * 1e9)
            name = f"{ns}_{packet.seq}.jpg"
            (self.path / "mav0" / role / "data" / name).write_bytes(image)
            self.writers[i].writerow([ns, name])
        for sample in packet.imu:
            if sample.t > self.last_imu:
                self.writers[2].writerow([round(sample.t*1e9), *sample.gyro, *sample.accel])
                self.last_imu = sample.t
        for stream in self.files:
            stream.flush()

    def close(self):
        for stream in self.files:
            stream.close()


def rows(path):
    with Path(path).open(newline="", encoding="utf-8-sig") as stream:
        for row in csv.reader(stream):
            if row and not row[0].lstrip().startswith("#"):
                yield row


def camera_index(root, role):
    folder = Path(root).resolve() / "mav0" / role
    result = []
    previous = -1.
    for stamp, filename, *rest in rows(folder / "data.csv"):
        timestamp = int(stamp) / 1e9
        image = (folder / "data" / filename).resolve()
        if not image.is_relative_to(folder / "data") or not image.is_file() or timestamp <= previous:
            raise ValueError("Invalid camera index/path or nonmonotonic timestamps")
        result.append((timestamp, image))
        previous = timestamp
    return result


def stereo_pairs(root, max_skew_ms=10):
    left, right = camera_index(root, "cam0"), camera_index(root, "cam1")
    i = j = 0
    while i < len(left) and j < len(right):
        lt, lp = left[i]
        rt, rp = right[j]
        if abs(lt-rt)*1000 <= max_skew_ms:
            yield lt, rt, lp, rp
            i += 1
            j += 1
        elif lt < rt:
            i += 1
        else:
            j += 1


def replay_packets(root, max_skew_ms=10):
    imu = []
    for row in rows(Path(root) / "mav0" / "imu0" / "data.csv"):
        if len(row) != 7:
            raise ValueError("Expected EuRoC IMU CSV with seven columns")
        imu.append(IMUSample.from_row([int(row[0])/1e9, *map(float, row[4:7]), *map(float, row[1:4])]))
    if not imu or any(a.t >= b.t for a, b in zip(imu, imu[1:])):
        raise ValueError("IMU data missing or out of order")
    kind = "dataset"
    metadata = Path(root) / "source.json"
    if metadata.is_file():
        kind = json.loads(metadata.read_text(encoding="utf-8"))["timestamp_kind"]
    session = uuid.uuid4().hex
    cursor = 0
    for seq, (lt, rt, lp, rp) in enumerate(stereo_pairs(root, max_skew_ms), 1):
        begin = max(0, cursor-1)
        while cursor < len(imu) and imu[cursor].t <= max(lt, rt) + .1:
            cursor += 1
        window = imu[begin:cursor]
        if not window:
            raise ValueError("IMU does not cover stereo images")
        yield StereoPacket(session, seq, lt, rt, kind, tuple(window), lp.read_bytes(), rp.read_bytes())
