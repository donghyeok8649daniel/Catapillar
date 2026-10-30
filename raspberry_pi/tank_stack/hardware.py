"""Owned IMU worker process; a stuck I2C transaction cannot block the host loop."""
from __future__ import annotations

import queue
import struct
import time
from .clock import monotonic


def put_latest(output, message):
    try:
        output.put_nowait(message)
    except queue.Full:
        try:
            output.get_nowait()
        except queue.Empty:
            pass
        try:
            output.put_nowait(message)
        except queue.Full:
            pass


def next_deadline(previous, finished, period=.02):
    """Skip missed slots; never replay a burst with duplicate host timestamps."""
    planned = previous+period
    return planned if planned > finished else finished+period


def imu_worker(config, output, stop):
    bus = None
    try:
        from smbus2 import SMBus
        bus = SMBus(config["bus"])
        address = None
        for candidate in ([config["address"]] if config["address"] is not None else [0x68, 0x69]):
            try:
                if bus.read_byte_data(candidate, 0x75) == 0x68:
                    address = candidate
                    break
            except OSError:
                continue
        if address is None:
            raise OSError("MPU6050 not detected at 0x68/0x69")
        for reg, value in [(0x6B, 1), (0x6C, 0), (0x1B, 0), (0x1C, 0), (0x1A, 5), (0x19, 19)]:
            bus.write_byte_data(address, reg, value)
        stop.wait(.1)
        deadline = monotonic()
        while not stop.is_set():
            raw = struct.unpack(">7h", bytes(bus.read_i2c_block_data(address, 0x3B, 14)))
            put_latest(output, dict(kind="imu", timestamp=monotonic(),
                accel=[x/16384 for x in raw[:3]], gyro=[x/131 for x in raw[4:]],
                temperature_c=raw[3]/340+36.53, raw=list(raw), address=address))
            finished = monotonic()
            deadline = next_deadline(deadline, finished)
            stop.wait(deadline-finished)
    except Exception as exc:
        put_latest(output, dict(kind="imu_error", error=f"{exc}; check i2cdetect -l and i2cdetect -y {config['bus']}"))
    finally:
        if bus is not None:
            bus.close()


class SimPair:
    """Clearly labelled software plant, never a physical readiness claim."""
    def __init__(self):
        self.rpms = dict(drive=0., steering=0.)
        self.target = self.rpms.copy()
        self.live = False
        self.previous = None

    def poll(self, now):
        dt = .02 if self.previous is None else max(0, min(.1, now-self.previous))
        self.previous = now
        for role in self.rpms:
            self.rpms[role] += min(1., dt/.15)*(self.target[role]-self.rpms[role])

    def problem(self, now):
        return None

    def arm(self, now):
        self.live = True

    def send(self, rpms, now):
        if self.live:
            self.target = rpms.copy()

    def stop(self):
        self.live = False
        self.target = dict(drive=0., steering=0.)

    def measured(self):
        return self.rpms.copy()

    def snapshot(self):
        return dict(simulation=True, rpm=self.measured(), physical_armed=None)

    def close(self):
        self.stop()
