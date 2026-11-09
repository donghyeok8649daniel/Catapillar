"""Independent USB readers and coherent MPU6050 reads on one Pi host clock.

USB read midpoints are host estimates. Exposure synchronization remains a
measured rig property and is explicitly tagged in every recorded/live packet.
"""
from collections import deque
import math
import struct
import threading
import time
import uuid

from ..tank_stack.clock import monotonic
from .model import IMUSample, StereoPacket


class Acquisition:
    def __init__(self, config):
        self.config = config
        self.stop = threading.Event()
        self.condition = threading.Condition()
        self.frames = {"left": deque(maxlen=4), "right": deque(maxlen=4)}
        self.imu = deque()
        self.error = None
        self.threads = []

    def _fail(self, error):
        with self.condition:
            self.error = str(error)
            self.stop.set()
            self.condition.notify_all()

    def _camera(self, role):
        camera = None
        try:
            import cv2
            camera = cv2.VideoCapture(self.config[role+"_camera"])
            if not camera.isOpened():
                raise OSError(f"Cannot open {role} camera")
            for key, value in ((cv2.CAP_PROP_FRAME_WIDTH, self.config["width"]),
                               (cv2.CAP_PROP_FRAME_HEIGHT, self.config["height"]),
                               (cv2.CAP_PROP_FPS, self.config["fps"]), (cv2.CAP_PROP_BUFFERSIZE, 1)):
                camera.set(key, value)
            while not self.stop.is_set():
                before = monotonic()
                ok, frame = camera.read()
                after = monotonic()
                if not ok or after-before > 1:
                    raise OSError(f"{role} camera read failed or stalled")
                if frame.shape[:2] != (self.config["height"], self.config["width"]):
                    raise ValueError("Camera resolution differs from requested calibration resolution")
                ok, jpeg = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, 85])
                if not ok:
                    raise OSError("Camera JPEG encoding failed")
                with self.condition:
                    self.frames[role].append(((before+after)/2, jpeg.tobytes()))
                    self.condition.notify_all()
        except Exception as exc:
            self._fail(exc)
        finally:
            if camera is not None:
                camera.release()

    def _imu(self):
        bus = None
        try:
            from smbus2 import SMBus
            bus = SMBus(self.config["imu_bus"])
            address = None
            for candidate in (0x68, 0x69):
                try:
                    if bus.read_byte_data(candidate, 0x75) == 0x68:
                        address = candidate
                        break
                except OSError:
                    continue
            if address is None:
                raise OSError("MPU6050 not detected; run i2cdetect -l and i2cdetect -y 3")
            rate = self.config["imu_rate_hz"]
            for register, value in ((0x6B, 1), (0x6C, 0), (0x1B, 0), (0x1C, 0), (0x1A, 3), (0x19, round(1000/rate)-1)):
                bus.write_byte_data(address, register, value)
            self.stop.wait(.1)
            deadline = monotonic()
            while not self.stop.is_set():
                before = monotonic()
                raw = struct.unpack(">7h", bytes(bus.read_i2c_block_data(address, 0x3B, 14)))
                after = monotonic()
                if max(abs(v) for v in raw[:3]) >= 32600 or max(abs(v) for v in raw[4:]) >= 32600:
                    raise ValueError("MPU6050 saturated; configure and recalibrate a suitable range")
                sample = IMUSample((before+after)/2, tuple(v*9.80665/16384 for v in raw[:3]),
                                   tuple(math.radians(v/131) for v in raw[4:]))
                with self.condition:
                    if len(self.imu) >= 3000:
                        raise ValueError("Pi IMU buffer overflow; receiver/cameras too slow")
                    self.imu.append(sample)
                    self.condition.notify_all()
                deadline = max(deadline+1/rate, after)
                self.stop.wait(max(0, deadline-monotonic()))
        except Exception as exc:
            self._fail(f"IMU: {exc}; inspect /dev/i2c-{self.config['imu_bus']}")
        finally:
            if bus is not None:
                bus.close()

    def packets(self):
        session, seq = uuid.uuid4().hex, 0
        targets = [(self._imu, ()), (self._camera, ("left",)), (self._camera, ("right",))]
        for target, args in targets:
            thread = threading.Thread(target=target, args=args, daemon=True)
            self.threads.append(thread)
            thread.start()
        last_progress = monotonic()
        try:
            while not self.stop.is_set():
                packet = None
                with self.condition:
                    left, right = self.frames["left"], self.frames["right"]
                    if left and right and self.imu:
                        lt, lj = left[0]
                        rt, rj = right[0]
                        if abs(lt-rt)*1000 > self.config["max_stereo_skew_ms"]:
                            (left if lt < rt else right).popleft()
                        elif self.imu[-1].t >= max(lt, rt)+.05:
                            # IMU starts before cameras and one future guard sample
                            # allows calibrated offsets/boundary interpolation.
                            window = tuple(self.imu)
                            if window[0].t <= min(lt, rt):
                                seq += 1
                                packet = StereoPacket(session, seq, lt, rt, "host_read_midpoint", window, lj, rj)
                            left.popleft()
                            right.popleft()
                            while len(self.imu) > 1 and self.imu[1].t <= min(lt, rt):
                                self.imu.popleft()
                    if packet is None:
                        self.condition.wait(.01)
                if packet is not None:
                    last_progress = monotonic()
                    yield packet
                if monotonic()-last_progress > 5:
                    raise OSError("No synchronized stereo/IMU packet in 5 seconds; inspect cameras, skew and I2C")
            if self.error:
                raise OSError(self.error)
        finally:
            self.stop.set()
            for thread in self.threads:
                thread.join(timeout=1)
