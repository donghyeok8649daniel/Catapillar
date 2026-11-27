"""Pinhole stereo calibration, rectification and explicit camera/IMU extrinsics."""
import json
from pathlib import Path

import numpy as np

from .dataset import stereo_pairs, rows
from .model import finite, strict_json


def rotation_matrix(value):
    matrix = np.asarray(value, dtype=float)
    if matrix.shape != (3, 3) or not np.isfinite(matrix).all() or not np.allclose(matrix.T@matrix, np.eye(3), atol=1e-4) or not np.isclose(np.linalg.det(matrix), 1, atol=1e-4):
        raise ValueError("Expected a proper SO(3) rotation matrix")
    return matrix


def transform(value):
    matrix = np.asarray(value, dtype=float)
    if matrix.shape != (4, 4) or not np.isfinite(matrix).all() or not np.allclose(matrix[3], [0, 0, 0, 1]):
        raise ValueError("Expected a finite homogeneous 4x4 transform")
    rotation_matrix(matrix[:3, :3])
    return matrix


class Calibration:
    def __init__(self, data):
        self.data = data
        if data.get("version") != 1:
            raise ValueError("Unsupported calibration version")
        size = data.get("image_size", [])
        if len(size) != 2 or any(type(v) is not int or not 120 <= v <= 4096 for v in size):
            raise ValueError("Invalid calibration image_size")
        self.size = tuple(size)
        self.k, self.dist = [], []
        for role in ("left", "right"):
            k = np.asarray(data["K_"+role], dtype=float)
            d = np.asarray(data["D_"+role], dtype=float).reshape(-1)
            if k.shape != (3, 3) or not np.isfinite(k).all() or min(k[0, 0], k[1, 1]) <= 0 or not np.allclose(k[2], [0, 0, 1]) or abs(k[0, 1]) > 1e-8:
                raise ValueError("Invalid pinhole camera intrinsics")
            if d.size != 5 or not np.isfinite(d).all():
                raise ValueError("Expected five pinhole distortion coefficients")
            self.k.append(k)
            self.dist.append(d)
        self.r21 = rotation_matrix(data["R_right_left"])
        self.t21 = np.asarray(data["t_right_left_m"], dtype=float).reshape(-1)
        if self.t21.size != 3 or not np.isfinite(self.t21).all() or not .005 <= np.linalg.norm(self.t21) <= 2:
            raise ValueError("Invalid metric stereo baseline")
        self.offset = finite(data.get("imu_to_camera_offset_sec", 0.))
        if abs(self.offset) > .2:
            raise ValueError("IMU time offset must be within +/-0.2 seconds")
        self.t_imu_left = None if data.get("T_imu_left") is None else transform(data["T_imu_left"])
        self.accel_matrix = np.asarray(data.get("imu_accel_matrix", np.eye(3)), dtype=float)
        self.accel_bias = np.asarray(data.get("imu_accel_bias_m_s2", [0, 0, 0]), dtype=float)
        self.gyro_bias = np.asarray(data.get("imu_gyro_bias_rad_s", [0, 0, 0]), dtype=float)
        if self.accel_matrix.shape != (3, 3) or self.accel_bias.shape != (3,) or self.gyro_bias.shape != (3,) or not all(np.isfinite(x).all() for x in (self.accel_matrix, self.accel_bias, self.gyro_bias)) or not .1 < np.linalg.det(self.accel_matrix) < 10:
            raise ValueError("Invalid IMU scale/bias calibration")
        self.verified = data.get("verified", {})
        if not isinstance(self.verified, dict) or any(type(v) is not bool for v in self.verified.values()):
            raise ValueError("Calibration verified flags must be booleans")
        self.noise = data.get("imu_noise")
        if self.noise is not None:
            for key in ("gyro", "accel", "gyro_walk", "accel_walk", "frequency_hz"):
                if finite(self.noise[key]) <= 0:
                    raise ValueError("IMU noise parameters must be positive")
        self.maps = None

    @classmethod
    def load(cls, path):
        return cls(strict_json(Path(path).read_bytes()))

    def readiness(self):
        return {"stereo": self.verified.get("stereo", False),
                "imu_extrinsics": self.t_imu_left is not None and self.verified.get("imu_extrinsics", False),
                "timing": self.verified.get("timing", False),
                "imu_noise": self.noise is not None and self.verified.get("imu_noise", False)}

    def rectify_parameters(self):
        import cv2
        r1, r2, p1, p2, q, _, _ = cv2.stereoRectify(self.k[0], self.dist[0], self.k[1], self.dist[1], self.size,
            self.r21, self.t21.reshape(3, 1), flags=cv2.CALIB_ZERO_DISPARITY, alpha=0)
        if p2[0, 3] >= 0 or abs(p2[1, 3]) > 1e-6:
            raise ValueError("Expected horizontal left-to-right rig with positive disparity; check camera order")
        return r1, r2, p1, p2, q

    def rectify(self, left, right):
        import cv2
        if left.shape[:2] != self.size[::-1] or right.shape[:2] != self.size[::-1]:
            raise ValueError("Image resolution differs from stereo calibration")
        if self.maps is None:
            r1, r2, p1, p2, self.q = self.rectify_parameters()
            self.maps = [cv2.initUndistortRectifyMap(k, d, r, p, self.size, cv2.CV_32FC1)
                         for k, d, r, p in zip(self.k, self.dist, (r1, r2), (p1, p2))]
            self.bf = -p2[0, 3]
        return tuple(cv2.remap(image, *mapping, cv2.INTER_LINEAR) for image, mapping in zip((left, right), self.maps))

    def correct_imu(self, samples):
        from .model import IMUSample
        return [IMUSample(s.t, tuple(self.accel_matrix @ (np.array(s.accel)-self.accel_bias)),
                          tuple(np.array(s.gyro)-self.gyro_bias)) for s in samples]

    def orb_settings(self, fps):
        if not all(self.readiness().values()):
            raise ValueError("Complete stereo, IMU extrinsics, timing and noise verification before SLAM")
        r1, _, p1, p2, _ = self.rectify_parameters()
        raw_from_rectified = np.eye(4)
        raw_from_rectified[:3, :3] = r1.T
        t_imu_rectified = self.t_imu_left @ raw_from_rectified
        values = {"Camera1.fx": p1[0, 0], "Camera1.fy": p1[1, 1], "Camera1.cx": p1[0, 2], "Camera1.cy": p1[1, 2],
                  "Stereo.b": -p2[0, 3]/p2[0, 0], "Stereo.ThDepth": 40.,
                  "IMU.NoiseGyro": self.noise["gyro"], "IMU.NoiseAcc": self.noise["accel"],
                  "IMU.GyroWalk": self.noise["gyro_walk"], "IMU.AccWalk": self.noise["accel_walk"],
                  "IMU.Frequency": self.noise["frequency_hz"]}
        lines = ['%YAML:1.0', 'File.version: "1.0"', 'Camera.type: "Rectified"',
                 f'Camera.width: {self.size[0]}', f'Camera.height: {self.size[1]}', f'Camera.fps: {int(fps)}', 'Camera.RGB: 0']
        lines += [f"{key}: {float(value)!r}" for key, value in values.items()]
        lines += ['IMU.T_b_c1: !!opencv-matrix', '   rows: 4', '   cols: 4', '   dt: f',
                  '   data: [' + ', '.join(repr(float(v)) for v in t_imu_rectified.flat) + ']']
        lines += ['ORBextractor.nFeatures: 1200', 'ORBextractor.scaleFactor: 1.2', 'ORBextractor.nLevels: 8',
                  'ORBextractor.iniThFAST: 20', 'ORBextractor.minThFAST: 7', 'Viewer.KeyFrameSize: 0.05',
                  'Viewer.KeyFrameLineWidth: 1.0', 'Viewer.GraphLineWidth: 0.9', 'Viewer.PointSize: 2.0',
                  'Viewer.CameraSize: 0.08', 'Viewer.CameraLineWidth: 3.0', 'Viewer.ViewpointX: 0.0',
                  'Viewer.ViewpointY: -0.7', 'Viewer.ViewpointZ: -1.8', 'Viewer.ViewpointF: 500.0', 'Viewer.imageViewScale: 1.0']
        return '\n'.join(lines)+'\n'


def calibrate_stereo(dataset, output, columns, board_rows, square_m, max_pairs=100):
    import cv2
    if not 3 <= columns <= 30 or not 3 <= board_rows <= 30 or not .001 <= square_m <= .2:
        raise ValueError("Invalid chessboard inner-corner dimensions or square size")
    object_grid = np.zeros((columns*board_rows, 3), np.float32)
    object_grid[:, :2] = np.mgrid[0:columns, 0:board_rows].T.reshape(-1, 2)*square_m
    objects, corners_left, corners_right = [], [], []
    size = None
    for _, _, lp, rp in stereo_pairs(dataset):
        left, right = cv2.imread(str(lp), 0), cv2.imread(str(rp), 0)
        if left is None or right is None or left.shape != right.shape:
            raise ValueError("Chessboard images missing or resolution mismatch")
        current = left.shape[::-1]
        if size is not None and current != size:
            raise ValueError("Mixed calibration resolutions")
        size = current
        found_l, cl = cv2.findChessboardCornersSB(left, (columns, board_rows))
        found_r, cr = cv2.findChessboardCornersSB(right, (columns, board_rows))
        if found_l and found_r:
            objects.append(object_grid.copy())
            corners_left.append(cl)
            corners_right.append(cr)
        if len(objects) >= max_pairs:
            break
    if len(objects) < 20:
        raise ValueError(f"Only {len(objects)} usable pairs; collect >=20 varied board views")
    rms_l, kl, dl, _, _ = cv2.calibrateCamera(objects, corners_left, size, None, None)
    rms_r, kr, dr, _, _ = cv2.calibrateCamera(objects, corners_right, size, None, None)
    rms, kl, dl, kr, dr, r21, t21, _, _ = cv2.stereoCalibrate(objects, corners_left, corners_right,
        kl, dl, kr, dr, size, flags=cv2.CALIB_FIX_INTRINSIC)
    bundle = dict(version=1, image_size=list(size), K_left=kl.tolist(), D_left=dl.reshape(-1).tolist(),
        K_right=kr.tolist(), D_right=dr.reshape(-1).tolist(), R_right_left=r21.tolist(), t_right_left_m=t21.reshape(-1).tolist(),
        stereo_rms_px=float(rms), mono_rms_px=[float(rms_l), float(rms_r)], views=len(objects),
        T_imu_left=None, imu_to_camera_offset_sec=0., imu_noise=None,
        imu_gyro_bias_rad_s=[0., 0., 0.], imu_accel_bias_m_s2=[0., 0., 0.], imu_accel_matrix=np.eye(3).tolist(),
        verified=dict(stereo=False, imu_extrinsics=False, timing=False, imu_noise=False))
    Calibration(bundle).rectify_parameters()
    with Path(output).open("x", encoding="utf-8") as stream:
        json.dump(bundle, stream, indent=2, allow_nan=False)
    return bundle


def imu_static(dataset, output):
    samples = list(rows(Path(dataset)/"mav0"/"imu0"/"data.csv"))
    if len(samples) < 200:
        raise ValueError("Need >=200 stationary IMU samples")
    values = np.asarray([[int(r[0])/1e9, *map(float, r[1:])] for r in samples])
    if not np.isfinite(values).all() or np.any(np.diff(values[:, 0]) <= 0):
        raise ValueError("Invalid IMU timestamps/values")
    gyro, accel = values[:, 1:4], values[:, 4:7]
    if values[-1, 0]-values[0, 0] < 5 or np.max(gyro.std(axis=0)) > .02 or np.max(accel.std(axis=0)) > .2 or not 9.3 < np.linalg.norm(accel.mean(axis=0)) < 10.3:
        raise ValueError("Keep IMU stationary >=5 seconds with gravity magnitude near 9.81 m/s짼")
    report = dict(gyro_bias_rad_s=gyro.mean(axis=0).tolist(), mean_accel_including_gravity_m_s2=accel.mean(axis=0).tolist(),
        gyro_std_rad_s=gyro.std(axis=0).tolist(), accel_std_m_s2=accel.std(axis=0).tolist(),
        median_rate_hz=float(1/np.median(np.diff(values[:, 0]))), samples=len(samples),
        note="Use gyro bias after checking stationary capture. Accel mean contains gravity. Determine noise densities with Allan analysis.")
    with Path(output).open("x", encoding="utf-8") as stream:
        json.dump(report, stream, indent=2)
    return report
