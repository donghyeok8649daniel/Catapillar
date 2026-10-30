"""Strict, credential-free configuration. Hardware calibration has no guessed defaults."""
from __future__ import annotations

from copy import deepcopy
import json
import math
from pathlib import Path

import numpy as np

DEFAULTS = {
    "imu": {"bus": 3, "address": None, "mount": [[1, 0, 0], [0, 1, 0], [0, 0, 1]],
            "gyro_bias_dps": [0, 0, 0], "accel_lpf_hz": 5.0, "gyro_lpf_hz": 10.0,
            "estimator": "auto", "budget_ms": 4.0},
    "cameras": {"front": {"kind": "opencv", "source": 0, "rotation_deg": 0},
                "rear": {"kind": "opencv", "source": 1, "rotation_deg": 0}},
    "vision": {"width": 640, "height": 360, "fps": 10, "yolo": False,
               "model_path": None, "inference_hz": 2.0, "imgsz": 320, "confidence": 0.45,
               "stop_classes": ["person", "car", "truck", "bus", "bicycle", "motorcycle", "dog", "cat"]},
    "motors": {"protocol": "legacy_feed_ctrl", "drive_port": None, "steering_port": None,
               "rpm_limit": 300.0, "kinematics": None},
    "control": {"max_speed_m_s": 0.25, "max_yaw_rad_s": 0.6, "max_accel_m_s2": 0.25,
                "max_pitch_deg": 25.0, "max_roll_deg": 20.0, "speed_kp": 0.3,
                "speed_ki": 0.1, "yaw_kp": 0.2, "grade_feedforward_m_s": 0.0,
                "allow_inverted_drive": False, "geofence_m": 3.0},
    "commissioning": {"firmware_verified": False, "encoders_verified": False, "imu_calibration_verified": False,
                      "imu_mount_verified": False, "mapping_verified": False,
                      "braking_verified": False, "reverse_verified": False,
                      "independent_stop_verified": False, "camera_latency_verified": False,
                      "range_sensor_verified": False, "drive_board_id": None, "steering_board_id": None},
}


def number(value, name, low, high):
    if type(value) not in (int, float) or not math.isfinite(value) or not low <= value <= high:
        raise ValueError(f"{name}: finite number in [{low}, {high}] required")
    return float(value)


def load_config(path=None):
    def pairs(items):
        result = {}
        for k, v in items:
            if k in result:
                raise ValueError(f"Duplicate JSON key: {k}")
            result[k] = v
        return result
    supplied = {} if path is None else json.loads(Path(path).read_text(encoding="utf-8"), object_pairs_hook=pairs)
    if type(supplied) is not dict or set(supplied) - set(DEFAULTS):
        raise ValueError("Unknown config section")
    c = deepcopy(DEFAULTS)
    for section, values in supplied.items():
        if type(values) is not dict or set(values) - set(c[section]):
            raise ValueError(f"Unknown {section} setting")
        if section == "cameras":
            for role, camera in values.items():
                if type(camera) is not dict or set(camera) - set(c[section][role]):
                    raise ValueError("Unknown camera setting")
                c[section][role].update(camera)
        else:
            c[section].update(values)
    validate(c)
    return c


def validate(c):
    imu, v, m, control, commissioning = (c[k] for k in ("imu", "vision", "motors", "control", "commissioning"))
    if type(imu["bus"]) is not int or not 0 <= imu["bus"] <= 255 or imu["address"] not in (None, 0x68, 0x69):
        raise ValueError("Invalid MPU6050 bus/address")
    def numeric_matrix(values, rows, columns, bound):
        if type(values) is not list or len(values) != rows or any(type(row) is not list or len(row) != columns for row in values):
            raise ValueError("Matrix dimensions must be explicit")
        for row in values:
            for cell in row:
                number(cell, "matrix element", -bound, bound)
        return np.asarray(values, dtype=float)
    mount = numeric_matrix(imu["mount"], 3, 3, 1.000001)
    if (mount.shape != (3, 3) or not np.isfinite(mount).all()
            or not np.allclose(mount.T @ mount, np.eye(3), atol=1e-6)
            or not math.isclose(float(np.linalg.det(mount)), 1.0, abs_tol=1e-6)):
        raise ValueError("IMU mount must be a proper rotation (determinant +1)")
    bias = imu["gyro_bias_dps"]
    if type(bias) is not list or len(bias) != 3:
        raise ValueError("gyro_bias_dps requires three values")
    for x in bias:
        number(x, "gyro bias", -100, 100)
    for name in ("accel_lpf_hz", "gyro_lpf_hz"):
        number(imu[name], name, 0.1, 20)
    number(imu["budget_ms"], "budget_ms", 0.1, 20)
    if imu["estimator"] not in ("auto", "ukf", "ekf"):
        raise ValueError("estimator must be auto, ukf or ekf")
    for cam in c["cameras"].values():
        if cam["kind"] not in ("opencv", "picamera2") or type(cam["rotation_deg"]) is not int or cam["rotation_deg"] not in (0, 90, 180, 270):
            raise ValueError("Invalid camera kind/rotation")
        source = cam["source"]
        if type(source) not in (int, str) or (type(source) is str and not source.strip()) or (type(source) is int and source < 0):
            raise ValueError("Camera source needs an index or explicit path/URL")
        if cam["kind"] == "picamera2" and type(source) is not int:
            raise ValueError("Picamera2 source must be an integer")
    for k, lo, hi in [("width", 160, 1280), ("height", 120, 720), ("fps", 1, 30), ("imgsz", 160, 640)]:
        if type(v[k]) is not int:
            raise ValueError(f"{k} must be an integer")
        number(v[k], k, lo, hi)
    number(v["inference_hz"], "inference_hz", 0.2, 10)
    number(v["confidence"], "confidence", 0.1, 0.95)
    if type(v["yolo"]) is not bool or (v["model_path"] is not None and type(v["model_path"]) is not str):
        raise ValueError("Invalid YOLO configuration")
    if type(v["stop_classes"]) is not list or not v["stop_classes"] or any(type(x) is not str or not x for x in v["stop_classes"]):
        raise ValueError("stop_classes requires class names")
    if m["protocol"] != "legacy_feed_ctrl":
        raise ValueError("Only explicitly commissioned legacy FEED/CTRL protocol is supported; BENCH/PROTO4 are not interchangeable")
    number(m["rpm_limit"], "rpm_limit", 1, 600)
    for role in ("drive", "steering"):
        port = m[role + "_port"]
        if port is not None and (type(port) is not str or not port.strip()):
            raise ValueError("Explicit motor port paths required")
    if m["kinematics"] is not None:
        a = numeric_matrix(m["kinematics"], 2, 2, 100)
        if (a.shape != (2, 2) or not np.isfinite(a).all() or np.linalg.cond(a) > 1000
                or np.linalg.svd(a, compute_uv=False)[-1] < 1e-7):
            raise ValueError("Calibrated nonsingular 2x2 DDS mapping required")
    for k, lo, hi in [("max_speed_m_s", .01, .5), ("max_yaw_rad_s", .05, 1),
                      ("max_accel_m_s2", .01, .5), ("max_pitch_deg", 1, 40),
                      ("max_roll_deg", 1, 35), ("speed_kp", 0, 2), ("speed_ki", 0, 1),
                      ("yaw_kp", 0, 2), ("grade_feedforward_m_s", 0, .15), ("geofence_m", .5, 20)]:
        number(control[k], k, lo, hi)
    if type(control["allow_inverted_drive"]) is not bool:
        raise ValueError("allow_inverted_drive must be boolean")
    for k, x in commissioning.items():
        if k.endswith("_verified") and type(x) is not bool:
            raise ValueError("Commissioning flags must be booleans")
        if k.endswith("_board_id") and x is not None and (type(x) is not str or not x.strip()):
            raise ValueError("Board IDs must be explicit strings")


def hardware_problem(c, *, autonomous=False):
    required = [k for k in c["commissioning"] if k.endswith("_verified") and (autonomous or k != "range_sensor_verified")]
    missing = [k for k in required if not c["commissioning"][k]]
    for role in ("drive", "steering"):
        if not c["commissioning"][role + "_board_id"] or not c["motors"][role + "_port"]:
            missing.append(role + "_binding")
    if c["commissioning"]["drive_board_id"] == c["commissioning"]["steering_board_id"]:
        missing.append("distinct_board_ids")
    if c["motors"]["kinematics"] is None:
        missing.append("measured_dds_mapping")
    if autonomous and not c["vision"]["yolo"]:
        missing.append("yolo_enabled")
    return ", ".join(missing) if missing else None
