import json
from pathlib import Path

from .model import finite, strict_json

DEFAULT = Path(__file__).with_name("config.example.json")


def load_config(path=None):
    config = json.loads(DEFAULT.read_text(encoding="utf-8"))
    if path:
        overrides = strict_json(Path(path).read_bytes())
        if set(overrides) - set(config):
            raise ValueError("Unknown configuration keys")
        config.update(overrides)
    for key, low, high in [("max_stereo_skew_ms", .1, 50), ("max_imu_gap_sec", .005, .2),
                           ("max_processing_age_sec", .05, 5), ("fps", 1, 60),
                           ("width", 160, 1920), ("height", 120, 1080), ("imu_rate_hz", 20, 100)]:
        if not low <= finite(config[key]) <= high:
            raise ValueError(f"Invalid {key}")
    for key in ("fps", "width", "height", "imu_bus", "imu_rate_hz"):
        if type(config[key]) is not int or config[key] < 0:
            raise ValueError(f"{key} must be an integer")
    if 1000 % config["imu_rate_hz"]:
        raise ValueError("imu_rate_hz must divide the MPU6050 1000 Hz sample clock")
    for key in ("allow_experimental_host_timestamps", "depth_preview"):
        if type(config[key]) is not bool:
            raise ValueError(f"{key} must be boolean")
    for key in ("calibration", "bridge_executable", "orb_vocabulary"):
        if config[key] is not None and (not isinstance(config[key], str) or not config[key]):
            raise ValueError(f"{key} must be a path or null")
    if not isinstance(config["runs_directory"], str) or not config["runs_directory"]:
        raise ValueError("runs_directory required")
    for key in ("left_camera", "right_camera"):
        if type(config[key]) not in (int, str) or isinstance(config[key], int) and config[key] < 0:
            raise ValueError("Camera must be a device index or local device path")
    if config["left_camera"] == config["right_camera"]:
        raise ValueError("Select two distinct cameras")
    return config
