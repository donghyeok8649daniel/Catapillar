"""Import the documented Kalibr spatial and temporal conventions explicitly."""
import hashlib
import json
from pathlib import Path

import numpy as np

from .calibration import Calibration, transform
from .model import finite


def import_kalibr(camchain, imu_config, output):
    import yaml
    chain = yaml.safe_load(Path(camchain).read_text(encoding="utf-8"))
    noise = yaml.safe_load(Path(imu_config).read_text(encoding="utf-8"))
    cameras = [chain["cam0"], chain["cam1"]]
    bundle = dict(version=1, image_size=cameras[0]["resolution"],
                  imu_accel_matrix=np.eye(3).tolist(), imu_accel_bias_m_s2=[0., 0., 0.], imu_gyro_bias_rad_s=[0., 0., 0.],
                  verified=dict(stereo=False, imu_extrinsics=False, timing=False, imu_noise=False))
    for role, camera in zip(("left", "right"), cameras):
        if camera["camera_model"] != "pinhole" or camera["distortion_model"] != "radtan" or camera["resolution"] != bundle["image_size"]:
            raise ValueError("Expected equal-resolution pinhole/radtan stereo cameras")
        fx, fy, cx, cy = map(finite, camera["intrinsics"])
        bundle["K_"+role] = [[fx, 0., cx], [0., fy, cy], [0., 0., 1.]]
        distortion = [finite(v) for v in camera["distortion_coeffs"]]
        if len(distortion) == 4:
            distortion.append(0.)
        bundle["D_"+role] = distortion
    t_cam_imu = transform(cameras[0]["T_cam_imu"])
    t_right_left = transform(cameras[1]["T_cn_cnm1"])
    if "T_cam_imu" in cameras[1] and not np.allclose(transform(cameras[1]["T_cam_imu"]), t_right_left@t_cam_imu, atol=.003):
        raise ValueError("Kalibr camera/IMU transforms are inconsistent")
    bundle["R_right_left"] = t_right_left[:3, :3].tolist()
    bundle["t_right_left_m"] = t_right_left[:3, 3].tolist()
    bundle["T_imu_left"] = np.linalg.inv(t_cam_imu).tolist()
    # Kalibr defines t_imu = t_camera + timeshift_cam_imu.
    # This app uses t_camera = t_imu + imu_to_camera_offset_sec.
    bundle["imu_to_camera_offset_sec"] = -finite(cameras[0]["timeshift_cam_imu"])
    if abs(finite(cameras[1].get("timeshift_cam_imu", cameras[0]["timeshift_cam_imu"])) - finite(cameras[0]["timeshift_cam_imu"])) > .01:
        raise ValueError("Camera time offsets differ by >10 ms; inspect stereo synchronization")
    bundle["imu_noise"] = dict(gyro=finite(noise["gyroscope_noise_density"]),
        accel=finite(noise["accelerometer_noise_density"]), gyro_walk=finite(noise["gyroscope_random_walk"]),
        accel_walk=finite(noise["accelerometer_random_walk"]), frequency_hz=finite(noise["update_rate"]))
    bundle["kalibr_camchain_sha256"] = hashlib.sha256(Path(camchain).read_bytes()).hexdigest()
    Calibration(bundle).rectify_parameters()
    with Path(output).open("x", encoding="utf-8") as stream:
        json.dump(bundle, stream, indent=2, allow_nan=False)
    return bundle
