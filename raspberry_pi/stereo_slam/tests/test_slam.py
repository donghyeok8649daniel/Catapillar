from dataclasses import replace
import json
from pathlib import Path
import tempfile
import threading
import time
import unittest
from unittest.mock import patch

import numpy as np

from raspberry_pi.stereo_slam.backend import ORBBackend
from raspberry_pi.stereo_slam.calibration import Calibration, rotation_matrix
from raspberry_pi.stereo_slam.config import load_config
from raspberry_pi.stereo_slam.dataset import DatasetWriter, camera_index, replay_packets
from raspberry_pi.stereo_slam.demo import Demo
from raspberry_pi.stereo_slam.kalibr import import_kalibr
from raspberry_pi.stereo_slam.model import HEADER, IMUSample, decode_packet
from raspberry_pi.stereo_slam.runtime import Runtime
from raspberry_pi.stereo_slam.sync import IMUBuffer


def calibration_data():
    return dict(version=1, image_size=[320, 240], K_left=[[160., 0, 160], [0, 160, 120], [0, 0, 1]],
        K_right=[[160., 0, 160], [0, 160, 120], [0, 0, 1]], D_left=[0]*5, D_right=[0]*5,
        R_right_left=np.eye(3).tolist(), t_right_left_m=[-.12, 0, 0], T_imu_left=np.eye(4).tolist(),
        imu_to_camera_offset_sec=0., imu_noise=dict(gyro=.001, accel=.01, gyro_walk=.0001, accel_walk=.001, frequency_hz=100),
        verified=dict(stereo=True, imu_extrinsics=True, timing=True, imu_noise=True))


class PacketTests(unittest.TestCase):
    def setUp(self):
        self.packet = Demo().next()[0]

    def test_roundtrip_preserves_clock_units_and_pixels(self):
        self.assertEqual(decode_packet(self.packet.encode()), self.packet)

    def test_nonfinite_and_boolean_sequence_rejected(self):
        for packet in (replace(self.packet, seq=True), replace(self.packet, left_t=float("nan"))):
            with self.assertRaises(ValueError):
                packet.encode()

    def test_extra_bytes_and_truncated_jpeg_rejected(self):
        body = self.packet.encode()
        for damaged in (body+b"x", body[:-1], b"BAD1"+body[4:]):
            with self.assertRaises(ValueError):
                decode_packet(damaged)

    def test_reversed_imu_rejected(self):
        with self.assertRaises(ValueError):
            replace(self.packet, imu=tuple(reversed(self.packet.imu))).encode()

    def test_source_identifier_can_be_used_in_http_headers(self):
        with self.assertRaises(ValueError):
            replace(self.packet, session="카메라").encode()

    def test_duplicate_json_keys_rejected(self):
        meta = b'{"version":1,"version":1}'
        body = HEADER.pack(b"CSV1", len(meta), 4, 4)+meta+b"\xff\xd8\xff\xd9"*2
        with self.assertRaises(ValueError):
            decode_packet(body)


class SynchronizationTests(unittest.TestCase):
    def test_nominal_20hz_float_roundoff_is_accepted(self):
        buffer = IMUBuffer(.05)
        buffer.append([IMUSample(1000+i*.05, (0, 0, 9.8), (0, 0, 0)) for i in range(10)])
        self.assertEqual(len(buffer.interval(1000, 1000.45)), 10)

    def test_boundary_interpolation_and_retention(self):
        buffer = IMUBuffer(.2)
        buffer.append([IMUSample(t, (t, 0, 9.8), (0, 0, t)) for t in (0., .1, .2, .3)])
        window = buffer.interval(.05, .25)
        self.assertEqual([s.t for s in window], [.05, .1, .2, .25])
        self.assertAlmostEqual(window[-1].accel[0], .25)
        buffer.discard_before(.25)
        self.assertEqual(buffer.samples[0].t, .2)
        self.assertEqual(buffer.interval(.25, .3)[0].t, .25)

    def test_gap_and_overflow_are_transactional(self):
        buffer = IMUBuffer(.02, capacity=2)
        sample = IMUSample(0, (0, 0, 9.8), (0, 0, 0))
        buffer.append([sample])
        for incoming in ([replace(sample, t=.1)], [replace(sample, t=.01), replace(sample, t=.02)]):
            with self.assertRaises(ValueError):
                buffer.append(incoming)
            self.assertEqual(list(buffer.samples), [sample])

    def test_missing_future_sample_rejected(self):
        buffer = IMUBuffer(.2)
        buffer.append([IMUSample(0, (0, 0, 9.8), (0, 0, 0)), IMUSample(.1, (0, 0, 9.8), (0, 0, 0))])
        with self.assertRaises(ValueError):
            buffer.interval(0, .2)

    def test_offset_is_applied_once(self):
        buffer = IMUBuffer(.2, offset=-.01)
        samples = [IMUSample(t, (0, 0, 9.8), (0, 0, 0)) for t in (.1, .2)]
        buffer.append(samples)
        buffer.append(samples)
        self.assertEqual(len(buffer.samples), 2)
        self.assertAlmostEqual(buffer.samples[0].t, .09)

    def test_skipping_camera_frames_preserves_all_imu(self):
        runtime = Runtime(load_config())
        runtime.tracking_requested = True
        demo = Demo()
        packets = [demo.next()[0] for _ in range(6)]
        for packet in packets:
            runtime.ingest(packet)
        window = runtime.buffer.interval(packets[0].left_t, packets[-1].left_t)
        self.assertEqual(len(window), 51)
        self.assertEqual(runtime.pending[0].seq, 6)
        self.assertEqual(runtime.stats["skipped"], 5)


class CalibrationTests(unittest.TestCase):
    def test_swapped_cameras_rejected(self):
        data = calibration_data()
        data["t_right_left_m"][0] *= -1
        with self.assertRaises(ValueError):
            Calibration(data).rectify_parameters()

    def test_reflection_is_not_rotation(self):
        with self.assertRaises(ValueError):
            rotation_matrix(np.diag([1, 1, -1]))

    def test_rectification_updates_camera_to_imu_rotation(self):
        import cv2
        data = calibration_data()
        data["R_right_left"] = cv2.Rodrigues(np.array([.01, -.02, .005]))[0].tolist()
        data["T_imu_left"] = [[0, -1, 0, .03], [1, 0, 0, .02], [0, 0, 1, -.01], [0, 0, 0, 1]]
        calibration = Calibration(data)
        r1 = calibration.rectify_parameters()[0]
        fs = cv2.FileStorage(calibration.orb_settings(15), cv2.FILE_STORAGE_READ | cv2.FILE_STORAGE_MEMORY)
        output = fs.getNode("IMU.T_b_c1").mat()
        expected = np.eye(4)
        expected[:3, :3] = r1.T
        np.testing.assert_allclose(output, np.asarray(data["T_imu_left"])@expected, atol=1e-6)
        self.assertEqual(fs.getNode("Camera.type").string(), "Rectified")
        fs.release()

    def test_unverified_calibration_blocks_backend_settings(self):
        data = calibration_data()
        data["verified"]["timing"] = False
        with self.assertRaises(ValueError):
            Calibration(data).orb_settings(15)

    def test_stereo_depth_has_metric_scale(self):
        calibration = Calibration(calibration_data())
        left = np.random.default_rng(4).integers(0, 256, (240, 320), np.uint8)
        right = np.zeros_like(left)
        right[:, :-8] = left[:, 8:]
        left, right = calibration.rectify(left, right)
        backend = ORBBackend.__new__(ORBBackend)
        backend.calibration, backend.matcher = calibration, None
        jpeg, depth = backend.depth(left, right)
        self.assertTrue(jpeg.startswith(b"\xff\xd8"))
        self.assertAlmostEqual(depth, 160*.12/8, delta=.1)

    def test_kalibr_transform_direction_and_timeshift(self):
        import yaml
        k = dict(camera_model="pinhole", distortion_model="radtan", intrinsics=[160., 160., 160., 120.],
                 distortion_coeffs=[0., 0., 0., 0.], resolution=[320, 240], timeshift_cam_imu=.012)
        tci = np.eye(4)
        tci[0, 3] = .03
        trl = np.eye(4)
        trl[0, 3] = -.12
        chain = dict(cam0={**k, "T_cam_imu": tci.tolist()}, cam1={**k, "T_cam_imu": (trl@tci).tolist(), "T_cn_cnm1": trl.tolist()})
        noise = dict(gyroscope_noise_density=.001, accelerometer_noise_density=.01,
            gyroscope_random_walk=.0001, accelerometer_random_walk=.001, update_rate=100.)
        with tempfile.TemporaryDirectory() as tmp:
            tmp = Path(tmp)
            (tmp/"chain.yaml").write_text(yaml.safe_dump(chain))
            (tmp/"imu.yaml").write_text(yaml.safe_dump(noise))
            result = import_kalibr(tmp/"chain.yaml", tmp/"imu.yaml", tmp/"rig.json")
            self.assertAlmostEqual(result["imu_to_camera_offset_sec"], -.012)
            self.assertAlmostEqual(result["T_imu_left"][0][3], -.03)
            self.assertFalse(any(result["verified"].values()))


class DatasetAndRuntimeTests(unittest.TestCase):
    def test_worker_backpressure_keeps_contiguous_imu_between_processed_pairs(self):
        entered, release = threading.Event(), threading.Event()
        windows = []

        class SlowBackend:
            def __init__(self, config, calibration, directory, stop_event=None):
                pass

            def process_frame(self, packet, imu, preview):
                windows.append((packet.seq, imu))
                if len(windows) == 1:
                    entered.set()
                    release.wait(2)
                return dict(seq=packet.seq, pose_valid=True, imu_initialized=True, tracking_state=2,
                            map_changed=False, points=[], keyframes=[]), None

            def close(self):
                pass

        with tempfile.TemporaryDirectory() as tmp, patch("raspberry_pi.stereo_slam.backend.ORBBackend", SlowBackend):
            config = load_config()
            config["runs_directory"] = tmp
            runtime = Runtime(config)
            runtime.readiness = lambda: {"test": True}
            demo = Demo()
            packets = [demo.next()[0] for _ in range(6)]
            runtime.ingest(packets[0])
            runtime.action("start")
            runtime.ingest(packets[1])
            runtime.start()
            try:
                self.assertTrue(entered.wait(2))
                for packet in packets[2:]:
                    runtime.ingest(packet)
                release.set()
                deadline = time.monotonic()+2
                while len(windows) < 2 and time.monotonic() < deadline:
                    time.sleep(.01)
                self.assertEqual([seq for seq, _ in windows[:2]], [2, 6])
                self.assertAlmostEqual(windows[1][1][0].t, packets[1].left_t)
                self.assertAlmostEqual(windows[1][1][-1].t, packets[5].left_t)
                self.assertEqual(len(windows[1][1]), 41)
            finally:
                release.set()
                runtime.close()

    def test_record_replay_preserves_camera_and_imu_units(self):
        demo = Demo()
        packets = [demo.next()[0] for _ in range(3)]
        with tempfile.TemporaryDirectory() as tmp:
            writer = DatasetWriter(tmp)
            for packet in packets:
                writer.write(packet)
            writer.close()
            replay = list(replay_packets(writer.path))
            self.assertEqual(len(replay), 3)
            self.assertEqual(replay[0].left, packets[0].left)
            self.assertEqual(replay[0].timestamp_kind, "demo")
            self.assertAlmostEqual(replay[0].imu[0].accel[2], 9.80665)
            self.assertAlmostEqual(replay[0].imu[0].gyro[2], packets[0].imu[0].gyro[2])

    def test_dataset_path_traversal_rejected(self):
        with tempfile.TemporaryDirectory() as tmp:
            folder = Path(tmp)/"mav0"/"cam0"
            (folder/"data").mkdir(parents=True)
            (folder/"data.csv").write_text("1,../../../../outside.jpg\n")
            with self.assertRaises(ValueError):
                camera_index(tmp, "cam0")

    def test_repeated_source_frame_rejected(self):
        runtime = Runtime(load_config())
        packet = Demo().next()[0]
        runtime.ingest(packet)
        with self.assertRaises(ValueError):
            runtime.ingest(packet)
        self.assertEqual(runtime.stats["received"], 1)

    def test_two_concurrent_producers_rejected(self):
        runtime = Runtime(load_config())
        runtime.ingest(Demo().next()[0])
        with self.assertRaises(ValueError):
            runtime.ingest(Demo().next()[0])

    def test_large_stereo_skew_rejected(self):
        runtime = Runtime(load_config())
        packet = Demo().next()[0]
        with self.assertRaises(ValueError):
            runtime.ingest(replace(packet, right_t=packet.left_t+.2))

    def test_preview_does_not_initialize_tracking(self):
        runtime = Runtime(load_config())
        runtime.ingest(Demo().next()[0])
        self.assertEqual(runtime.snapshot()["state"], "PREVIEW")
        with self.assertRaises(ValueError):
            runtime.action("start")


if __name__ == "__main__":
    unittest.main()
