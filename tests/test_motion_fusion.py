import math
import json
from pathlib import Path
import tempfile
import threading
import time
import unittest

import cv2
import numpy as np

from laptop.motion_fusion import GroundCamera, MotionFusion, VelocityFilter


class MotionTests(unittest.TestCase):
    def test_ack_to_threaded_fusion_by_boot_and_capture_time(self):
        points = [[0,0],[1,0],[1,1],[0,1]]
        cam = dict(ground_uv=points, ground_xy_m=points, center_xyz_m=[0,0,.2])
        motor = dict(neutral=[0,0,0], shaft_rps_per_command=[[1,0,0],[0,1,0]],
                     body_per_output_rev=[[1,0],[0,1]])
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp)/"model.json"
            path.write_text(json.dumps(dict(A=cam,B=cam,motor=motor)))
            fusion = MotionFusion(path)
        worker = threading.Thread(target=fusion.run)
        worker.start()
        try:
            fusion.command(dict(type="node_accepted", sent_ns=1000000000, ack_ns=1010000000,
                                boot_id="current", outputs=[12,15,0]))
            blank = np.zeros((100,100,3), np.uint8)
            for boot, stamp, active in [("old",1.1,False), ("current",1.15,True), ("current",2.,False)]:
                fusion.reset()
                fusion.submit([(0,stamp,blank), (1,stamp+.01,blank)], boot)
                until = time.monotonic()+2
                while not fusion.status() and time.monotonic()<until:
                    time.sleep(.005)
                result = fusion.status()
                self.assertIs(result["motor_used"], active)
                if active:
                    np.testing.assert_allclose(result["velocity"], [1,1])
                else:
                    self.assertIsNone(result["velocity"])
        finally:
            fusion.close()
            worker.join(3)
        self.assertFalse(worker.is_alive())

    def test_disjoint_floor_views_recover_same_forward_speed(self):
        uv = [[.1,.1], [.9,.1], [.9,.9], [.1,.9]]
        rng = np.random.default_rng(52)
        for side in (1, -1):
            xy = [[side*(1+u), side*(v-.5)] for u,v in uv]
            cam = GroundCamera(dict(ground_uv=uv, ground_xy_m=xy, center_xyz_m=[0,0,.3]))
            frame = rng.integers(0, 256, (201,201,3), dtype=np.uint8)
            moved = cv2.warpAffine(frame, np.float32([[1,0,-side*4],[0,1,0]]), (201,201))
            self.assertIsNone(cam.observe(1., frame))
            result = cam.observe(1.1, moved)
            self.assertIsNotNone(result)
            np.testing.assert_allclose(result[2], [.2,0], atol=.01)
            self.assertIsNone(cam.observe(3., moved))

    def test_gain_and_expired_measurements(self):
        results = []
        for variance in (.001, 1.):
            k = VelocityFilter()
            k.step(0., np.array([1.,0]), None)
            gain = k.step(.1, np.array([1.,0]), (np.zeros(2), np.full(2,variance)))
            results.append((gain[0], k.x[0]))
            for t in (.2, .4, .6, .8):
                k.step(t, None, None)
            self.assertFalse(k.valid)
        self.assertGreater(results[0][0], results[1][0])
        self.assertLess(results[0][1], results[1][1])

    def test_temporal_range_rejects_rotation_only_and_small_parallax(self):
        cam = GroundCamera(dict(ground_uv=[[0,0],[1,0],[1,1],[0,1]],
                                ground_xy_m=[[0,0],[1,0],[1,1],[0,1]], center_xyz_m=[0,0,1]))
        a = np.array([[.5,.5],[.5,.51],[.51,.5],[.51,.51]], dtype=float)
        b = a - [.1,0]
        obs = (0., .2, None, None, a, b)
        self.assertAlmostEqual(cam.ranges(obs, np.array([.5,0.])), math.sqrt(1+.405**2+.505**2), places=3)
        self.assertIsNone(cam.ranges(obs, np.zeros(2)))
        self.assertIsNone(cam.ranges((0., .2, None, None, a, a), np.array([.5,0.])))
