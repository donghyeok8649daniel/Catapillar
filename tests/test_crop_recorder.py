import json,tempfile,time,unittest
from pathlib import Path

import cv2
import numpy as np

from laptop.crop_recorder import CropRecorder


class CropRecorderTests(unittest.TestCase):
    def test_metric_plane_and_monocular_sighting(self):
        with tempfile.TemporaryDirectory() as directory:
            folder = Path(directory)
            k = [[400,0,320],[0,400,180],[0,0,1]]
            calibration = folder / "rig.json"
            calibration.write_text(json.dumps(dict(version=1,image_size=[640,360],K_left=k,K_right=k,
                D_left=[0]*5,D_right=[0]*5,R_right_left=np.eye(3).tolist(),t_right_left_m=[-.2,0,0])))
            log = folder / "tiles.jsonl"
            recorder = CropRecorder(calibration, log, "B")
            try:
                left = np.random.default_rng(4).integers(0,256,(360,640),dtype=np.uint8)
                right = np.zeros_like(left)
                right[:,:-20] = left[:,20:]
                samples=[t["polar"] for t in recorder.measure(left,right) if t["polar"]]
                self.assertGreater(len(samples),12)
                depth=[s["range_m"]*np.cos(np.deg2rad(s["azimuth_deg"]))*np.cos(np.deg2rad(s["elevation_deg"])) for s in samples]
                self.assertAlmostEqual(np.median(depth),4,places=2)
                ok,jpeg=cv2.imencode(".jpg",left)
                self.assertTrue(ok)
                recorder.submit(123, [jpeg.tobytes(),b""], 1.0, "test")
                deadline=time.monotonic()+3
                while len(log.read_text().splitlines())<2 and time.monotonic()<deadline:
                    time.sleep(.02)
                row=json.loads(log.read_text().splitlines()[1])
                self.assertEqual(set(row["raw_tile_features"]),{"A"})
                self.assertEqual(row["stereo_tiles"],[])
            finally:
                recorder.file.close()
