"""Deterministic synthetic stereo rig for UI verification, labelled in pixels."""
import io
import math
import time
import uuid

import numpy as np
from PIL import Image, ImageDraw

from .model import IMUSample, StereoPacket


class Demo:
    def __init__(self):
        self.session = uuid.uuid4().hex
        self.start = time.perf_counter()
        self.seq = 0
        rng = np.random.default_rng(431)
        self.points = np.column_stack((rng.uniform(-3, 3, 600), rng.uniform(2, 9, 600), rng.uniform(-.5, 2.5, 600)))
        self.reset_map()

    def reset_map(self):
        self.origin_seq = self.seq
        self.keyframes = []
        self.map_id = getattr(self, "map_id", -1)+1

    def next(self):
        self.seq += 1
        seconds = (self.seq-self.origin_seq)*.1
        timestamp = self.start+self.seq*.1
        p = np.array([.5*math.sin(seconds*.25), .3*math.sin(seconds*.12), .4+.03*math.sin(seconds)])
        yaw = .12*math.sin(seconds*.2)
        rz = np.array([[math.cos(yaw), -math.sin(yaw), 0], [math.sin(yaw), math.cos(yaw), 0], [0, 0, 1]])
        rwc = rz @ np.array([[1, 0, 0], [0, 0, 1], [0, -1, 0]])
        images = []
        depth = Image.new("RGB", (640, 480), "#071420")
        dd = ImageDraw.Draw(depth)
        for role, baseline in (("LEFT", 0.), ("RIGHT", .12)):
            camera_p = p+rwc@np.array([baseline, 0, 0])
            camera_points = (rwc.T@(self.points-camera_p).T).T
            image = Image.new("RGB", (640, 480), "#101f2c")
            draw = ImageDraw.Draw(image)
            for x, y, z in camera_points:
                if z < .2:
                    continue
                u, v = 320+420*x/z, 240+420*y/z
                if 0 <= u < 640 and 0 <= v < 480:
                    radius = max(1, min(6, 7/z))
                    draw.rectangle((u-radius, v-radius, u+radius, v+radius), fill="#a3e5d7")
                    if role == "LEFT":
                        dd.ellipse((u-3, v-3, u+3, v+3), fill=(int(max(20, 255-z*22)), 170, int(min(255, z*25))))
            draw.rectangle((0, 0, 640, 38), fill="#1c3b4d")
            draw.text((12, 12), f"SIMULATION / {role} / FRAME {self.seq}", fill="#5ef5d2")
            encoded = io.BytesIO()
            image.save(encoded, "JPEG", quality=78)
            images.append(encoded.getvalue())
        dd.text((12, 12), "SIMULATED DEPTH / 0.12m BASELINE", fill="white")
        encoded = io.BytesIO()
        depth.save(encoded, "JPEG", quality=75)
        imu = tuple(IMUSample(self.start+i*.01, (0., 0., 9.80665), (0., 0., .024*math.cos(i*.002)))
                    for i in range(max(0, (self.seq-1)*10), self.seq*10+6))
        packet = StereoPacket(self.session, self.seq, timestamp, timestamp, "demo", imu, *images)
        if self.seq % 3 == 0:
            self.keyframes.append(dict(id=self.seq, t=timestamp, p=p.tolist()))
            self.keyframes = self.keyframes[-500:]
        q = [-math.sqrt(.5)*math.cos(yaw/2), -math.sqrt(.5)*math.sin(yaw/2),
             math.sqrt(.5)*math.sin(yaw/2), math.sqrt(.5)*math.cos(yaw/2)]
        result = dict(event="frame", seq=self.seq, timestamp=timestamp, tracking_state=2,
            pose_valid=True, imu_initialized=True, map_changed=False, map_id=self.map_id,
            position=p.tolist(), quaternion_xyzw=q, keyframes=self.keyframes.copy(), points=self.points.tolist(),
            processing_ms=0., median_depth_m=5.5, synthetic=True)
        return packet, result, encoded.getvalue()
