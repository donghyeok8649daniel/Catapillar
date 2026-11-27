"""Record visible surface samples per rectified image tile, in the reference camera frame."""
import json
import math
from pathlib import Path
import queue
import threading

import cv2
import numpy as np

from raspberry_pi.stereo_slam.calibration import Calibration


class CropRecorder:
    def __init__(self, calibration_path, output, left_channel):
        self.calibration = Calibration.load(calibration_path)
        self.rotation, _, self.projection, right, _ = self.calibration.rectify_parameters()
        self.bf = -right[0, 3]
        self.orb = cv2.ORB_create(nfeatures=2200)
        self.matcher = cv2.BFMatcher(cv2.NORM_HAMMING)
        self.left_channel = left_channel
        # Tile-centre rays for raw-image observations; they carry no range.
        width, height = self.calibration.size
        centres = np.float64([[(x+0.5)*width/8, (y+0.5)*height/4]
                              for y in range(4) for x in range(8)]).reshape(-1, 1, 2)
        self.rays = {}
        for i, role in enumerate((left_channel, "B" if left_channel=="A" else "A")):
            normalized = cv2.undistortPoints(centres, self.calibration.k[i], self.calibration.dist[i])
            self.rays[role] = [dict(tile=n, azimuth_deg=math.degrees(math.atan(x)),
                                    elevation_deg=math.degrees(math.atan2(-y, math.hypot(x, 1))))
                               for n, (x, y) in enumerate(normalized.reshape(-1, 2))]
        self.pending = queue.Queue(maxsize=1)
        self.file = Path(output).open("x", encoding="utf8", buffering=1)
        self.file.write(json.dumps(dict(calibration=self.calibration.data, left_channel=left_channel,
                            coordinates="reference camera, +x right, +y down, +z forward",
                            grid=[8, 4], raw_tile_centres_camera_local=self.rays, sample="median-range matched point"))+"\n")
        self.next_time = 0
        threading.Thread(target=self.run, name="stereo-crop-recorder", daemon=True).start()

    def submit(self, key, images, now, session):
        if not any(images) or now < self.next_time or self.pending.full():
            return
        self.pending.put_nowait((key, images, session, now))
        self.next_time = now + 0.5

    def measure(self, left, right):
        left, right = self.calibration.rectify(left, right)
        a, da = self.orb.detectAndCompute(left, None)
        b, db = self.orb.detectAndCompute(right, None)
        cells = [[] for _ in range(32)]
        if da is not None and db is not None and min(len(da), len(db)) >= 2:
            reverse = {m[0].queryIdx:m[0].trainIdx for m in self.matcher.knnMatch(db, da, k=2)
                       if len(m)==2 and m[0].distance < 0.75*m[1].distance}
            for matches in self.matcher.knnMatch(da, db, k=2):
                if len(matches)!=2:
                    continue
                m,n = matches
                if m.distance >= 0.75*n.distance or reverse.get(m.trainIdx)!=m.queryIdx:
                    continue
                x,y = a[m.queryIdx].pt
                u,v = b[m.trainIdx].pt
                if abs(y-v)>1.5 or x-u<2:
                    continue
                z = self.bf/(x-u)
                xyz = self.rotation.T @ np.array([(x-self.projection[0,2])*z/self.projection[0,0],
                              (y-self.projection[1,2])*z/self.projection[1,1],z])
                cells[int(y*4/left.shape[0])*8+int(x*8/left.shape[1])].append(xyz)
        tiles = []
        for index,points in enumerate(cells):
            sample = None
            if len(points)>=3:
                xyz=np.asarray(points)
                ranges=np.linalg.norm(xyz,axis=1)
                mid=np.argsort(ranges)[len(points)//2]
                x,y,z=xyz[mid]
                sample=dict(range_m=float(ranges[mid]),azimuth_deg=math.degrees(math.atan2(x,z)),
                            elevation_deg=math.degrees(math.atan2(-y,math.hypot(x,z))))
            tiles.append(dict(tile=index,matches=len(points),polar=sample))
        return tiles

    def run(self):
        while True:
            key,images,session,arrival = self.pending.get()
            try:
                frames = []
                observed = {}
                for role, jpeg in zip(("A", "B"), images):
                    frame = cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_GRAYSCALE) if jpeg else None
                    frames.append(frame)
                    if frame is None:
                        continue
                    if frame.shape[::-1] != self.calibration.size:
                        raise ValueError("Camera resolution differs from calibration")
                    points = self.orb.detect(frame)
                    w, h = self.calibration.size
                    counts = np.zeros(32, dtype=int)
                    for pt in points:
                        x, y = pt.pt
                        counts[int(y*4/h)*8+int(x*8/w)] += 1
                    observed[role] = counts.tolist()
                if self.left_channel=="B":
                    frames.reverse()
                tiles = self.measure(*frames) if all(f is not None for f in frames) else []
                self.file.write(json.dumps(dict(frame_key=key, session=session, laptop_monotonic_s=arrival,
                                           raw_tile_features=observed, stereo_tiles=tiles),
                                           allow_nan=False)+"\n")
            except (cv2.error,ValueError,OSError) as error:
                print(f"Stereo crop recording stopped: {error}",flush=True)
                self.file.close()
                return
