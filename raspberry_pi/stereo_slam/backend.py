"""Owned ORB-SLAM3 subprocess and same-pair stereo depth preview."""
import json
from pathlib import Path
import queue
import subprocess
import threading
import time

import numpy as np

from .model import strict_json


class ORBBackend:
    def __init__(self, config, calibration, directory, stop_event=None):
        self.calibration = calibration
        self.stop_event = stop_event
        self.directory = Path(directory)
        executable = Path(config["bridge_executable"]).resolve()
        vocabulary = Path(config["orb_vocabulary"]).resolve()
        if not executable.is_file() or not vocabulary.is_file():
            raise ValueError("Build the ORB-SLAM3 bridge and configure an existing ORB vocabulary")
        self.settings = self.directory / "orb-settings.yaml"
        self.settings.write_text(calibration.orb_settings(config["fps"]), encoding="utf-8")
        self.log = (self.directory/"orb-stderr.log").open("w", encoding="utf-8")
        self.events = queue.Queue(maxsize=8)
        try:
            self.process = subprocess.Popen([str(executable), str(vocabulary), str(self.settings), str(self.directory/"orb")],
                stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=self.log, text=True, encoding="utf-8", bufsize=1,
                creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0))
        except BaseException:
            self.log.close()
            raise
        self.reader = threading.Thread(target=self._read, daemon=True)
        self.reader.start()
        self.matcher = None
        try:
            if self._event(120).get("event") != "ready":
                raise RuntimeError("Unexpected ORB startup response")
        except BaseException:
            self.close()
            raise

    def _read(self):
        try:
            for line in self.process.stdout:
                if line.startswith("CSLAM "):
                    self.events.put(strict_json(line[6:]), timeout=2)
        except Exception as exc:
            try:
                self.events.put_nowait(dict(event="error", error=str(exc)))
            except queue.Full:
                pass

    def _event(self, timeout=30):
        deadline = time.monotonic()+timeout
        while time.monotonic() < deadline:
            if self.stop_event is not None and self.stop_event.is_set():
                raise RuntimeError("SLAM processing cancelled during application shutdown")
            try:
                event = self.events.get(timeout=.1)
                if event.get("event") == "error":
                    raise RuntimeError(event.get("error", "Native SLAM error"))
                return event
            except queue.Empty:
                if self.process.poll() is not None:
                    raise RuntimeError(f"ORB bridge exited ({self.process.returncode}); inspect {self.directory/'orb-stderr.log'}")
        raise TimeoutError("ORB bridge response timed out")

    def _send(self, message):
        if self.process.poll() is not None:
            raise RuntimeError("ORB bridge is not running")
        self.process.stdin.write(json.dumps(message, allow_nan=False)+"\n")
        self.process.stdin.flush()

    def reset(self):
        self._send(dict(command="reset"))
        if self._event().get("event") != "reset":
            raise RuntimeError("ORB reset acknowledgement missing")

    def process_frame(self, packet, imu, depth_preview=True):
        import cv2
        cv2.setNumThreads(1)
        left, right = [cv2.imdecode(np.frombuffer(b, np.uint8), cv2.IMREAD_GRAYSCALE) for b in (packet.left, packet.right)]
        if left is None or right is None:
            raise ValueError("JPEG decoding failed")
        left, right = self.calibration.rectify(left, right)
        paths = [self.directory/"left.png", self.directory/"right.png"]
        for path, image in zip(paths, (left, right)):
            if not cv2.imwrite(str(path), image):
                raise OSError("Cannot write rectified frame")
        corrected = self.calibration.correct_imu(imu)
        started = time.perf_counter()
        self._send(dict(command="frame", seq=packet.seq, timestamp=packet.left_t,
                        left=str(paths[0]), right=str(paths[1]), imu=[s.row() for s in corrected]))
        event = self._event()
        if event.get("event") != "frame" or event.get("seq") != packet.seq:
            raise RuntimeError("ORB response frame identity mismatch")
        event["processing_ms"] = (time.perf_counter()-started)*1000
        depth_jpeg = None
        if depth_preview:
            depth_jpeg, median = self.depth(left, right)
            event["median_depth_m"] = median
        return event, depth_jpeg

    def depth(self, left, right):
        import cv2
        if self.matcher is None:
            disparities = min(128, ((left.shape[1]//3)//16)*16)
            self.matcher = cv2.StereoSGBM_create(numDisparities=disparities, blockSize=5,
                P1=8*25, P2=32*25, uniquenessRatio=12, speckleWindowSize=75, speckleRange=2,
                disp12MaxDiff=1, mode=cv2.STEREO_SGBM_MODE_SGBM_3WAY)
        disparity = self.matcher.compute(left, right).astype(np.float32)/16
        valid = disparity > .5
        depth = np.zeros_like(disparity)
        depth[valid] = self.calibration.bf/disparity[valid]
        valid &= (depth >= .2) & (depth <= 10)
        display = np.zeros_like(left)
        display[valid] = np.clip((10-depth[valid])/9.8*255, 0, 255).astype(np.uint8)
        color = cv2.applyColorMap(display, cv2.COLORMAP_TURBO)
        color[~valid] = 0
        ok, jpeg = cv2.imencode(".jpg", color, [cv2.IMWRITE_JPEG_QUALITY, 75])
        if not ok:
            raise ValueError("Depth preview encoding failed")
        return jpeg.tobytes(), float(np.median(depth[valid])) if valid.any() else None

    def close(self):
        if self.process.poll() is None:
            try:
                self._send(dict(command="shutdown"))
                self.process.stdin.close()
                self.process.wait(timeout=10)
            except (OSError, RuntimeError, subprocess.TimeoutExpired):
                self.process.terminate()
                try:
                    self.process.wait(timeout=3)
                except subprocess.TimeoutExpired:
                    self.process.kill()
                    self.process.wait(timeout=3)
        self.reader.join(timeout=1)
        if self.process.stdout:
            self.process.stdout.close()
        self.log.close()
