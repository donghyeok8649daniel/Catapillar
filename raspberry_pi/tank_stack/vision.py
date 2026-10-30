"""Independent camera capture and YOLO processes, bounded latest-frame queues.

Annotated JPEGs retain their original capture timestamp and frame ID. They are
never drawn over newer pixels or used as metric depth measurements.
"""
from __future__ import annotations

import math
from pathlib import Path
import queue
import time

from .hardware import put_latest
from .clock import monotonic


def parse_detections(result, width, height, stop_classes):
    boxes, blocked = [], False
    if result.boxes is None:
        return boxes, blocked
    for box in result.boxes:
        coords = [float(x) for x in box.xyxy[0].tolist()]
        if len(coords) != 4 or not all(math.isfinite(x) for x in coords):
            raise ValueError("Nonfinite detector box")
        label = str(result.names[int(box.cls.item())])
        confidence = float(box.conf.item())
        if not 0 <= confidence <= 1:
            raise ValueError("Invalid detector confidence")
        x1, y1, x2, y2 = coords
        x1, x2 = max(0., min(width, x1)), max(0., min(width, x2))
        y1, y2 = max(0., min(height, y1)), max(0., min(height, y2))
        if x2 <= x1 or y2 <= y1:
            continue
        zone = label in stop_classes and x2 > .25*width and x1 < .75*width and y2 > .65*height
        blocked |= zone
        boxes.append(dict(label=label, confidence=confidence, xyxy=[x1, y1, x2, y2], stop_zone=zone))
        if len(boxes) >= 40:
            break
    return boxes, bool(blocked)


def camera_worker(role, camera_config, vision, output, inference_input, stop):
    camera = None
    kind = camera_config["kind"]
    try:
        import cv2
        cv2.setNumThreads(1)
        if kind == "picamera2":
            from picamera2 import Picamera2
            camera = Picamera2(camera_config["source"])
            camera.configure(camera.create_video_configuration(main={"size": (vision["width"], vision["height"]), "format": "RGB888"}))
            camera.start()
        else:
            camera = cv2.VideoCapture(camera_config["source"])
            for key, value in [(cv2.CAP_PROP_FRAME_WIDTH, vision["width"]), (cv2.CAP_PROP_FRAME_HEIGHT, vision["height"]),
                               (cv2.CAP_PROP_FPS, vision["fps"]), (cv2.CAP_PROP_BUFFERSIZE, 1)]:
                camera.set(key, value)
            if not camera.isOpened():
                raise OSError("Cannot open camera")
        frame_id = 0
        while not stop.is_set():
            started = monotonic()
            if kind == "picamera2":
                frame = camera.capture_array()  # RGB888 packed output is OpenCV BGR.
            else:
                ok, frame = camera.read()
                if not ok:
                    raise OSError("No camera frame")
            captured = monotonic()
            if captured-started > .6:
                raise OSError("Camera read exceeded freshness budget")
            frame = cv2.resize(frame, (vision["width"], vision["height"]))
            ok, encoded = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, 70])
            if not ok:
                raise OSError("JPEG encoding failed")
            frame_id += 1
            message = dict(kind="frame", role=role, frame_id=frame_id, timestamp=captured,
                           jpeg=encoded.tobytes(), width=vision["width"], height=vision["height"])
            put_latest(output, message)
            if inference_input is not None:
                put_latest(inference_input, message)
            stop.wait(max(0., 1/vision["fps"]-(monotonic()-started)))
    except Exception as exc:
        put_latest(output, dict(kind="camera_error", role=role, error=str(exc)))
    finally:
        if camera is not None:
            if kind == "picamera2":
                camera.stop()
                camera.close()
            else:
                camera.release()


def detector_worker(vision, incoming, output, stop):
    try:
        import cv2
        import numpy as np
        from ultralytics import YOLO
        path = Path(vision["model_path"] or "")
        if not path.is_file():
            raise ValueError("YOLO requires existing local model_path; automatic weight download is disabled")
        cv2.setNumThreads(1)
        try:
            import torch
            torch.set_num_threads(1)
        except ImportError:
            pass
        model = YOLO(str(path))
        latest, previous_role = {}, "rear"
        while not stop.is_set():
            try:
                message = incoming.get(timeout=.1)
                latest[message["role"]] = message
                for _ in range(4):
                    try:
                        message = incoming.get_nowait()
                        latest[message["role"]] = message
                    except queue.Empty:
                        break
            except queue.Empty:
                continue
            available = [r for r, m in latest.items() if 0 <= monotonic()-m["timestamp"] < .6]
            if not available:
                latest.clear()
                continue
            role = next((r for r in available if r != previous_role), available[0])
            message = latest.pop(role)
            previous_role = role
            image = cv2.imdecode(np.frombuffer(message["jpeg"], dtype=np.uint8), cv2.IMREAD_COLOR)
            if image is None:
                raise ValueError("Invalid camera JPEG")
            started = monotonic()
            result = model.predict(image, imgsz=vision["imgsz"], conf=vision["confidence"], device="cpu", verbose=False, max_det=40)[0]
            boxes, blocked = parse_detections(result, message["width"], message["height"], vision["stop_classes"])
            ok, jpeg = cv2.imencode(".jpg", result.plot(), [cv2.IMWRITE_JPEG_QUALITY, 70])
            if not ok:
                raise ValueError("Annotated JPEG encoding failed")
            put_latest(output, dict(kind="detection", role=role, jpeg=jpeg.tobytes(),
                detection_frame_id=message["frame_id"], detection_timestamp=message["timestamp"],
                detection_ok=True, detections=boxes, blocked=blocked,
                inference_ms=(monotonic()-started)*1000))
            stop.wait(1/vision["inference_hz"])
    except Exception as exc:
        put_latest(output, dict(kind="vision_error", error=str(exc)))


def demo_frame(role, frame_id, now, blocked=False):
    """Synthetic preview, labelled in pixels; never presented as YOLO inference."""
    import io
    from PIL import Image, ImageDraw
    image = Image.new("RGB", (640, 360), "#111f35")
    draw = ImageDraw.Draw(image)
    draw.rectangle((0, 190, 640, 360), fill="#344353")
    draw.polygon([(80, 360), (290, 190), (350, 190), (560, 360)], fill="#526271")
    draw.text((20, 20), f"SIMULATION / {role.upper()} / frame {frame_id}", fill="#7ef6cd")
    draw.text((20, 44), "No camera / no YOLO model / no physical motor output", fill="white")
    if blocked:
        draw.rectangle((265, 160, 380, 335), outline="#ff7979", width=4)
        draw.text((267, 140), "DEMO PERSON - STOP", fill="#ff7979")
    encoded = io.BytesIO()
    image.save(encoded, "JPEG", quality=70)
    return dict(kind="frame", role=role, frame_id=frame_id, timestamp=now, jpeg=encoded.getvalue(),
                width=640, height=360, detections=[], detection_ok=True, detection_timestamp=now,
                blocked=blocked, annotated=blocked, inference_ms=None, synthetic=True)


def demo_camera_worker(output, stop, obstacle_flag):
    """Even synthetic JPEG/font work stays outside the control loop."""
    frame_id = 0
    try:
        while not stop.is_set():
            frame_id += 1
            for role in ("front", "rear"):
                put_latest(output, demo_frame(role, frame_id, monotonic(), bool(obstacle_flag.value)))
            stop.wait(.1)
    except Exception as exc:
        put_latest(output, dict(kind="vision_error", error=str(exc)))
