import hashlib
from pathlib import Path
from time import monotonic_ns

from .core import DetectionResult, FairScheduler


class YoloDetector:
    def __init__(self, config):
        from ultralytics import YOLO
        self.config = config
        self.model = YOLO(config['weights'], task='detect')
        if self.model.task != 'detect':
            raise ValueError('Only bounding-box detection weights are supported')
        weights = Path(self.model.ckpt_path or config['weights'])
        self.model_id = weights.name + ':sha256:' + hashlib.sha256(weights.read_bytes()).hexdigest()

    def predict(self, image):
        result = self.model.predict(image, device=self.config['device'],
                                    imgsz=self.config['imgsz'], conf=self.config['confidence'],
                                    classes=self.config['classes'] or None, verbose=False)[0]
        # Ultralytics xyxy is already in original-image coordinates.
        boxes = result.boxes
        return tuple(dict(class_id=int(cls), class_name=result.names[int(cls)],
                          confidence=float(conf), bbox_xyxy=[float(v) for v in xyxy])
                     for xyxy, conf, cls in zip(boxes.xyxy.cpu().tolist(),
                                               boxes.conf.cpu().tolist(), boxes.cls.cpu().tolist()))


def infer_once(scheduler, detector, max_age_ms, clock=monotonic_ns):
    item = scheduler.next(max_age_ms)
    if item is None:
        return False
    state, frame = item
    start = clock()
    detections = detector.predict(frame.image)
    result = DetectionResult(frame, start, clock(), detector.model_id, detections)
    state.complete(result, max_age_ms)
    return True


def inference_loop(states, detector, max_age_ms, stop):
    scheduler = FairScheduler(states)
    while not stop.is_set():
        if not infer_once(scheduler, detector, max_age_ms):
            stop.wait(.005)
