import argparse
from importlib.metadata import version
import json
import logging
import math
from pathlib import Path
import queue
import shutil
import threading
import time
import tomllib

from .core import CameraState


def load_config(path):
    with open(path, 'rb') as file:
        config = tomllib.load(file)
    receiver, inference = config['receiver'], config['inference']
    if receiver['backend'] not in ('gst-bridge', 'opencv-gst'):
        raise ValueError('receiver.backend must be gst-bridge or opencv-gst')
    ports = receiver['ports']
    if len(ports) != 2 or len(set(ports)) != 2 or any(type(p) is not int or not 1 <= p <= 65535 for p in ports):
        raise ValueError('Exactly two distinct UDP ports in 1..65535 are required')
    for section, key, minimum, maximum in [
        ('receiver', 'jitter_ms', 0, 5000), ('receiver', 'read_timeout_ms', 100, 10000),
        ('inference', 'imgsz', 32, 4096), ('inference', 'confidence', 0, 1),
        ('inference', 'max_age_ms', 1, 60000), ('display', 'stale_ms', 1, 60000),
        ('display', 'width', 160, 1920), ('logging', 'interval_seconds', .1, 3600),
    ]:
        value = config[section][key]
        if isinstance(value, bool) or not isinstance(value, (float, int)) or not math.isfinite(value) or not minimum <= value <= maximum:
            raise ValueError(f'Invalid {section}.{key}: {value}')
    for section, key in [('receiver', 'jitter_ms'), ('receiver', 'read_timeout_ms'),
                         ('inference', 'imgsz'), ('display', 'width')]:
        if type(config[section][key]) is not int:
            raise ValueError(f'{section}.{key} must be an integer')
    if not isinstance(inference['classes'], list) or any(type(c) is not int or c < 0 for c in inference['classes']):
        raise ValueError('classes must be a list of nonnegative integer class IDs')
    return config


def doctor(config):
    import cv2
    from .receiver import require_gstreamer
    print('OpenCV:', cv2.__version__)
    print('OpenCV GStreamer:', cv2.videoio_registry.hasBackend(cv2.CAP_GSTREAMER))
    if config['receiver']['backend'] == 'opencv-gst':
        require_gstreamer(cv2)
    else:
        import subprocess
        if not shutil.which('gst-launch-1.0') or not shutil.which('gst-inspect-1.0'):
            raise RuntimeError('GStreamer bin directory must be on PATH')
        for element in ('udpsrc', 'rtpjitterbuffer', 'rtpjpegdepay', 'queue', 'multipartmux', 'tcpclientsink'):
            subprocess.run([shutil.which('gst-inspect-1.0'), element], check=True, stdout=subprocess.DEVNULL)
        print('GStreamer bridge plugins: OK')
    try:
        import torch
        print('PyTorch:', torch.__version__, 'CUDA available:', torch.cuda.is_available())
    except ImportError:
        print('PyTorch: unavailable (required for YOLO)')


def render(states, config):
    import cv2
    import numpy as np
    for state in states:
        frame, detections = state.preview(config['inference']['max_age_ms'])
        health = state.health()
        offline = frame is None or frame.age_ms() > config['display']['stale_ms'] or health['error']
        canvas = np.zeros((360, 640, 3), np.uint8) if offline else frame.image.copy()
        if not offline:
            for detection in detections:
                x1, y1, x2, y2 = map(int, detection['bbox_xyxy'])
                cv2.rectangle(canvas, (x1, y1), (x2, y2), (0, 255, 0), 2)
                label = f"{detection['class_name']} {detection['confidence']:.2f}"
                cv2.putText(canvas, label, (x1, max(y1-8, 20)), cv2.FONT_HERSHEY_SIMPLEX, .6, (0, 255, 0), 2)
        width = config['display']['width']
        canvas = cv2.resize(canvas, (width, round(canvas.shape[0]*width/canvas.shape[1])))
        text = f"{state.camera_id} {'STALE/OFFLINE' if offline else 'LIVE'} DISARMED"
        cv2.putText(canvas, text, (10, 25), cv2.FONT_HERSHEY_SIMPLEX, .6, (0, 200, 255), 2)
        stats = f"RX {health['receive_fps']:.1f} FPS | YOLO {health['inference_fps']:.1f} FPS"
        cv2.putText(canvas, stats, (10, 50), cv2.FONT_HERSHEY_SIMPLEX, .5, (0, 200, 255), 1)
        cv2.imshow(state.camera_id, canvas)
    return cv2.waitKey(1) & 0xFF in (27, ord('q'))


def run(args, config):
    from .bridge import receive_bridge
    from .inference import YoloDetector, inference_loop
    from .receiver import receive
    doctor(config)
    detector = None if args.receive_only else YoloDetector(config['inference'])
    states = [CameraState(f'cam{i+1}') for i in range(2)]
    stop = threading.Event()
    failures = queue.Queue()
    threads = []

    def spawn(name, function, *arguments):
        def guarded():
            try:
                function(*arguments)
            except Exception as exc:
                logging.exception('%s failed', name)
                failures.put(exc)
                stop.set()
        thread = threading.Thread(target=guarded, name=name, daemon=True)
        threads.append(thread)
        thread.start()

    log_path = Path(args.log)
    log_path.parent.mkdir(parents=True, exist_ok=True)
    with log_path.open('a', encoding='utf-8') as logfile:
        def record(event):
            logfile.write(json.dumps(event, ensure_ascii=False) + '\n')
            logfile.flush()
        packages = {}
        for package in ('numpy', 'opencv-python', 'ultralytics', 'torch'):
            try:
                packages[package] = version(package)
            except Exception:
                packages[package] = None
        record(dict(event='start', config=config, packages=packages,
                    model_id=detector.model_id if detector else None,
                    synthetic=args.synthetic, control='DISARMED; not implemented'))
        try:
            for state, port in zip(states, config['receiver']['ports']):
                if args.synthetic or config['receiver']['backend'] == 'gst-bridge':
                    spawn(state.camera_id, receive_bridge, state, port, config['receiver'], stop, args.synthetic)
                else:
                    spawn(state.camera_id, receive, state, port, config['receiver'], stop)
            if detector:
                spawn('yolo', inference_loop, states, detector, config['inference']['max_age_ms'], stop)
            start = last_log = time.monotonic()
            while not stop.is_set():
                if args.seconds and time.monotonic() - start >= args.seconds:
                    break
                if not args.headless and render(states, config):
                    break
                if time.monotonic() - last_log >= config['logging']['interval_seconds']:
                    health = [state.health() for state in states]
                    record(dict(event='health', monotonic_ns=time.monotonic_ns(), cameras=health))
                    logging.info('%s', json.dumps(health))
                    last_log = time.monotonic()
                stop.wait(.015)
        except KeyboardInterrupt:
            pass
        finally:
            stop.set()
            for thread in threads:
                thread.join(timeout=5)
            if not args.headless:
                import cv2
                cv2.destroyAllWindows()
            health = [state.health() for state in states]
            record(dict(event='stop', cameras=health))
        if any(thread.is_alive() for thread in threads):
            raise RuntimeError('Worker shutdown timed out')
        if not failures.empty():
            raise RuntimeError('Pipeline worker failed') from failures.get()
        if any(state.received == 0 for state in states):
            raise RuntimeError('At least one camera received no frames; see logs and sender/port settings')
        if detector and any(state.inferred == 0 for state in states):
            raise RuntimeError('At least one camera completed no inference')


def main():
    parser = argparse.ArgumentParser(description='Catapillar dual-camera YOLO (perception only)')
    parser.add_argument('--config', default='configs/laptop.toml')
    parser.add_argument('--doctor', action='store_true')
    parser.add_argument('--receive-only', action='store_true', help='Do not load YOLO')
    parser.add_argument('--synthetic', action='store_true', help='Local GStreamer test patterns; no Pi needed')
    parser.add_argument('--headless', action='store_true')
    parser.add_argument('--seconds', type=float, default=0, help='0 = run until Ctrl+C or q')
    parser.add_argument('--log', default='logs/laptop.jsonl')
    args = parser.parse_args()
    logging.basicConfig(level=logging.INFO, format='%(asctime)s %(levelname)s %(message)s')
    try:
        if not math.isfinite(args.seconds) or args.seconds < 0:
            raise ValueError('--seconds must be finite and nonnegative')
        config = load_config(args.config)
        if args.doctor:
            doctor(config)
        else:
            run(args, config)
        return 0
    except Exception as exc:
        logging.error('%s', exc)
        return 1


if __name__ == '__main__':
    raise SystemExit(main())
