"""Independent OpenCV/GStreamer appsink receiver per camera."""
import logging
import uuid
from time import monotonic_ns

from .core import Frame

def pipeline(port, jitter_ms):
    return (f'udpsrc port={port} reuse=false caps="application/x-rtp,media=video,'
            'encoding-name=JPEG,payload=26,clock-rate=90000" ! '
            f'rtpjitterbuffer latency={jitter_ms} drop-on-latency=true ! '
            'rtpjpegdepay ! jpegdec ! videoconvert ! video/x-raw,format=BGR ! '
            'appsink max-buffers=1 drop=true sync=false')


def require_gstreamer(cv2):
    if not cv2.videoio_registry.hasBackend(cv2.CAP_GSTREAMER):
        raise RuntimeError('OpenCV GStreamer backend unavailable. Installing the GStreamer '
                           'runtime alone does not enable it. See docs/yolo-laptop.ko.md.')


def receive(state, port, config, stop):
    import cv2
    while not stop.is_set():
        cap = None
        try:
            session = uuid.uuid4().hex
            state.new_session(session)
            cap = cv2.VideoCapture()
            params = [cv2.CAP_PROP_OPEN_TIMEOUT_MSEC, config['read_timeout_ms'],
                      cv2.CAP_PROP_READ_TIMEOUT_MSEC, config['read_timeout_ms']]
            if not cap.open(pipeline(port, config['jitter_ms']), cv2.CAP_GSTREAMER, params):
                raise RuntimeError(f'Cannot open UDP {port}; check port ownership and GStreamer plugins')
            frame_id = 0
            while not stop.is_set():
                ok, image = cap.read()
                received_ns = monotonic_ns()
                if not ok:
                    raise RuntimeError(f'UDP {port}: no decoded frame within timeout')
                if image is None or image.ndim != 3 or image.shape[2] != 3:
                    raise RuntimeError('Expected HWC BGR frame')
                frame_id += 1
                # Own the buffer independently of the decoder and its stride/lifetime.
                image = image.copy(order='C')
                image.flags.writeable = False
                height, width = image.shape[:2]
                state.publish(Frame(state.camera_id, session, frame_id, received_ns,
                                    width, height, image))
        except Exception as exc:
            state.fail(exc)
            logging.warning('%s: %s', state.camera_id, exc)
        finally:
            if cap is not None:
                cap.release()
        stop.wait(1)
