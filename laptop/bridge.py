"""GStreamer CLI bridge for Windows wheels without an OpenCV GStreamer backend.

Only the local hop is TCP. Pi traffic remains RTP/JPEG UDP. A dedicated reader
drains multipart JPEGs into a single compressed-frame slot before decoding.
"""
import logging
import shutil
import socket
import subprocess
import threading
import uuid
from time import monotonic_ns

from .core import Frame

BOUNDARY = b'--catapillar'
MAX_JPEG = 8 * 1024 * 1024


class MultipartParser:
    def __init__(self):
        self.buffer = bytearray()
        self.length = None

    def feed(self, data):
        self.buffer.extend(data)
        frames = []
        while True:
            if self.length is None:
                end = self.buffer.find(b'\r\n\r\n')
                if end < 0:
                    if len(self.buffer) > 4096:
                        raise ValueError('Multipart header exceeds limit')
                    break
                header = bytes(self.buffer[:end]).strip()
                del self.buffer[:end+4]
                lines = header.split(b'\r\n')
                if lines[0] != BOUNDARY:
                    raise ValueError('Invalid multipart boundary')
                fields = dict(line.lower().split(b':', 1) for line in lines[1:])
                self.length = int(fields[b'content-length'].strip())
                if not 0 < self.length <= MAX_JPEG:
                    raise ValueError('Invalid JPEG size')
            if len(self.buffer) < self.length:
                break
            frames.append(bytes(self.buffer[:self.length]))
            del self.buffer[:self.length]
            self.length = None
        return frames


def command(port, tcp_port, jitter_ms, synthetic=False):
    source = (['videotestsrc', 'is-live=true', '!',
               'video/x-raw,width=640,height=480,framerate=30/1', '!', 'jpegenc']
              if synthetic else
              ['udpsrc', f'port={port}', 'reuse=false',
               'caps=application/x-rtp,media=video,encoding-name=JPEG,payload=26,clock-rate=90000',
               '!', 'rtpjitterbuffer', f'latency={jitter_ms}', 'drop-on-latency=true',
               '!', 'rtpjpegdepay'])
    return [shutil.which('gst-launch-1.0') or 'gst-launch-1.0', '-q', *source,
            '!', 'queue', 'max-size-buffers=1', 'max-size-bytes=0', 'max-size-time=0',
            'leaky=downstream', '!', 'multipartmux', 'boundary=catapillar',
            '!', 'tcpclientsink', 'host=127.0.0.1', f'port={tcp_port}',
            'sync=false', 'async=false']


def receive_bridge(state, port, config, stop, synthetic=False):
    import cv2
    import numpy as np
    while not stop.is_set():
        process = connection = reader = None
        ended = threading.Event()
        lock = threading.Lock()
        pending = [None]
        errors = []
        session = uuid.uuid4().hex
        state.new_session(session)
        try:
            with socket.socket() as listener:
                listener.bind(('127.0.0.1', 0))
                listener.listen(1)
                listener.settimeout(.2)
                process = subprocess.Popen(command(port, listener.getsockname()[1],
                                                    config['jitter_ms'], synthetic),
                                           stdout=subprocess.DEVNULL,
                                           creationflags=getattr(subprocess, 'CREATE_NO_WINDOW', 0))
                deadline = monotonic_ns() + 5_000_000_000
                while connection is None and not stop.is_set():
                    if process.poll() is not None:
                        raise RuntimeError('GStreamer exited; see its diagnostics above')
                    if monotonic_ns() > deadline:
                        raise RuntimeError('GStreamer bridge connection timed out')
                    try:
                        connection, _ = listener.accept()
                    except socket.timeout:
                        pass
            if connection is None:
                return
            connection.settimeout(.2)

            def drain():
                parser = MultipartParser()
                sequence = 0
                last = monotonic_ns()
                try:
                    while not stop.is_set() and not ended.is_set():
                        try:
                            data = connection.recv(65536)
                        except socket.timeout:
                            if monotonic_ns() - last > config['read_timeout_ms'] * 1_000_000:
                                raise RuntimeError(f'UDP {port}: JPEG receive timeout')
                            continue
                        if not data:
                            raise RuntimeError('GStreamer bridge disconnected')
                        for jpeg in parser.feed(data):
                            last = monotonic_ns()
                            sequence += 1
                            with lock:
                                if pending[0] is not None:
                                    with state.lock:
                                        state.compressed_dropped += 1
                                pending[0] = (sequence, last, jpeg)
                except Exception as exc:
                    errors.append(exc)
                finally:
                    ended.set()

            reader = threading.Thread(target=drain, name=state.camera_id+'-jpeg', daemon=True)
            reader.start()
            while not stop.is_set() and not ended.is_set():
                with lock:
                    item, pending[0] = pending[0], None
                if item is None:
                    stop.wait(.002)
                    continue
                sequence, received_ns, jpeg = item
                image = cv2.imdecode(np.frombuffer(jpeg, dtype=np.uint8), cv2.IMREAD_COLOR)
                if image is None:
                    state.fail('JPEG decode failed')
                    continue
                image.flags.writeable = False
                height, width = image.shape[:2]
                state.publish(Frame(state.camera_id, session, sequence, received_ns,
                                    width, height, image))
            if errors and not stop.is_set():
                raise errors[0]
        except Exception as exc:
            state.fail(exc)
            logging.warning('%s: %s', state.camera_id, exc)
        finally:
            ended.set()
            if connection is not None:
                connection.close()
            if process is not None:
                if process.poll() is None:
                    process.terminate()
                try:
                    process.wait(timeout=2)
                except subprocess.TimeoutExpired:
                    process.kill()
                    process.wait(timeout=2)
            if reader is not None:
                reader.join(timeout=1)
        stop.wait(1)
