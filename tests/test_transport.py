"""Opt-in real GStreamer loopback test: CATAPILLAR_INTEGRATION=1."""
import os
import shutil
import socket
import subprocess
import threading
import time
import unittest

from laptop.bridge import receive_bridge
from laptop.core import CameraState


@unittest.skipUnless(os.environ.get('CATAPILLAR_INTEGRATION') == '1', 'opt-in GStreamer integration')
class TransportTests(unittest.TestCase):
    def test_dual_rtp_receive_and_restart(self):
        sockets = [socket.socket(socket.AF_INET, socket.SOCK_DGRAM) for _ in range(2)]
        try:
            for sock in sockets:
                sock.bind(('127.0.0.1', 0))
            ports = [sock.getsockname()[1] for sock in sockets]
        finally:
            for sock in sockets:
                sock.close()
        states = [CameraState('test1'), CameraState('test2')]
        stop = threading.Event()
        config = dict(jitter_ms=30, read_timeout_ms=1000)
        workers = [threading.Thread(target=receive_bridge, args=(s, p, config, stop), daemon=True)
                   for s, p in zip(states, ports)]
        senders = []

        def sender(port):
            return subprocess.Popen([
                shutil.which('gst-launch-1.0'), '-q', 'videotestsrc', 'is-live=true',
                '!', 'video/x-raw,format=I420,width=1280,height=720,framerate=30/1',
                '!', 'jpegenc', '!', 'rtpjpegpay', '!', 'udpsink',
                'host=127.0.0.1', f'port={port}', 'sync=false'],
                stdout=subprocess.DEVNULL, creationflags=getattr(subprocess, 'CREATE_NO_WINDOW', 0))

        def until(predicate, timeout=12):
            deadline = time.monotonic() + timeout
            while not predicate() and time.monotonic() < deadline:
                time.sleep(.05)
            self.assertTrue(predicate(), [state.health() for state in states])

        try:
            for worker in workers:
                worker.start()
            senders.extend(sender(port) for port in ports)
            until(lambda: all(state.received >= 20 for state in states))
            for state in states:
                self.assertEqual((state.latest.width, state.latest.height), (1280, 720))
                self.assertEqual(state.latest.image.shape, (720, 1280, 3))
                self.assertFalse(state.latest.image.flags.writeable)
            old_session = states[0].session
            senders[0].terminate()
            senders[0].wait(timeout=3)
            until(lambda: states[0].read_errors > 0)
            unaffected_count = states[1].received
            senders[0] = sender(ports[0])
            until(lambda: states[0].session != old_session and states[0].latest is not None)
            self.assertGreater(states[1].received, unaffected_count)
            self.assertIsNone(states[0].health()['error'])
        finally:
            stop.set()
            for process in senders:
                if process.poll() is None:
                    process.terminate()
                process.wait(timeout=3)
            for worker in workers:
                worker.join(5)
            self.assertFalse(any(worker.is_alive() for worker in workers))
