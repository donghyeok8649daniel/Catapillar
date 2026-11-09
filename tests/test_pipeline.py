import threading
import time
import unittest

from laptop.__main__ import load_config
from laptop.bridge import MultipartParser, MAX_JPEG
from laptop.core import CameraState, DetectionResult, FairScheduler, Frame
from laptop.inference import infer_once, inference_loop


def frame(state, number, timestamp=None):
    return Frame(state.camera_id, state.session, number,
                 time.monotonic_ns() if timestamp is None else timestamp, 1280, 720, object())


class PipelineTests(unittest.TestCase):
    def setUp(self):
        self.states = [CameraState('cam1'), CameraState('cam2')]
        for state in self.states:
            state.new_session('session1')

    def test_latest_slot_overwrites_and_consumes_once(self):
        state = self.states[0]
        for number in range(100):
            state.publish(frame(state, number))
        self.assertEqual(state.dropped, 99)
        self.assertEqual(state.take(1000).frame_id, 99)
        self.assertIsNone(state.take(1000))

    def test_fairness_under_busy_first_camera(self):
        scheduler = FairScheduler(self.states)
        for state in self.states:
            state.publish(frame(state, 1))
        self.assertEqual(scheduler.next(1000)[0].camera_id, 'cam1')
        self.states[0].publish(frame(self.states[0], 2))
        self.assertEqual(scheduler.next(1000)[0].camera_id, 'cam2')

    def test_missing_camera_does_not_starve_other(self):
        self.states[1].publish(frame(self.states[1], 1))
        self.assertEqual(FairScheduler(self.states).next(1000)[0].camera_id, 'cam2')

    def test_stale_input_and_stale_result_are_discarded(self):
        state = self.states[0]
        state.publish(frame(state, 1, timestamp=0))
        self.assertIsNone(state.take(200, now_ns=201_000_000))
        result = DetectionResult(frame(state, 2, 0), 1, 201_000_000, 'model', ())
        self.assertFalse(state.complete(result, 200))
        self.assertIsNone(state.result)

    def test_reconnect_rejects_inflight_old_result(self):
        state = self.states[0]
        old = frame(state, 1)
        state.new_session('session2')
        state.publish(old)
        self.assertIsNone(state.latest)
        self.assertFalse(state.complete(DetectionResult(old, 0, time.monotonic_ns(), 'model', ()), 1000))

    def test_preview_uses_exact_inferred_image(self):
        state = self.states[0]
        first = frame(state, 1)
        state.publish(first)
        result = DetectionResult(first, time.monotonic_ns(), time.monotonic_ns(), 'model', ({'bbox': 1},))
        state.complete(result, 1000)
        state.publish(frame(state, 2))
        shown, detections = state.preview(1000)
        self.assertIs(shown, first)
        self.assertEqual(detections, result.detections)

    def test_worker_discards_inference_finishing_too_late(self):
        class Detector:
            model_id = 'fake'
            def predict(self, image):
                return ()
        state = self.states[0]
        captured = frame(state, 1)
        state.publish(captured)
        ticks = iter([captured.recv_monotonic_ns, captured.recv_monotonic_ns + 201_000_000])
        self.assertTrue(infer_once(FairScheduler(self.states), Detector(), 200, lambda: next(ticks)))
        self.assertIsNone(state.result)

    def test_idle_worker_stops(self):
        stop = threading.Event()
        worker = threading.Thread(target=inference_loop, args=(self.states, None, 200, stop))
        worker.start()
        stop.set()
        worker.join(1)
        self.assertFalse(worker.is_alive())

    def test_fps_falls_to_zero_after_disconnect(self):
        state = self.states[0]
        state.publish(frame(state, 1, 100_000_000))
        state.publish(frame(state, 2, 200_000_000))
        self.assertEqual(state.health(200_000_000)['receive_fps'], 10)
        self.assertEqual(state.health(3_000_000_000)['receive_fps'], 0)

    def test_example_config(self):
        self.assertEqual(load_config('configs/laptop.toml')['receiver']['ports'], [5000, 5002])


class MultipartTests(unittest.TestCase):
    def test_fragmented_and_coalesced_frames(self):
        payloads = [b'abc\r\n--catapillar', b'xyz']
        stream = b''.join(b'--catapillar\r\nContent-Type: image/jpeg\r\nContent-Length: ' +
                          str(len(payload)).encode() + b'\r\n\r\n' + payload + b'\r\n'
                          for payload in payloads)
        for chunk_size in (1, 7, len(stream)):
            parser = MultipartParser()
            decoded = []
            for start in range(0, len(stream), chunk_size):
                decoded.extend(parser.feed(stream[start:start+chunk_size]))
            self.assertEqual(decoded, payloads)

    def test_rejects_unbounded_body_and_header(self):
        with self.assertRaises(ValueError):
            MultipartParser().feed(b'--catapillar\r\nContent-Length: ' + str(MAX_JPEG+1).encode() + b'\r\n\r\n')
        with self.assertRaises(ValueError):
            MultipartParser().feed(b'x'*4097)


if __name__ == '__main__':
    unittest.main()
