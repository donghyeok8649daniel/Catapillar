import unittest
from unittest.mock import patch

import cv2
import numpy as np

from laptop.display_roll import DisplayRoll


class DisplayRollTests(unittest.TestCase):
    def test_a_cannot_evict_b_or_refresh_orientation_when_b_stalls(self):
        roll = DisplayRoll()
        im = np.zeros((180,320,3), np.uint8)
        roll.submit(1,im,1.)
        roll.submit(0,im,1.1)
        self.assertEqual(roll.pending.get_nowait()[0],1)
        roll.anchor.set()
        with patch("laptop.display_roll.time.monotonic",return_value=1.):
            roll.observe(0,im,.9)
            self.assertTrue(roll.anchor.is_set())
            roll.observe(1,im,1.)
            self.assertEqual(roll.orientation(),"upright")
        with patch("laptop.display_roll.time.monotonic",return_value=2.):
            roll.observe(0,im,2.)
            self.assertEqual(roll.orientation(),"unknown")
            self.assertEqual(roll.source,1)
            self.assertEqual(roll.last_time,1.)

    def test_flip_return_and_loss_of_reference(self):
        scene = np.zeros((180, 320, 3), np.uint8)
        rng = np.random.default_rng(17)
        for x, y, radius, value in rng.integers([0, 0, 1, 64], [320, 180, 7, 255], (450, 4)):
            cv2.circle(scene, (int(x), int(y)), int(radius), (int(value),)*3, -1)
        roll = DisplayRoll()
        now = 0.0
        def view(angle):
            return cv2.warpAffine(scene, cv2.getRotationMatrix2D((160, 90), angle, 1), (320, 180))
        for sign in (1, -1):
            for angle in range(0, 181, 5):
                roll.observe(1, view(sign*angle), now)
                now += 0.08
            self.assertTrue(roll.inverted)
            for angle in range(180, -1, -5):
                roll.observe(1, view(sign*angle), now)
                now += 0.08
            self.assertFalse(roll.inverted)
        saved = roll.angle
        roll.observe(0, view(45), now)
        roll.observe(0, view(130), now+2)
        roll.observe(0, np.zeros_like(scene), now+2.1)
        self.assertEqual(roll.angle, saved)

    def test_rotating_foreground_on_static_background(self):
        rng = np.random.default_rng(12)
        background = rng.integers(0, 256, (180, 320, 3), dtype=np.uint8)
        patch = background[45:135, 80:240].copy()
        roll = DisplayRoll()
        before = roll.coefficients.copy()
        for t in range(40):
            frame = background.copy()
            frame[45:135, 80:240] = cv2.warpAffine(
                patch, cv2.getRotationMatrix2D((80, 45), 4*t, 1), (160, 90))
            roll.observe(1, frame, t/15)
        self.assertLess(abs(roll.angle), 2)
        self.assertFalse(roll.inverted)
        self.assertFalse(np.array_equal(before, roll.coefficients))

    def test_tracks_background_despite_stationary_foreground(self):
        rng = np.random.default_rng(39)
        scene = rng.integers(0, 256, (180, 320, 3), dtype=np.uint8)
        roll = DisplayRoll()
        for step in range(37):
            frame = cv2.warpAffine(scene, cv2.getRotationMatrix2D((160, 90), 5*step, 1),
                                   (320, 180), borderMode=cv2.BORDER_REFLECT)
            frame[65:115, 85:235] = scene[65:115, 85:235]
            roll.observe(1, frame, step/15)
        self.assertTrue(roll.inverted)
        self.assertLess(abs(abs(roll.angle)-180), 8)
