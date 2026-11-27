import unittest

import cv2
import numpy as np

from laptop.display_roll import DisplayRoll


class DisplayRollTests(unittest.TestCase):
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
                roll.observe(0, view(sign*angle), now)
                now += 0.08
            self.assertTrue(roll.inverted)
            for angle in range(180, -1, -5):
                roll.observe(0, view(sign*angle), now)
                now += 0.08
            self.assertFalse(roll.inverted)
        saved = roll.angle
        roll.observe(1, view(45), now)
        roll.observe(1, view(130), now+2)
        roll.observe(1, np.zeros_like(scene), now+2.1)
        self.assertEqual(roll.angle, saved)
