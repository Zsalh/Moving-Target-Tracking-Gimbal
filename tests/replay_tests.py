"""Replay integrity. Run from root after python run_all.py --test."""
import unittest
import cv2
import numpy as np

from analysis.player import (Player, Controls, load, LEFT, RIGHT, BOTTOM, TAB_X,
                             TAB_W, MODES, H, W)
from plant.closed import simulate, settings


class Replay(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.player = Player(load())

    def test_ui(self):
        control = Controls(self.player.n)
        for j, mode in enumerate(MODES):
            control.mouse(cv2.EVENT_LBUTTONDOWN, TAB_X+j*TAB_W+5, 38, 0, None)
            self.assertEqual(control.mode, mode)
            control.mouse(cv2.EVENT_LBUTTONDOWN, (LEFT+RIGHT)//2, BOTTOM, 0, None)
            self.assertTrue(control.paused)
            self.assertEqual(control.i, 500)
            control.key(ord('d'))
            self.assertEqual(control.i, 501)
            image = self.player.frame(control.i, mode, True, True)
            self.assertEqual(image.shape, (H, W, 3))
            self.assertGreater(image[146:620, 32:786].std(), 15)
        control.key(ord('r'))
        self.assertEqual(control.i, 0)
        control.key(32)
        self.assertFalse(control.paused)

    def test_exposure_reconstruction(self):
        # Check every displayed state and each delayed packet against a fresh
        # simulation. Iterate backwards to catch hidden frame-order dependence.
        for mode, log in self.player.logs.items():
            actual = simulate(settings(), mode=mode)
            for key, values in log.items():
                np.testing.assert_allclose(values, actual[key][::20], atol=1e-7)
            errors = actual['los'][1000:]
            np.testing.assert_allclose(self.player.scores[mode],
                                       [np.sqrt(np.mean(errors**2)), np.percentile(errors, 95)],
                                       atol=1e-7)
            sensor = self.player.sensors[mode]
            cam = sensor.camera
            for i in reversed(range(self.player.n)):
                arrival = i*20+cam.delay
                if arrival >= len(actual['t']):
                    continue
                _, center, dropped = sensor.exposure(i)
                stamp = actual['capture'][arrival]
                if center is None or dropped:
                    self.assertEqual(stamp, -1)
                else:
                    self.assertEqual(stamp, i*20)
                    self.assertAlmostEqual(center[0], cam.cx+cam.f*actual['detected_x'][arrival], 6)
                    self.assertAlmostEqual(center[1], cam.cy+cam.f*actual['detected_y'][arrival], 6)


if __name__ == '__main__':
    unittest.main()
