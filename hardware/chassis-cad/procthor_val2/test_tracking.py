import unittest

import numpy as np

from tracking import Tracker, choose_prediction, ramp


class TrackingTests(unittest.TestCase):
    def setUp(self):
        self.route = np.column_stack((np.arange(21) * 0.05, np.zeros(21)))
        self.ctrl = Tracker(self.route, np.zeros(21), 0.435, 1.31)

    def test_ramp(self):
        self.assertEqual([ramp(t) for t in (-1, 0, 0.5, 1, 2)], [0, 0, 0.5, 1, 1])
        cmd = np.array([self.ctrl.command(i * 0.002, 0.002, 1.31) for i in range(1100)])
        self.assertLessEqual(np.abs(np.diff(cmd[:, 0])).max(), 0.0060001)
        self.assertLessEqual(np.abs(np.diff(cmd[:, 1])).max() / 0.002, 0.235)
        self.assertEqual(cmd[-1, 1], 0.25)

    def test_tracking_and_stop(self):
        k, _ = self.ctrl.aim(np.array([0.2, 0.03]), np.eye(2), 2.0)
        self.assertLess(k, 0.0)
        self.ctrl.aim(np.array([0.75, 0]), np.eye(2), 5.0)
        self.assertEqual(self.ctrl.stop_time, 5.0)
        self.assertEqual(self.ctrl.command(6.0, 0.002, 0.0)[1], 0.125)
        self.ctrl.aim(np.array([1.0, 0]), np.eye(2), 7.0)
        self.assertEqual(self.ctrl.command(7.0, 0.002, 0.0)[1], 0.0)

    def test_prediction_gate(self):
        pred = np.zeros((10, 3))
        pred[:, 2] = 0.5
        self.assertEqual(choose_prediction(pred, -1.0, 1.31, 0.435), (None, None))
        pred[2] = [0.35, 0.0, 0.0]
        self.assertEqual(choose_prediction(pred, 0.0, 1.31, 0.435), (2, 0.0))
        self.assertIsNone(choose_prediction(pred, 1.0, 1.31, 0.435)[0])

    def test_invalid(self):
        with self.assertRaises(ValueError):
            Tracker(self.route, [], 0.435, 1.31)
        for pred in (np.zeros((9, 3)), np.full((10, 3), np.nan)):
            with self.assertRaises(ValueError):
                choose_prediction(pred, 0.0, 1.31, 0.435)


if __name__ == "__main__":
    unittest.main()
