import unittest
from queue import Queue

import numpy as np

from realtime_drive import MAX_AGE, preview_distance, project, vehicle_hint
from realtime_views import latest, offer


class RealtimeTests(unittest.TestCase):
    def test_vehicle_hint(self):
        hint = vehicle_hint(0.435, 1 / 0.762)
        self.assertIn("Wheelbase 0.435 m", hint)
        self.assertIn("turning radius 0.762 m", hint)
        self.assertIn("Cannot rotate in place", hint)
        for length, limit in [(0, 1), (0.435, 0), (-1, 1), (1, np.nan), (np.inf, 1)]:
            with self.assertRaises(ValueError):
                vehicle_hint(length, limit)

    def test_braking_sweep(self):
        self.assertEqual(preview_distance(4.0, None), 0.20)
        self.assertEqual(preview_distance(4.0, 4.0), 0.20)
        self.assertAlmostEqual(preview_distance(6.5, 4.0), 0.02)
        for age in np.arange(0.1, 2.0, 0.1):
            t = np.linspace(age, 2.0, 1001) / 2
            # Numerically integrate the commanded velocity, including clearance.
            expected = 0.02 + 0.5 * np.trapezoid(1 - 10 * t**3 + 15 * t**4 - 6 * t**5, t)
            self.assertAlmostEqual(preview_distance(4.0 + age, 4.0), min(expected, 0.20), places=6)

    def test_project_at_current_pose(self):
        pred = np.zeros((10, 3))
        pred[1] = [0.55, 0.0, 0.0]
        axes = np.array([[0.0, 1.0], [-1.0, 0.0]])
        xy = np.array([1.0, 1.0])
        points, index, k = project(pred, xy, axes, xy + [0, 0.2], axes, MAX_AGE, 0.0, 1.31, 0.435)
        self.assertEqual(index, 1)
        self.assertEqual(k, 0.0)
        np.testing.assert_allclose(points[1], [1.0, 1.55])

    def test_expired_or_passed(self):
        pred = np.zeros((10, 3))
        pred[0, 0] = 0.35
        for age, x in [(-0.1, 0), (MAX_AGE + 0.001, 0), (0.5, 0.4)]:
            _, index, k = project(
                pred, np.zeros(2), np.eye(2), np.array([x, 0]), np.eye(2), age, 0.0, 1.31, 0.435
            )
            self.assertIsNone(index)
            self.assertIsNone(k)

    def test_invalid_prediction(self):
        with self.assertRaises(ValueError):
            project(
                np.full((10, 3), np.nan),
                np.zeros(2),
                np.eye(2),
                np.zeros(2),
                np.eye(2),
                0.5,
                0.0,
                1.31,
                0.435,
            )

    def test_display_backpressure(self):
        queue = Queue(2)
        self.assertTrue(offer(queue, 1))
        self.assertTrue(offer(queue, 2))
        self.assertFalse(offer(queue, 3))
        self.assertEqual(latest(queue, 0), 2)
        self.assertEqual(latest(queue, 3), 3)
