import unittest

import numpy as np

from horizon import CornerSpeed, fit_arc, route_limit
from scan_localization import Localizer, axes, features


class ArcTests(unittest.TestCase):
    def fit(self, poses, age=0.5, k=0):
        return fit_arc(poses, np.zeros(2), np.eye(2), np.zeros(2), np.eye(2), age, k, 1.31, 0.435)

    def test_curve(self):
        a = np.arange(1, 11) * 0.07
        pos = np.column_stack(
            (np.sin(a) + 0.2175 * (np.cos(a) - 1), 1 - np.cos(a) + 0.2175 * np.sin(a), a)
        )
        i, k, error = self.fit(pos, k=0.95)
        self.assertIsNotNone(i)
        self.assertAlmostEqual(k, 1.0, delta=0.04)
        self.assertLess(error, 0.02)
        self.assertIsNone(self.fit(pos, k=-1.0)[0])

    def test_route_limit(self):
        self.assertEqual(route_limit({}, None, 1.31), 1.31)
        self.assertEqual(route_limit({}, 1.09, 1.31), 1.09)
        route = {"curvature_limit": 1.09}
        self.assertEqual(route_limit(route, 1.09, 1.31), 1.09)
        self.assertEqual(route_limit(route, None, 1.31), 1.09)
        self.assertEqual(route_limit(route, 1.12, 1.31), 1.12)
        for cap in [0.0, np.nan, 1.32, 1.08]:
            with self.assertRaises(ValueError):
                route_limit(route, cap, 1.31)
        with self.assertRaises(ValueError):
            route_limit({"curvature_limit": np.inf}, None, 1.31)

    def test_retimed(self):
        pred = np.zeros((10, 3))
        pred[:, 0] = np.arange(1, 11) * 0.12
        result = fit_arc(
            pred, np.zeros(2), np.eye(2), np.array([0.3, 0]), np.eye(2), 1.2, 0.0, 1.31, 0.435
        )
        self.assertIsNotNone(result[0])
        self.assertAlmostEqual(result[1], 0)
        self.assertIsNone(self.fit(pred, age=1.61)[0])

    def test_corner(self):
        speed = CornerSpeed()
        self.assertAlmostEqual(speed.update(0, 0.02), 0.25)
        for _ in range(200):
            speed.update(-1.31, 0.02)
        self.assertAlmostEqual(speed.cap, np.sqrt(0.06 / 1.31), places=6)
        for k, dt in [(np.nan, 0.02), (1.0, 0.0), (0.0, 0.11)]:
            with self.assertRaises(ValueError):
                speed.update(k, dt)

    def test_unusable(self):
        pred = np.zeros((10, 3))
        pred[:, 2] = 1.0
        self.assertIsNone(self.fit(pred)[0])
        pred[:, 0] = np.arange(1, 11) * 0.1
        self.assertIsNone(self.fit(pred, age=2.0)[0])
        for invalid in [pred[1:], pred * np.nan]:
            with self.assertRaises(ValueError):
                self.fit(invalid)


class LocalizationTests(unittest.TestCase):
    def setUp(self):
        self.cloud = np.random.default_rng(2).uniform([-2, -2, 0.2], [2, 2, 1.7], (600, 3))
        self.loc = Localizer(features(self.cloud), [0.02, -0.02], 0.01, np.zeros(2), 0.435, 0.45)

    def test_delayed_scan(self):
        self.loc.predict(0, np.zeros(2))
        self.loc.predict(0.1, np.array([0.025, 0.025]))
        self.assertIsNotNone(self.loc.correct(0, self.cloud))
        np.testing.assert_allclose(self.loc.xy, [0.025, 0], atol=0.001)
        self.assertIsNone(self.loc.correct(0, self.cloud))
        self.assertIsNone(self.loc.correct(0.1, self.cloud + 10))
        self.assertAlmostEqual(self.loc.last_fix, 0)

    def test_turn(self):
        self.loc.predict(0.1, np.array([0, 0.045]))
        self.assertAlmostEqual(self.loc.yaw, 0.11)
        np.testing.assert_allclose(axes(self.loc.yaw) @ axes(-0.11), np.eye(2), atol=1e-8)
        self.loc.predict(1.0, np.zeros(2))
        self.assertIsNone(self.loc.correct(0.1, self.cloud))
        with self.assertRaises(ValueError):
            features(np.full((300, 3), np.nan))
        with self.assertRaises(ValueError):
            Localizer(np.zeros((2, 3)), [0, 0], 0, np.zeros(2), 0.435, 0.45)
