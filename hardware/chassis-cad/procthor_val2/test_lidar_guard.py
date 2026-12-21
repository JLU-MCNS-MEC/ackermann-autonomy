import sys
import unittest
from pathlib import Path

import mujoco as mj
import numpy as np

from lidar_guard import HORIZON, LidarGuard, speed_limit, swept_gap
from lidar_view import LidarView
from realtime_drive import vehicle_hint
from tracking import ramp

BASE = Path(__file__).resolve().parent
sys.path.insert(0, str(BASE.parent))
from mujoco_lightnav import KMAX, L, basis, drive


class GuardTests(unittest.TestCase):
    def test_center_and_turn(self):
        self.assertAlmostEqual(swept_gap(np.array([[0.51, 0]]), 0), 0.2)
        self.assertAlmostEqual(swept_gap(np.array([[0.5027, 0]]), 0), 0.193)
        self.assertEqual(swept_gap(np.array([[0.30, 0]]), 0), 0.0)
        p = np.array([[0.6, 0.46]])
        self.assertEqual(swept_gap(p, 0), HORIZON)
        self.assertLess(swept_gap(p, 1.3), HORIZON)
        self.assertEqual(swept_gap(p, -1.3), HORIZON)
        self.assertEqual(speed_limit(0.08), 0.0)
        self.assertLess(speed_limit(0.18), 0.25)
        self.assertEqual(speed_limit(HORIZON), 0.25)

    def test_pose_and_height(self):
        guard = LidarGuard(L)
        guard.ingest(
            1.0,
            np.zeros(2),
            np.eye(2),
            np.array([[0, 0.55, 0.42], [0, 0.35, 0.01], [0, 0.33, 1.2]]),
        )
        guard.update(1.1, np.array([0.04, 0]), np.eye(2), 0.0, 0.0)
        self.assertAlmostEqual(guard.gap, 0.2)
        guard.update(1.31, np.zeros(2), np.eye(2), 0.0, 0.0)
        self.assertEqual(guard.reason, "scan timeout")
        guard.ingest(1.32, np.zeros(2), np.eye(2), np.array([[0, 3.0, 0.42]]))
        guard.update(1.32, np.zeros(2), np.eye(2), 0.0, 0.0)
        self.assertEqual(guard.apply(0.25, 0.002), 0.0)

    def test_actuation_delay(self):
        self.assertAlmostEqual(speed_limit(0.20, 0), speed_limit(0.20))
        self.assertLess(speed_limit(0.20, 0.08), speed_limit(0.20))
        self.assertEqual(speed_limit(0.08, 0.08), 0.0)
        for bad in [-1.0, np.inf, np.nan]:
            with self.assertRaises(ValueError):
                speed_limit(0.2, bad)

    def test_disappearing_obstacle(self):
        guard = LidarGuard(L)
        guard.ingest(0, np.zeros(2), np.eye(2), np.array([[0, 1.4, 0.075]]))
        guard.ingest(0.1, np.zeros(2), np.eye(2), np.array([[0, 4.0, 1.0]]))
        guard.update(0.1, np.array([0.9, 0]), np.eye(2), 0.0, 0.0)
        self.assertAlmostEqual(guard.gap, 0.19)
        self.assertLess(guard.limit, 0.25)
        guard.ingest(7.1, np.zeros(2), np.eye(2), np.array([[0, 4.0, 1.0]]))
        self.assertEqual(len(guard.world), 0)

    def test_invalid(self):
        for points in [np.zeros((0, 3)), np.zeros((2, 2)), np.full((3, 3), np.nan)]:
            guard = LidarGuard(L)
            guard.ingest(1.0, np.zeros(2), np.eye(2), points)
            self.assertEqual(guard.reason, "invalid scan")
        with self.assertRaises(ValueError):
            swept_gap(np.zeros((2, 2)), np.nan)

    def test_vehicle_hint(self):
        hint = vehicle_hint(L, KMAX)
        self.assertIn("0.435 m", hint)
        self.assertIn("0.762 m", hint)
        self.assertIn("Cannot rotate in place", hint)


@unittest.skipUnless((BASE / "apartment_rover.xml").exists(), "Build the apartment first")
class SimulatedScanTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        # A 0.8 m tall obstacle directly ahead, added only in memory.
        xml = (BASE / "apartment_rover.xml").read_text()
        box = '<geom name="guard_fixture" type="box" size="0.18 0.06 0.40" pos="8.28 12.70 0.40" group="0"/>'
        cls.model = mj.MjModel.from_xml_string(xml.replace("<worldbody>", "<worldbody>" + box, 1))

    def test_wall_and_interruption(self):
        m = self.model
        for lost in [False, True]:
            d = mj.MjData(m)
            mj.mj_step(m, d, nstep=250)
            sensor = LidarView(m)
            guard = LidarGuard(L)
            speeds = []
            obstacle = m.geom("guard_fixture").id
            for i in range(2200):
                t = i * 0.002
                if i % 50 == 0 and (not lost or t < 1.5):
                    guard.ingest(t, d.qpos[:2].copy(), basis(d), sensor.scan(d))
                if i % 10 == 0:
                    guard.update(t, d.qpos[:2], basis(d), 0.0, 0.0)
                speed = guard.apply(0.25 * ramp(t / 2), 0.002)
                speeds.append(speed)
                drive(d, 0.0, speed)
                mj.mj_step(m, d)
                self.assertFalse(any(obstacle in (c.geom1, c.geom2) for c in d.contact))
            self.assertGreater(max(speeds), 0.1)
            self.assertEqual(guard.reason, "scan timeout" if lost else "lidar stop")
            self.assertLess(np.linalg.norm(d.qvel[:2]), 0.01)
            self.assertEqual(speeds[-1], 0.0)
            print(
                "guard",
                guard.reason,
                "peak",
                max(speeds),
                "gap",
                guard.gap,
                "final speed",
                np.linalg.norm(d.qvel[:2]),
            )
            if not lost:
                self.assertGreater(guard.gap, 0.03)
                self.assertLess(guard.gap, 0.10)
                self.assertTrue(any(0.02 < v < 0.15 for v in speeds[np.argmax(speeds) :]))


if __name__ == "__main__":
    unittest.main()
