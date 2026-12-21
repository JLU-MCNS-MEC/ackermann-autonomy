import json
import tempfile
import unittest
from dataclasses import replace
from pathlib import Path
from unittest.mock import patch

import numpy as np

import transfer_suite as suite
from driver_replay import evaluate, load_config
from route_preview import preview
from transfer_report import score


class AuditTests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        (self.root / "alternate.json").write_text('{"goal":[0,0]}')
        (self.root / "wide2.json").write_text("{}")
        np.save(self.root / "map.npy", np.zeros((1, 3)))
        self.items = {}
        for route, filename in suite.ROUTES.items():
            for key, seed in suite.SEEDS.items():
                folder = self.root / (route + key)
                folder.mkdir()
                self.items[folder] = {
                    "failed": [],
                    "route": filename,
                    "stress_seed": seed,
                    "horizon": True,
                    "vehicle_hint": True,
                    "lidar_guard": True,
                    "route_supervised": True,
                    "path_m": 25.0,
                }
                goal = (
                    [0.0, 0.0]
                    if route == "wide"
                    else json.loads((suite.BASE / filename).read_text())["goal"]
                )
                np.save(folder / "drive_poses.npy", [goal])

    def test_complete_and_wrong_goal(self):
        with patch.object(suite, "score", side_effect=self.items.get):
            self.assertTrue(suite.audit(self.root)["passed"])
            np.save(self.root / "wide17/drive_poses.npy", [[0.101, 0.0]])
            result = suite.audit(self.root)
            self.assertFalse(result["passed"])
            self.assertIn("original_goal", result["runs"]["wide17"]["failed"])

    def test_reserved_steering(self):
        for route, filename in suite.RESERVED.items():
            folder = self.root / (route + "17")
            (self.root / filename).write_text(
                json.dumps({"curvature_limit": suite.PLANNING_CAPS[route]})
            )
            self.items[folder].update(
                route=filename, max_curvature=1.09, curvature_limit=1.09, guard_delay_ms=80
            )
            log = np.zeros((21, 5))
            log[:, 0] = np.arange(1, 22) * 0.002
            log[:, 1] = 0.2
            log[:, 2] = 1.09
            np.save(folder / "physics.npy", log)
        with patch.object(suite, "score", side_effect=self.items.get):
            self.assertTrue(suite.audit(self.root, True)["passed"])
            log[:, 2] = 1.31
            np.save(folder / "physics.npy", log)
            self.assertFalse(suite.audit(self.root, True)["passed"])

    def test_mixed_profiles(self):
        self.items[self.root / "rooms43"]["stress_seed"] = 17
        with (
            patch.object(suite, "score", side_effect=self.items.get),
            self.assertRaises(ValueError),
        ):
            suite.audit(self.root)

    def test_truncated(self):
        (self.root / "scene_contacts.json").write_text("{}")
        np.save(self.root / "physics.npy", np.zeros((1, 5)))
        for name in ["drive_telemetry", "localization"]:
            (self.root / (name + ".csv")).write_text("header\n0,0,0,0,0,0,0,0\n0,0,0,0,0,0,0,0\n")
        (self.root / "rounds.jsonl").write_text("")
        with self.assertRaises(ValueError):
            score(self.root)


class PreviewTests(unittest.TestCase):
    def test_margin(self):
        route = {"waypoints_xy": [[0.05 * i, 0.0] for i in range(30)], "yaw_rad": [0.0] * 30}
        points = np.array([[0.65, 0.36, 0.55], [0.45, 0.01, 0.01]])
        self.assertAlmostEqual(preview(route, points)["min_extra_half_width_m"], 0.05)
        self.assertIsNone(preview(route, points + [5, 0, 0])["waypoint"])
        with self.assertRaises(ValueError):
            preview(route, points, limit=0)
        with self.assertRaises(ValueError):
            preview(route, points[1:])


class DriverTests(unittest.TestCase):
    def test_clipping_and_watchdog(self):
        cfg = replace(load_config(), wheelbase_m=0.56, max_steering_rad=0.55)
        log = np.array([[0.02, 0.0, 0.0], [0.04, 0.2, 1.31], [0.06, 0.25, -1.31]])
        result = evaluate(log, cfg)
        self.assertEqual(result["steer_clipped"], 2)
        self.assertTrue(result["watchdog_stopped"])
        self.assertEqual(evaluate(log, replace(cfg, wheelbase_m=0.435))["steer_clipped"], 0)

    def test_malformed(self):
        for data in [np.zeros((1, 3)), np.zeros((2, 3)), np.full((2, 3), np.nan)]:
            with self.assertRaises(ValueError):
                evaluate(data, load_config())
