"""Geometry checks independent of the imported CAD assemblies."""

import unittest

from build_s5 import FRONT, RAIL, K, clearance


class RailTest(unittest.TestCase):
    def test_selection(self):
        self.assertAlmostEqual(clearance(FRONT), 11.91316754)
        self.assertLess(clearance(110), 6)
        self.assertLess(clearance(150), 0)
        for e in [25, 26, 27, 28, 29, 30]:
            self.assertGreater(clearance(FRONT, e), 8)

    def test_flush(self):
        self.assertAlmostEqual(clearance(RAIL * K - 67), 0)

    def test_invalid(self):
        for a in [(0,), (-10,), (100, 33), (100, 0), (100, 25, 0), (float("nan"),)]:
            with self.assertRaises(ValueError):
                clearance(*a)
