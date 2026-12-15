"""Run with PYTHONPATH=. after sourcing ROS and the workspace."""
import unittest
import numpy as np
from mobile_cloud import Cloud


K = np.array([64., 64., 63.5, 63.5] + [0.] * 8)


def render(cloud, colour, distance, shift=0.):
    transform = np.eye(4)
    transform[0, 3] = shift
    frame = np.full((128, 128, 3), colour, np.uint8)
    depth = np.full((16, 16), distance, np.uint16)
    result = cloud.snapshot().recolour(transform, K, frame, depth)
    cloud.apply(result)


def grey(xyz):
    cloud = Cloud("livox", .01, .0105)
    cloud.add(np.array(xyz, float), np.full((len(xyz), 3), 138, np.uint8))
    return cloud


class ColourTests(unittest.TestCase):
    def test_depth_and_occlusion(self):
        cloud = grey([[0, 0, 1], [0, 0, 2], [0, 0, -1], [4, 4, 1]])
        for distance in [0, 500, 2000]:
            render(cloud, [255, 0, 0], distance)
            self.assertEqual(cloud.stats()["measured"], 0)
        render(cloud, [100, 100, 100], 1000)
        self.assertEqual(cloud.stats()["history_filled"], 1)
        np.testing.assert_array_equal(cloud.points()[1][:, 0], [100, 138, 138, 138])

    def test_better_view_preserves_geometry_and_never_downgrades(self):
        cloud = grey([[0, 0, 1]])
        render(cloud, [150, 30, 20], 1000, .85)
        render(cloud, [40, 180, 55], 1000)
        render(cloud, [120, 20, 100], 1000, -.85)
        cloud.add(np.array([[.001, 0., 1.]]), np.zeros((1, 3), np.uint8))
        np.testing.assert_array_equal(cloud.points()[0], [[0, 0, 1]])
        np.testing.assert_array_equal(cloud.points()[1], [[40, 180, 55]])
        self.assertEqual(cloud.stats()["better_views"], 1)

    def test_delta_and_replay(self):
        cloud = grey([[0, 0, 1], [.5, 0, 1]])
        cloud.delta(2, 2, 2)
        render(cloud, [37, 90, 128], 1000, .85)
        render(cloud, [142, 90, 72], 1000)
        data = np.frombuffer(cloud.delta(2, 2, 2), np.uint32)
        self.assertEqual(len(data), 7+2*2)
        self.assertEqual(list(data[7::2]), [0, 1])
        self.assertEqual(data[8], 0xff485a8e)
        cloud.resend()
        cloud.add(np.array([[.3, 0., 1.]]), np.full((1, 3), 138, np.uint8))
        data = np.frombuffer(cloud.delta(2, 2, 1), np.uint32)
        self.assertEqual(data[1] & 1, 1)
        self.assertEqual(list(data[2:7]), [2, 1, 0, 1, 0])
        self.assertEqual(cloud.pending, 1)
        cloud.delta(1, 1, 1)
        self.assertEqual(cloud.pending, 0)


if __name__ == "__main__":
    unittest.main()
