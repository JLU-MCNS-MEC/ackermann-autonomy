"""Checks for the optional visual concept (no structural simulation)."""

import unittest
from pathlib import Path

import numpy as np

import mujoco as mj

BASE = Path(__file__).resolve().parent / "mujoco"


def load(filename):
    model = mj.MjModel.from_xml_path(str(BASE / filename))
    data = mj.MjData(model)
    mj.mj_forward(model, data)
    return model, data


class BraceTests(unittest.TestCase):
    def test_geometry(self):
        old, before = load("ackermann_rover.xml")
        m, d = load("ackermann_front_brace.xml")
        np.testing.assert_allclose(old.body_mass, m.body_mass)
        np.testing.assert_allclose(before.cam_xpos, d.cam_xpos)
        np.testing.assert_allclose(before.cam_xmat, d.cam_xmat)
        for key in ["geom_xpos", "geom_xmat"]:
            np.testing.assert_allclose(
                getattr(before, key)[old.geom("mid360_dome").id],
                getattr(d, key)[m.geom("mid360_dome").id],
            )
        cam = d.cam("gemini_pro_rgbd")
        tilt = d.body("livox_mid360s_tilted").xmat.reshape(3, 3)
        all_points = []
        for name in ["front_stay", "front_clevis", "front_pins"]:
            mesh = m.mesh(name)
            start = int(mesh.vertadr[0])
            vertices = m.mesh_vert[start : start + int(mesh.vertnum[0])]
            g = d.geom(name)
            xyz = vertices @ g.xmat.reshape(3, 3).T + g.xpos
            all_points.extend(xyz)
            local = (xyz - cam.xpos) @ cam.xmat.reshape(3, 3)
            self.assertTrue(np.all(local[:, 1] < local[:, 2] * np.tan(np.deg2rad(29))))
            lidar = (xyz - d.geom("mid360_dome").xpos) @ tilt
            elevation = np.rad2deg(np.arctan2(lidar[:, 2], np.linalg.norm(lidar[:, :2], axis=1)))
            self.assertLess(elevation.max(), -7.0)
            print(name, "maximum elevation", elevation.max())
        points = np.array(all_points) - d.body("base_link").xpos
        np.testing.assert_allclose(points.min(0), [-0.06, 0.105, 0.3], atol=1e-5)
        np.testing.assert_allclose(points.max(0), [0.06, 0.25, 0.525], atol=1e-5)


if __name__ == "__main__":
    unittest.main()
