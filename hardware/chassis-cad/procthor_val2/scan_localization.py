"""Wheel odometry corrected by planar ICP against a surveyed XYZ point map."""

import argparse
import json
from pathlib import Path

import numpy as np
from scipy.spatial import cKDTree


def axes(yaw):
    c, s = np.cos(yaw), np.sin(yaw)
    return np.array([[c, s], [-s, c]])


def features(cloud):
    if cloud.ndim != 2 or cloud.shape[1] != 3 or not np.isfinite(cloud).all():
        raise ValueError("Expected finite XYZ scan")
    keep = (cloud[:, 2] > 0.10) & (cloud[:, 2] < 2.1) & (np.linalg.norm(cloud[:, :2], axis=1) < 4.0)
    return cloud[keep][:, [1, 0, 2]] * [1, -1, 1]


def survey(model, routes):
    """Offline simulated mapping only. Sample known survey poses every ~24 cm."""
    import mujoco as mj

    from lidar_view import LidarView

    d = mj.MjData(model)
    mj.mj_step(model, d, nstep=250)
    sensor = LidarView(model)
    points = []
    for route in routes:
        for xy, yaw in list(zip(route["waypoints_xy"], route["yaw_rad"], strict=True))[::5]:
            d.qpos[:2] = xy
            h = (yaw - np.pi / 2) / 2
            d.qpos[3:7] = [np.cos(h), 0, 0, np.sin(h)]
            mj.mj_forward(model, d)
            p = features(sensor.scan(d))
            p[:, :2] = xy + p[:, :2] @ axes(yaw)
            points.append(p)
    points = np.concatenate(points)
    _, idx = np.unique(np.round(points / 0.035).astype(int), axis=0, return_index=True)
    return points[idx]


class Localizer:
    """Planar estimate in map coordinates. Encoders are cumulative metres."""

    def __init__(self, points, xy, yaw, encoders, wheelbase, track):
        if (
            points.ndim != 2
            or points.shape[1] != 3
            or len(points) < 60
            or min(wheelbase, track) <= 0
        ):
            raise ValueError("Invalid map or wheel geometry")
        self.tree = cKDTree(points)
        self.xy = np.array(xy, dtype=float)
        self.yaw = yaw
        self.previous = encoders.copy()
        self.half = wheelbase / 2
        self.track = track
        self.history = {}
        self.last_fix = None
        self.ratio = 0.0

    def predict(self, stamp, encoders):
        dl, dr = encoders - self.previous
        self.previous = encoders.copy()
        a = (dr - dl) / self.track
        travel = (dl + dr) / 2 * np.sinc(a / (2 * np.pi))
        delta = np.array(
            [
                travel * np.cos(a / 2) + self.half * (np.cos(a) - 1),
                travel * np.sin(a / 2) + self.half * np.sin(a),
            ]
        )
        self.xy = self.xy + delta @ axes(self.yaw)
        self.yaw += a
        self.history[stamp] = (self.xy, self.yaw)
        while stamp - next(iter(self.history)) > 0.5:
            del self.history[next(iter(self.history))]

    def correct(self, stamp, cloud):
        if stamp not in self.history or self.last_fix is not None and stamp <= self.last_fix:
            return None
        p = features(cloud)[::2]
        if len(p) < 30:
            return None
        original, base = self.history[stamp]
        xy, yaw = original, base
        for _ in range(5):
            rotated = p[:, :2] @ axes(yaw)
            distances, idx = self.tree.query(
                np.column_stack((rotated + xy, p[:, 2])), distance_upper_bound=0.12
            )
            valid = np.isfinite(distances)
            self.ratio = float(valid.mean())
            if self.ratio < 0.50 or valid.sum() < 30:
                return None
            # Small SE(2) point-to-point least squares step about the scan origin.
            points = rotated[valid]
            residual = self.tree.data[idx[valid], :2] - xy - points
            centered = points - points.mean(axis=0)
            denom = np.sum(centered**2)
            if denom < 1:
                return None
            dyaw = np.sum(centered[:, 0] * residual[:, 1] - centered[:, 1] * residual[:, 0]) / denom
            shift = residual.mean(axis=0) - dyaw * np.array(
                [-points[:, 1].mean(), points[:, 0].mean()]
            )
            xy = xy + shift
            yaw += dyaw
            if np.linalg.norm(shift) < 0.0003 and abs(dyaw) < 0.0002:
                break
        if np.linalg.norm(xy - original) > 0.08 or abs(yaw - base) > 0.08:
            return None
        # Bring the delayed correction forward through accumulated wheel motion.
        for t, (x, h) in self.history.items():
            if t >= stamp:
                self.history[t] = (xy + (x - original) @ axes(yaw - base), h + yaw - base)
        self.xy, self.yaw = self.history[next(reversed(self.history))]
        self.last_fix = stamp
        return xy, axes(yaw)


if __name__ == "__main__":
    import mujoco as mj

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("routes", nargs="+", type=Path)
    args = parser.parse_args()
    m = mj.MjModel.from_xml_path(str(Path(__file__).with_name("apartment_rover.xml")))
    points = survey(m, [json.loads(r.read_text()) for r in args.routes])
    np.save(args.output, points)
    print(len(points), "map points")
