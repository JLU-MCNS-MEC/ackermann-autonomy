"""Compare planned routes on the same survey map before full MuJoCo trials."""

import argparse
import json
from collections import deque
from pathlib import Path

import numpy as np
from scipy.spatial import cKDTree

from scan_localization import axes
from tracking import Tracker


def preview(route, cloud, limit=1.09, yaw_gain=0.93):
    """Minimum map margin for an approximate delayed 50 Hz rear-axle tracker."""
    if not 0 < yaw_gain <= 1.5 or not 0 < limit <= 1.31:
        raise ValueError("Invalid yaw gain or steering limit")
    points = cloud[(cloud[:, 2] > 0.055) & (cloud[:, 2] < 0.75), :2]
    if not len(points):
        raise ValueError("No obstacle observations at chassis height")
    tree = cKDTree(points)
    path = np.asarray(route["waypoints_xy"])
    tracker = Tracker(path, route["yaw_rad"], 0.435, limit)
    xy = path[0].copy()
    yaw = route["yaw_rad"][0]
    queue = deque([0.0] * 3)
    minimum = np.inf
    nearest = None
    for i in range(24000):
        frame = axes(yaw)
        desired, _ = tracker.aim(xy, frame, i * 0.02)
        k, v = tracker.command(i * 0.02, 0.02, desired)
        queue.append(k)
        applied = queue.popleft() * yaw_gain
        if i % 5 == 0:
            # L-infinity distance gives the extra half-width of the square guard box.
            local = (points[tree.query_ball_point(xy, 0.65)] - xy) @ frame.T
            if len(local):
                margin = float(np.min(np.max(np.abs(local), axis=1)) - 0.31)
                if margin < minimum:
                    minimum = margin
                    nearest = tracker.progress
        if tracker.stop_time is not None:
            break
        ds = v * 0.02
        angle = applied * ds
        delta = np.array(
            [
                ds * np.cos(angle / 2) + 0.2175 * (np.cos(angle) - 1),
                ds * np.sin(angle / 2) + 0.2175 * np.sin(angle),
            ]
        )
        xy = xy + delta @ frame
        yaw += angle
    else:
        raise ValueError("Route tracking timed out")
    return {
        "min_extra_half_width_m": minimum if nearest is not None else None,
        "waypoint": nearest,
        "yaw_gain": yaw_gain,
        "tracking_limit": limit,
    }


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("map", type=Path)
    parser.add_argument("routes", type=Path, nargs="+")
    args = parser.parse_args()
    cloud = np.load(args.map)
    print(
        json.dumps(
            {p.name: preview(json.loads(p.read_text()), cloud) for p in args.routes}, indent=2
        )
    )
