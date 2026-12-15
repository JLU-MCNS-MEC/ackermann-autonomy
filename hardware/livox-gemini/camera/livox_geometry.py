"""Decode full Livox scans and deskew returns using FAST-LIO2 body poses."""

import numpy as np
from scipy.spatial.transform import Rotation, Slerp


def scan_arrays(scan):
    packed = np.asarray([(p.x, p.y, p.z, p.reflectivity) for p in scan.points], dtype="<f4")
    xyz = packed[:, :3]
    valid = np.isfinite(xyz).all(axis=1) & np.any(xyz != 0, axis=1)
    offsets = np.fromiter((p.offset_time for p in scan.points), dtype=np.int64, count=len(scan.points))
    return packed[valid], int(scan.timebase) + offsets[valid]


def deskew_points(points, ticks, times, positions, quaternions, body_rotation, body_translation,
                  *, target_ns=None):
    """Return world coordinates, or LiDAR coordinates at an optional target time."""
    if len(times) < 2 or not len(ticks):
        return None
    requested = ticks if target_ns is None else np.r_[ticks, target_ns]
    first = int(np.searchsorted(times, int(requested.min()), side="right")) - 1
    last = int(np.searchsorted(times, int(requested.max()), side="left"))
    if first < 0 or last >= len(times) or first == last or np.any(np.diff(times[first:last+1]) > 250_000_000):
        return None

    segment = slice(first, last+1)
    origin = times[first]
    knots = (times[segment] - origin) * 1e-9
    samples = (requested - origin) * 1e-9
    rotations = Slerp(knots, Rotation.from_quat(quaternions[segment]))(samples)
    translations = np.column_stack([np.interp(samples, knots, positions[segment, axis]) for axis in range(3)])
    in_body = points.astype(np.float64) @ body_rotation.T + body_translation
    if target_ns is None:
        return rotations.apply(in_body) + translations
    world = rotations[:-1].apply(in_body) + translations[:-1]
    at_target = rotations[-1].inv().apply(world - translations[-1])
    return (at_target - body_translation) @ body_rotation
