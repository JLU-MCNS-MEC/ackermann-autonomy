#!/usr/bin/env python3
"""Measure camera color and depth timing against the same moving LiDAR target."""

import argparse
import csv
import json
from pathlib import Path

import cv2
import numpy as np

from measure_sync_offset import WORKSPACE, board_trajectory, estimate_lag, read_motion_frames


def depth_trajectory(folder, poses, reference_time):
    calibration = json.loads((folder / "camera-calibration.json").read_text())
    intrinsics = calibration["depth_intrinsics"]
    if calibration["mirrored"] or np.any(intrinsics["distortion_k1_k2_p1_p2_k3_k4_k5_k6"]):
        raise ValueError("Depth timing measurement requires the calibrated, rectified profile.")
    rotation = np.array(calibration["depth_to_rgb_rotation_row_major"]).reshape(3, 3)
    translation = np.array(calibration["depth_to_rgb_translation_mm"]) / 1000
    low = np.percentile(np.stack([uv.min(axis=0) for _, _, _, uv in poses]), 90, axis=0)
    high = np.percentile(np.stack([uv.max(axis=0) for _, _, _, uv in poses]), 10, axis=0)
    center, radius = (high + low) / 2, (high - low) * .32
    ray = np.r_[center, 1.]
    normals = np.stack([normal for _, normal, _, _ in poses])
    normal = normals.mean(axis=0)
    normal /= np.linalg.norm(normal)
    board_depths = [offset / (norm @ ray) for _, norm, offset, _ in poses]
    min_range, max_range = min(board_depths) - .12, max(board_depths) + .12
    height, width = intrinsics["height"], intrinsics["width"]
    dv, du = np.indices((height, width), dtype=np.float32)
    directions = np.stack(((du - intrinsics["cx"]) / intrinsics["fx"],
                           (dv - intrinsics["cy"]) / intrinsics["fy"],
                           np.ones_like(du)), axis=-1)
    directions = directions @ rotation.astype(np.float32).T
    low_z = directions * min_range + translation
    high_z = directions * max_range + translation
    low_uv = low_z[..., :2] / low_z[..., 2, None]
    high_uv = high_z[..., :2] / high_z[..., 2, None]
    valid_pixels = (np.minimum(low_uv, high_uv) <= center + radius).all(axis=-1)
    valid_pixels &= (np.maximum(low_uv, high_uv) >= center - radius).all(axis=-1)
    directions = directions[valid_pixels]
    if len(directions) < 40:
        raise ValueError("The board covers too few depth pixels.")
    ends = directions @ normal / (ray @ normal)
    intercept = (translation @ normal) / (ray @ normal)

    with (folder / "rgb-timestamps.csv").open() as log:
        frames = list(csv.DictReader(log))
    ticks, ranges = [], []
    for frame in frames:
        depth = np.fromfile(folder / frame["depth_file"], dtype="<u2").reshape(height, width)
        meters = depth[valid_pixels].astype(np.float32) * (float(frame["depth_scale_mm"]) / 1000)
        points = directions * meters[:, None] + translation
        uv = points[:, :2] / np.maximum(points[:, 2, None], .001)
        apparent = meters * ends + intercept
        patch = (np.abs(uv - center) < radius).all(axis=-1)
        patch &= (apparent >= min_range) & (apparent <= max_range) & (meters > 0)
        if np.count_nonzero(patch) < 40:
            continue
        value = apparent[patch]
        middle = np.median(value)
        in_plane = value[np.abs(value - middle) <= .04]
        if len(in_plane) < max(40, len(value) / 2):
            continue
        ticks.append((1000 * int(frame["depth_host_us"]) - reference_time) / 1e9)
        ranges.append(np.median(in_plane))
    if len(ticks) < 45:
        raise ValueError("Too few good depth frames on the checkerboard.")
    return np.asarray(ticks), np.asarray(ranges)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", type=Path)
    args = parser.parse_args()
    cv2.setNumThreads(1)
    geometry = json.loads((WORKSPACE / "config/livox-gemini-extrinsics.json").read_text())
    reference = Path((WORKSPACE / "camera/latest-a4-result.txt").read_text().strip())
    square = np.asarray(geometry["square_mm"]) / 1000
    poses = read_motion_frames(args.folder, reference.parent.parent / "pose-01", square)
    rgb_t, rgb_z, lidar_t, lidar_z = board_trajectory(
        poses, args.folder, np.array(geometry["T_rgb_from_livox"]),
        patch_half_fraction=.40, minimum_bin_points=4,
    )
    rgb = estimate_lag(rgb_t, rgb_z, lidar_t, lidar_z)
    print("RGB timing", json.dumps(rgb), flush=True)
    depth_t, depth_z = depth_trajectory(args.folder, poses, poses[0][0])
    depth = estimate_lag(depth_t, depth_z, lidar_t, lidar_z)
    print("Depth timing", json.dumps(depth), flush=True)
    result = {
        "state": "validated" if rgb["state"] == depth["state"] == "repeatable" else "unstable",
        "convention": "t_livox = t_camera_host_receive - camera_minus_livox_ms",
        "rgb_minus_livox_ms": rgb["rgb_minus_livox_event_time_ms"],
        "depth_minus_livox_ms": depth["rgb_minus_livox_event_time_ms"],
        "rgb": rgb,
        "depth": depth,
        "rgb_board_frames": len(rgb_t),
        "depth_board_frames": len(depth_t),
        "lidar_board_samples": len(lidar_t),
    }
    (args.folder / "measured-rgbd-time-offset.json").write_text(json.dumps(result, indent=2) + "\n")
    if result["state"] != "validated":
        raise SystemExit("One or more offsets did not repeat across the motion segments.")


if __name__ == "__main__":
    main()
