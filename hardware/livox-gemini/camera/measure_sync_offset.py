#!/usr/bin/env python3
"""Estimate effective RGB-versus-Livox lag from a moving A4 board."""

import argparse
import csv
import json
from pathlib import Path

import cv2
import numpy as np
from scipy.ndimage import median_filter

from calibrate_a4 import image_board, rgb_capture

WORKSPACE = Path(__file__).resolve().parents[1]


def read_motion_frames(folder, factory, square):
    stream = json.loads((folder / "rgb-stream.json").read_text())
    width, height = stream["width"], stream["height"]
    live_feed = stream.get("timestamp_source") == "ColorFeed.host_receive_ns"
    if live_feed:
        rgb = stream["rgb_intrinsics"]
        if (width, height) != (rgb["width"], rgb["height"]):
            raise ValueError("Recorded RGB calibration and image dimensions disagree.")
        matrix = np.array([[rgb["fx"], 0, rgb["cx"]], [0, rgb["fy"], rgb["cy"]], [0, 0, 1.]])
        distortion = np.array(rgb["distortion_k1_k2_p1_p2_k3_k4_k5_k6"])
    else:
        _, matrix, distortion = rgb_capture(factory)
    with (folder / "rgb-timestamps.csv").open() as file:
        frames = list(csv.DictReader(file))

    poses = []
    for frame in frames if live_feed else frames[::2]:
        if not frame["frame_file"]:
            raise ValueError("Record RGB frames using capture_sync.sh with --motion.")
        image_path = folder / frame["frame_file"]
        if image_path.suffix == ".jpg":
            image = cv2.imread(str(image_path), cv2.IMREAD_COLOR)
        else:
            raw = np.fromfile(image_path, dtype=np.uint8).reshape(height, width, 2)
            image = cv2.cvtColor(raw, cv2.COLOR_YUV2BGR_YUY2)
        if image is None or image.shape[:2] != (height, width):
            continue
        try:
            board = image_board(image, matrix, distortion, square[0], square[1],
                                fast_motion=live_feed and width >= 1920)
        except ValueError:
            continue
        if live_feed:
            timestamp_ns = int(frame["host_receive_ns"])
        else:
            timestamp_ns = 1000 * (int(frame["global_us"]) or int(frame["sdk_host_us"]))
        uv = cv2.undistortPoints(board.corners, matrix, distortion).reshape(-1, 2)
        poses.append((timestamp_ns, board.normal, board.offset, uv))
    if len(poses) < 30:
        raise ValueError("The checkerboard must be visible in at least 30 recorded samples.")
    return poses


def board_trajectory(poses, folder, transform, patch_half_fraction=.32, minimum_bin_points=8):
    lower = np.stack([uv.min(axis=0) for _, _, _, uv in poses])
    upper = np.stack([uv.max(axis=0) for _, _, _, uv in poses])
    lo = np.percentile(lower, 90, axis=0)
    hi = np.percentile(upper, 10, axis=0)
    if (hi - lo).min() < 0.025:
        raise ValueError("Keep the moving board centered; the frames lack a common visible patch.")
    center = (hi + lo) / 2
    half_width = (hi - lo) * patch_half_fraction
    ray = np.r_[center, 1.0]
    normals = np.stack([normal for _, normal, _, _ in poses])
    mean_normal = normals.mean(axis=0)
    mean_normal /= np.linalg.norm(mean_normal)
    angle_p90 = np.degrees(np.arccos(np.percentile(np.clip(normals @ mean_normal, -1, 1), 10)))
    if angle_p90 > 12:
        raise ValueError("Keep the board facing the same direction as it moves forward and back.")
    rgb_depth = np.array([offset / (norm @ ray) for _, norm, offset, _ in poses])
    rgb_ns = np.array([stamp for stamp, _, _, _ in poses], dtype=np.int64)

    with np.load(folder / "timed-livox-points.npz") as recording:
        xyz = recording["xyz"] @ transform[:3, :3].T + transform[:3, 3]
        stamps_ns = recording["stamp_ns"]
    ahead = xyz[:, 2] > 0.3
    xyz, stamps_ns = xyz[ahead], stamps_ns[ahead]
    uv = xyz[:, :2] / xyz[:, 2, None]
    forward_depth = (xyz @ mean_normal) / (ray @ mean_normal)
    inside = (np.abs(uv - center) < half_width).all(axis=1)
    inside &= (forward_depth >= rgb_depth.min() - 0.12) & (forward_depth <= rgb_depth.max() + 0.12)
    forward_depth, stamps_ns = forward_depth[inside], stamps_ns[inside]
    if len(stamps_ns) < 500:
        raise ValueError("Too few LiDAR returns from the common checkerboard patch.")

    order = np.argsort(stamps_ns)
    stamp = stamps_ns[order]
    depth = forward_depth[order]
    bins = (stamp - stamp[0]) // 30_000_000
    splits = np.r_[0, np.flatnonzero(np.diff(bins)) + 1, len(bins)]
    lidar_time, lidar_depth = [], []
    for lo, hi in zip(splits[:-1], splits[1:]):
        if hi - lo >= minimum_bin_points:
            lidar_time.append(int(stamp[lo + (hi - lo) // 2]))
            lidar_depth.append(float(np.median(depth[lo:hi])))
    epoch = rgb_ns[0]
    return (rgb_ns - epoch) / 1e9, rgb_depth, (np.asarray(lidar_time) - epoch) / 1e9, np.asarray(lidar_depth)


def estimate_lag(rgb_t, rgb_z, lidar_t, lidar_z):
    if len(lidar_t) < 65 or (np.percentile(rgb_z, 95) - np.percentile(rgb_z, 5)) < .12:
        raise ValueError("Use sustained forward and return motion with at least 20 cm of travel.")
    if np.percentile(np.diff(rgb_t), 95) > .18:
        raise ValueError("The detected RGB board trajectory has too many long gaps.")

    maximum = .24
    deltas = np.linspace(-maximum, maximum, 241)
    smooth_lidar = median_filter(lidar_z, size=5, mode="nearest")
    speed = np.gradient(smooth_lidar, lidar_t)
    eligible = (lidar_t >= rgb_t[0] + maximum) & (lidar_t <= rgb_t[-1] - maximum)
    moving = eligible & (np.abs(speed) > .09)
    if (moving & (speed > 0)).sum() < 15 or (moving & (speed < 0)).sum() < 15:
        raise ValueError("Make at least two smooth passes in each direction.")

    def estimate(mask):
        source = lidar_t[mask]
        depth = smooth_lidar[mask]
        errors = []
        for delta in deltas:
            rgb_interpolated = np.interp(source + delta, rgb_t, rgb_z)
            difference = depth - rgb_interpolated
            centered = difference - np.median(difference)
            errors.append(np.sqrt(np.mean(np.minimum(np.abs(centered), .09) ** 2)))
        index = int(np.argmin(errors))
        return float(deltas[index]), float(errors[index])

    delta, residual = estimate(moving)
    first = moving & (lidar_t <= np.median(lidar_t[moving]))
    second = moving & ~first
    halves = [estimate(mask)[0] for mask in (first,second)]
    spread = abs(halves[0] - halves[1])
    accepted = abs(delta) < maximum - .01 and spread <= .036 and residual <= .030
    return {
        "state": "repeatable" if accepted else "unstable",
        "convention": "match an event at t_livox against t_rgb = t_livox + lag",
        "rgb_minus_livox_event_time_ms": round(1000*delta, 1),
        "first_half_lag_ms": round(1000*halves[0], 1),
        "second_half_lag_ms": round(1000*halves[1], 1),
        "depth_residual_rms_mm": round(1000*residual, 1),
        "matched_motion_samples": int(moving.sum()),
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("recording", type=Path)
    args = parser.parse_args()
    cv2.setNumThreads(1)
    geometry = args.recording / "extrinsics.json"
    rgb_reference = None
    if not geometry.is_file():
        geometry = WORKSPACE / "config/livox-gemini-extrinsics.json"
        reference = Path((WORKSPACE / "camera/latest-a4-result.txt").read_text().strip())
        rgb_reference = reference.parent.parent / "pose-01"
    config = json.loads(geometry.read_text())
    square = np.asarray(config["square_mm"]) / 1000
    poses = read_motion_frames(args.recording, rgb_reference, square)
    result = estimate_lag(*board_trajectory(poses, args.recording, np.array(config["T_rgb_from_livox"])))
    text = json.dumps(result, indent=2) + "\n"
    (args.recording / "measured-time-offset.json").write_text(text)
    print(text, end="")
    if result["state"] != "repeatable":
        raise SystemExit("The offset estimate did not repeat across motion segments; validate another recording.")


if __name__ == "__main__":
    main()
