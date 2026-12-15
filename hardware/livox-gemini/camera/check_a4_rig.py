#!/usr/bin/env python3
"""Compare a static camera/LiDAR capture with the fixed-rig reference."""

import argparse
import json
from pathlib import Path

import cv2
import numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation

from calibrate_a4 import camera_board, lidar_points, rgb_capture


def image_motion(reference, current, corners):
    height, width = current.shape[:2]
    margin = 60
    lower = np.maximum(corners.min(axis=0).astype(int) - margin, 0)
    upper = np.minimum(corners.max(axis=0).astype(int) + margin, [width, height])
    mask = np.full((height, width), 255, dtype=np.uint8)
    mask[lower[1]:upper[1], lower[0]:upper[0]] = 0

    sift = cv2.SIFT_create(nfeatures=1500)
    keys_ref, descriptors_ref = sift.detectAndCompute(cv2.cvtColor(reference, cv2.COLOR_BGR2GRAY), mask)
    keys_now, descriptors_now = sift.detectAndCompute(cv2.cvtColor(current, cv2.COLOR_BGR2GRAY), mask)
    if descriptors_ref is None or descriptors_now is None or len(descriptors_now) < 2:
        return {"state": "indeterminate", "reason": "Insufficient image features."}
    neighbors = cv2.BFMatcher().knnMatch(descriptors_ref, descriptors_now, k=2)
    good = []
    for pair in neighbors:
        if len(pair) == 2 and pair[0].distance < 0.68 * pair[1].distance:
            good.append(pair[0])
    if len(good) < 25:
        return {"state": "indeterminate", "feature_matches": len(good)}

    before = np.float32([keys_ref[m.queryIdx].pt for m in good])
    after = np.float32([keys_now[m.trainIdx].pt for m in good])
    homography, inliers = cv2.findHomography(before, after, cv2.RANSAC, 2.0)
    if homography is None or inliers is None:
        return {"state": "indeterminate", "reason": "No consistent image background alignment."}
    valid = inliers.ravel() != 0
    count = int(valid.sum())
    if count < 25 or np.any(np.ptp(before[valid], axis=0) < np.array([width, height]) * 0.22):
        return {"state": "indeterminate", "background_inliers": count}

    displacement = after[valid] - before[valid]
    move = np.linalg.norm(displacement, axis=1)
    p90 = float(np.percentile(move, 90))
    return {
        "state": "stable" if p90 <= 4.0 else "moved",
        "background_inliers": count,
        "median_xy_px": np.median(displacement, axis=0).round(2).tolist(),
        "p90_displacement_px": round(p90, 2),
    }


def lidar_motion(reference, current):
    distant_reference = reference[np.linalg.norm(reference, axis=1) > 2.25]
    distant_current = current[np.linalg.norm(current, axis=1) > 2.25]
    if min(len(distant_reference), len(distant_current)) < 1500:
        return {"state": "indeterminate", "reason": "Insufficient distant background points."}

    tree = cKDTree(distant_reference)
    rng = np.random.default_rng(13)
    sample = distant_current[rng.choice(len(distant_current), min(len(distant_current), 24000), replace=False)]
    rotation, translation = np.eye(3), np.zeros(3)
    for _ in range(12):
        transformed = sample @ rotation.T + translation
        distance, neighbors = tree.query(transformed)
        threshold = np.clip(np.percentile(distance, 72), 0.022, 0.11)
        mask = distance <= threshold
        if mask.sum() < 1200:
            return {"state": "indeterminate", "reason": "Insufficient overlap of LiDAR background."}
        a, b = transformed[mask], distant_reference[neighbors[mask]]
        ca, cb = a.mean(axis=0), b.mean(axis=0)
        u, _, vt = np.linalg.svd((a - ca).T @ (b - cb))
        correction = vt.T @ np.diag([1, 1, np.linalg.det(vt.T @ u.T)]) @ u.T
        rotation = correction @ rotation
        translation = correction @ (translation - ca) + cb

    distance, _ = tree.query(sample @ rotation.T + translation)
    overlap = float(np.mean(distance < 0.055))
    angle = float(np.rad2deg(Rotation.from_matrix(rotation).magnitude()))
    shift = float(np.linalg.norm(translation) * 1000)
    state = "indeterminate" if overlap < 0.8 else "stable"
    if state == "stable" and (angle > 0.4 or shift > 25):
        state = "moved"
    return {
        "state": state,
        "background_overlap_fraction": round(overlap, 3),
        "rotation_deg": round(angle, 3),
        "translation_mm": round(shift, 1),
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("reference", type=Path)
    parser.add_argument("capture", type=Path)
    parser.add_argument("--square-mm", type=float, default=29.75)
    args = parser.parse_args()
    if args.square_mm <= 0 or not np.isfinite(args.square_mm):
        parser.error("The measured square dimension must be positive.")

    image_ref, camera_matrix, distortion = rgb_capture(args.reference)
    square = args.square_mm / 1000
    board = camera_board(args.capture, square, square)
    if (image_ref.shape != board.image.shape or not np.allclose(camera_matrix, board.camera_matrix)
            or not np.allclose(distortion, board.distortion)):
        raise SystemExit("Image dimensions or camera calibration changed.")
    image_report = image_motion(image_ref, board.image, board.corners.reshape(-1, 2))
    lidar_report = lidar_motion(lidar_points(args.reference), lidar_points(args.capture))
    print(json.dumps({"image_background": image_report, "lidar_background": lidar_report}, indent=2))


if __name__ == "__main__":
    main()
