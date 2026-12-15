#!/usr/bin/env python3
"""Calibrate the Livox-to-Gemini RGB transform from static A4 checkerboard poses."""

import argparse
from dataclasses import dataclass
import json
from pathlib import Path
import tempfile

import cv2
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation

CORNERS = (9, 6)
VOXEL_M = 0.015
BACKGROUND_MARGIN_M = 0.055
PLANE_THRESHOLD_M = 0.024


@dataclass
class CameraBoard:
    image: np.ndarray
    camera_matrix: np.ndarray
    distortion: np.ndarray
    corners: np.ndarray
    normal: np.ndarray
    offset: float
    range_m: float
    reprojection_px: float


@dataclass
class Scene:
    name: str
    camera: CameraBoard
    lidar_points: np.ndarray
    lidar_normal: np.ndarray
    lidar_offset: float


def normal_away_from_sensor(normal, center):
    return normal if normal @ center > 0 else -normal


def capture_metadata(folder):
    path = folder / "rgb-capture.json"
    if not path.is_file():
        path = folder / "depth-capture.json"
    return json.loads(path.read_text())


def rgb_capture(folder):
    metadata = capture_metadata(folder)
    calibration = json.loads((folder / "gemini-factory-calibration.json").read_text())
    rgb = calibration["rgb_intrinsics"]
    width, height = metadata["color_width"], metadata["color_height"]
    if (width, height) != (rgb["width"], rgb["height"]) or calibration["mirrored"]:
        raise ValueError("RGB capture does not match the factory intrinsics.")

    color = np.fromfile(folder / "color-native.bin", dtype=np.uint8)
    if metadata["color_format"] == 5:
        image = cv2.imdecode(color, cv2.IMREAD_COLOR)
    elif metadata["color_format"] == 0:
        image = cv2.cvtColor(color.reshape(height, width, 2), cv2.COLOR_YUV2BGR_YUY2)
    else:
        raise ValueError("Unsupported RGB frame format.")
    if image is None or image.shape[:2] != (height, width):
        raise ValueError("RGB image decoding failed.")

    matrix = np.array([[rgb["fx"], 0, rgb["cx"]], [0, rgb["fy"], rgb["cy"]], [0, 0, 1]])
    distortion = np.array(rgb["distortion_k1_k2_p1_p2_k3_k4_k5_k6"], dtype=np.float64)
    return image, matrix, distortion


def camera_board(folder, square_x_m, square_y_m):
    return image_board(*rgb_capture(folder), square_x_m, square_y_m)


def image_board(image, matrix, distortion, square_x_m, square_y_m, *, fast_motion=False):
    gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
    if fast_motion:
        small = cv2.resize(gray, None, fx=.25, fy=.25, interpolation=cv2.INTER_AREA)
        found, corners = cv2.findChessboardCornersSB(small, CORNERS, flags=cv2.CALIB_CB_NORMALIZE_IMAGE)
        if not found:
            raise ValueError("Motion frame lacks a complete checkerboard.")
        corners = cv2.cornerSubPix(gray, (corners + .5) * 4 - .5, (7, 7), (-1, -1),
                                   (cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_MAX_ITER, 30, .001))
    else:
        found, corners = cv2.findChessboardCornersSB(
            gray, CORNERS, flags=cv2.CALIB_CB_NORMALIZE_IMAGE | cv2.CALIB_CB_EXHAUSTIVE,
        )
    if not found:
        found, corners = cv2.findChessboardCorners(gray, CORNERS, flags=0)
        if found:
            corners = cv2.cornerSubPix(gray, corners, (5, 5), (-1, -1),
                                       (cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_MAX_ITER, 40, .001))
    if not found:
        raise ValueError("The 9 x 6 inner corners were not detected in the RGB frame.")

    rows, columns = np.indices((CORNERS[1], CORNERS[0]), dtype=np.float64)
    x = (columns.ravel() - columns.mean()) * square_x_m
    y = (rows.ravel() - rows.mean()) * square_y_m
    target = np.column_stack((x, y, np.zeros_like(x)))
    found, rvec, translation = cv2.solvePnP(target, corners, matrix, distortion)
    if not found or translation[2, 0] <= 0:
        raise ValueError("The checkerboard did not yield a valid camera pose.")
    rotation, _ = cv2.Rodrigues(rvec)
    center = translation.ravel()
    normal = normal_away_from_sensor(rotation[:, 2], center)
    projected, _ = cv2.projectPoints(target, rvec, translation, matrix, distortion)
    rms = float(np.sqrt(np.mean(np.sum((projected - corners) ** 2, axis=2))))
    if not np.isfinite(rms) or rms > 1.5:
        raise ValueError(f"The checkerboard pose is inconsistent with the image ({rms:.2f} px RMS).")
    return CameraBoard(image, matrix, distortion, corners, normal, float(normal @ center),
                       float(np.linalg.norm(center)), rms)


def voxel_points(points):
    keys = np.floor(points / VOXEL_M).astype(np.int32)
    _, indices = np.unique(keys, axis=0, return_index=True)
    return np.asarray(points[indices], dtype=np.float64)


def lidar_points(folder, half_window_s=0.0):
    with np.load(folder / "livox-raw.npz") as capture:
        points = capture["xyz"]
        if half_window_s:
            metadata = capture_metadata(folder)
            rgb_host_ns = int(metadata["host_receive_us"]) * 1000
            point_times_ns = capture["stamp_ns"][capture["scan_index"]]
            points = points[np.abs(point_times_ns - rgb_host_ns) <= half_window_s * 1e9]
    ranges = np.linalg.norm(points, axis=1)
    return voxel_points(points[(ranges >= 0.35) & (ranges <= 5.0)])


def read_background(session):
    baseline = session / "background" / "livox-raw.npz"
    if not baseline.is_file():
        return None
    points = lidar_points(baseline.parent)
    if len(points) < 80:
        raise ValueError("The empty-scene LiDAR capture contains too few points.")
    return cKDTree(points)


def dominant_plane(points, rng):
    subset = points if len(points) <= 12000 else points[rng.choice(len(points), 12000, replace=False)]
    triples = subset[rng.integers(0, len(subset), (480, 3))]
    normals = np.cross(triples[:, 1] - triples[:, 0], triples[:, 2] - triples[:, 0])
    lengths = np.linalg.norm(normals, axis=1)
    valid = lengths > 1e-5
    normals = normals[valid] / lengths[valid, None]
    offsets = np.einsum("ij,ij->i", triples[valid, 0], normals)
    if len(normals) == 0:
        raise ValueError("LiDAR points do not define a plane.")
    best = (0, 0)
    for begin in range(0, len(normals), 32):
        end = begin + 32
        distance = subset @ normals[begin:end].T - offsets[begin:end]
        counts = np.count_nonzero(np.abs(distance) <= PLANE_THRESHOLD_M, axis=0)
        index = int(np.argmax(counts))
        best = max(best, (int(counts[index]), begin + index))
    _, index = best
    return np.abs(points @ normals[index] - offsets[index]) <= PLANE_THRESHOLD_M


def refine_plane(points):
    centroid = points.mean(axis=0)
    _, _, vt = np.linalg.svd(points - centroid, full_matrices=False)
    normal = normal_away_from_sensor(vt[2], centroid)
    return normal, float(normal @ centroid), (points - centroid) @ vt[:2].T


def find_lidar_board(folder, camera_range, background, roi, half_window_s=0.0, seed_plane=None):
    points = lidar_points(folder, half_window_s)
    ranges = np.linalg.norm(points, axis=1)
    points = points[np.abs(ranges - camera_range) <= 0.85]
    if roi is not None:
        limits = np.asarray(roi).reshape(3, 2)
        points = points[((points >= limits[:, 0]) & (points <= limits[:, 1])).all(axis=1)]
    if background is not None:
        distance, _ = background.query(points, distance_upper_bound=BACKGROUND_MARGIN_M)
        points = points[np.isinf(distance)]
    if seed_plane is not None:
        normal, offset = seed_plane
        points = points[np.abs(points @ normal - offset) < 0.06]

    rng = np.random.default_rng(42)
    for _ in range(5):
        if len(points) < 80:
            break
        mask = dominant_plane(points, rng)
        board = points[mask]
        if len(board) < 80:
            break
        normal, offset, coordinates = refine_plane(board)
        low, high = np.percentile(coordinates, [5, 95], axis=0)
        short, long = sorted(high - low)
        if short >= 0.11 and long >= 0.2 and long <= 1.15:
            return board, normal, offset
        points = points[~mask]
    raise ValueError("Could not isolate the LiDAR board plane. Check the shared view and clear background, or provide a LiDAR ROI.")


def load_scene(folder, square_x_m, square_y_m, background, roi, half_window_s=0.0):
    camera = camera_board(folder, square_x_m, square_y_m)
    saved_roi = folder / "lidar-board-roi.json"
    if roi is None and saved_roi.is_file():
        bounds = np.asarray(json.loads(saved_roi.read_text()), dtype=np.float64)
        if bounds.shape != (6,) or not np.isfinite(bounds).all() or np.any(bounds[::2] >= bounds[1::2]):
            raise ValueError(f"Invalid LiDAR board ROI in {saved_roi}.")
        roi = bounds
    points, normal, offset = find_lidar_board(folder, camera.range_m, background, roi)
    if half_window_s:
        points, normal, offset = find_lidar_board(
            folder, camera.range_m, background, roi, half_window_s, (normal, offset),
        )
    return Scene(folder.name, camera, points, normal, offset)


def fit_transform(scenes):
    camera_normals = np.stack([scene.camera.normal for scene in scenes])
    lidar_normals = np.stack([scene.lidar_normal for scene in scenes])
    singular = np.linalg.svd(camera_normals, compute_uv=False)
    if singular[-1] / singular[0] < 0.11:
        raise ValueError("The board poses need more tilt in both horizontal and vertical directions.")

    u, _, vt = np.linalg.svd(lidar_normals.T @ camera_normals)
    handedness = np.linalg.det(vt.T @ u.T)
    rotation = vt.T @ np.diag([1, 1, handedness]) @ u.T
    offsets = np.array([scene.camera.offset - scene.lidar_offset for scene in scenes])
    translation = np.linalg.lstsq(camera_normals, offsets, rcond=None)[0]
    rng = np.random.default_rng(23)
    samples = [
        scene.lidar_points[rng.choice(len(scene.lidar_points), 400, replace=len(scene.lidar_points) < 400)]
        for scene in scenes
    ]

    def residual(parameters):
        r = Rotation.from_rotvec(parameters[:3]).as_matrix()
        t = parameters[3:]
        return np.concatenate([
            (points @ r.T + t) @ scene.camera.normal - scene.camera.offset
            for points, scene in zip(samples, scenes)
        ])

    initial = np.r_[Rotation.from_matrix(rotation).as_rotvec(), translation]
    fit = least_squares(residual, initial, loss="soft_l1", f_scale=0.015)
    if not fit.success or not np.isfinite(fit.x).all():
        raise ValueError("The external calibration did not converge.")
    return Rotation.from_rotvec(fit.x[:3]).as_matrix(), fit.x[3:]


def score(scene, rotation, translation):
    world_points = scene.lidar_points @ rotation.T + translation
    errors = np.abs(world_points @ scene.camera.normal - scene.camera.offset)
    normal_angle = np.arccos(np.clip((rotation @ scene.lidar_normal) @ scene.camera.normal, -1, 1))
    return {
        "name": scene.name,
        "board_points": len(errors),
        "image_reprojection_rms_px": round(scene.camera.reprojection_px, 3),
        "plane_median_mm": round(float(np.median(errors) * 1000), 2),
        "plane_p90_mm": round(float(np.percentile(errors, 90) * 1000), 2),
        "plane_normal_error_deg": round(float(np.rad2deg(normal_angle)), 3),
    }


def save_overlay(scene, rotation, translation, output):
    camera = scene.camera
    image = camera.image.copy()
    cv2.drawChessboardCorners(image, CORNERS, camera.corners, True)
    points = scene.lidar_points @ rotation.T + translation
    points = points[points[:, 2] > 0]
    if len(points):
        screen, _ = cv2.projectPoints(points, np.zeros(3), np.zeros(3), camera.camera_matrix, camera.distortion)
        height, width = image.shape[:2]
        screen = screen.reshape(-1, 2)
        screen = screen[(screen[:, 0] >= 0) & (screen[:, 0] < width) &
                        (screen[:, 1] >= 0) & (screen[:, 1] < height)]
        for x, y in screen.astype(int):
            cv2.circle(image, (int(x), int(y)), 1, (40, 90, 255), -1)
    if not cv2.imwrite(str(output), image):
        raise OSError(f"Could not save {output}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("mode", choices=("inspect", "solve"))
    parser.add_argument("session", type=Path)
    parser.add_argument("--scene", help="Name of the capture folder to inspect.")
    parser.add_argument("--square-x-mm", type=float, default=25.0)
    parser.add_argument("--square-y-mm", type=float, default=25.0)
    parser.add_argument("--rgb-window-half-s", type=float, default=0.0,
                        help="Use LiDAR points within this many seconds of the paired RGB capture. Zero uses the entire scan sequence.")
    parser.add_argument("--roi", type=float, nargs=6, metavar=("XMIN", "XMAX", "YMIN", "YMAX", "ZMIN", "ZMAX"))
    parser.add_argument("--validation", nargs="+", help="Hold out these scenes. Default: the last two by name.")
    args = parser.parse_args()

    if not args.session.is_dir():
        parser.error("The calibration session does not exist.")
    if not np.isfinite(args.rgb_window_half_s) or args.rgb_window_half_s < 0:
        parser.error("The RGB matching window must be nonnegative.")
    if not np.isfinite([args.square_x_mm, args.square_y_mm]).all() or min(args.square_x_mm, args.square_y_mm) <= 0:
        parser.error("The measured square dimensions must be positive.")
    if args.roi and (not np.isfinite(args.roi).all() or any(lo >= hi for lo, hi in zip(args.roi[::2], args.roi[1::2]))):
        parser.error("Each ROI minimum must be smaller than its maximum.")
    background = read_background(args.session)
    if background is None and args.roi is None:
        parser.error("Capture the empty scene first, or provide a LiDAR ROI.")
    settings = (args.square_x_mm / 1000, args.square_y_mm / 1000, background,
                args.roi, args.rgb_window_half_s)

    if args.mode == "inspect":
        if not args.scene or Path(args.scene).name != args.scene:
            parser.error("Specify a scene folder name with --scene.")
        folder = args.session / args.scene
        scene = load_scene(folder, *settings)
        image = scene.camera.image.copy()
        cv2.drawChessboardCorners(image, CORNERS, scene.camera.corners, True)
        if not cv2.imwrite(str(folder / "checkerboard-detected.png"), image):
            raise OSError("Could not save the detected checkerboard image.")
        print(json.dumps({
            "scene": scene.name, "inner_corners": len(scene.camera.corners),
            "rgb_reprojection_rms_px": round(scene.camera.reprojection_px, 3),
            "lidar_board_points": len(scene.lidar_points),
        }, indent=2))
        return

    folders = sorted(folder for folder in args.session.iterdir()
                     if folder.is_dir() and folder.name != "background" and not folder.name.startswith(".")
                     and (folder / "color-native.bin").is_file())
    if len(folders) < 5:
        parser.error("Collect at least three fitting poses and two independent validation poses.")
    validation_names = set(args.validation or [folder.name for folder in folders[-2:]])
    names = {folder.name for folder in folders}
    if not validation_names <= names or len(validation_names) < 2 or len(names - validation_names) < 3:
        parser.error("Use at least three fitting poses and two existing validation poses.")
    scenes = [load_scene(folder, *settings) for folder in folders]
    training = [s for s in scenes if s.name not in validation_names]
    validation = [s for s in scenes if s.name in validation_names]

    rotation, translation = fit_transform(training)
    transform = np.eye(4)
    transform[:3, :3], transform[:3, 3] = rotation, translation
    validation_scores = [score(s, rotation, translation) for s in validation]
    passed = all(s["plane_median_mm"] <= 35 and s["plane_p90_mm"] <= 70 for s in validation_scores)
    report = {
        "transform_convention": "p_rgb_m = R_rgb_from_livox @ p_livox_m + t_rgb_from_livox_m",
        "T_rgb_from_livox": transform.tolist(),
        "square_mm": [args.square_x_mm, args.square_y_mm],
        "lidar_window_half_s_from_paired_rgb": args.rgb_window_half_s,
        "state": "validation_passed" if passed else "candidate_only",
        "fitting": [score(s, rotation, translation) for s in training],
        "validation": validation_scores,
    }
    output = Path(tempfile.mkdtemp(prefix="result-", dir=args.session))
    (output / "lidar-to-rgb.json").write_text(json.dumps(report, indent=2) + "\n")
    for scene in validation:
        save_overlay(scene, rotation, translation, output / f"{scene.name}-projection.png")
    print(json.dumps({"output": str(output), **report}, indent=2))
    if not passed:
        raise SystemExit("Held-out board plane residuals are too large. Treat this result as a candidate.")


if __name__ == "__main__":
    try:
        main()
    except (ValueError, OSError) as error:
        raise SystemExit(str(error)) from error
