import json
import sys
from pathlib import Path

import numpy as np

directory = Path(sys.argv[1])
metadata = json.loads((directory / "depth-capture.json").read_text())
intrinsics = json.loads((directory / "gemini-factory-calibration.json").read_text())["depth_intrinsics"]
width, height = metadata["width"], metadata["height"]
if (intrinsics["width"], intrinsics["height"]) != (width, height):
    raise SystemExit("Depth and intrinsic resolutions differ.")
if np.any(intrinsics["distortion_k1_k2_p1_p2_k3_k4_k5_k6"]):
    raise SystemExit("Depth rays require distortion correction.")

raw = np.fromfile(directory / "depth-native.u16", dtype="<u2").reshape(height, width)
rows, columns = np.indices(raw.shape)
z = raw.astype(np.float32) * metadata["scale_mm"] / 1000.0
valid = (z >= 0.45) & (z <= 4.5)
camera = np.array([
    (columns - intrinsics["cx"]) * z / intrinsics["fx"],
    (rows - intrinsics["cy"]) * z / intrinsics["fy"],
    z,
], dtype="<f4")
camera[:, valid].T.tofile(directory / "camera.xyz.f32")

lidar = np.load(directory / "livox-raw.npz")
points = lidar["xyz"]
offset_seconds = (lidar["stamp_ns"] - metadata["host_receive_us"] * 1000) / 1e9
offset_at_point = offset_seconds[lidar["scan_index"]]
ranges = np.linalg.norm(points, axis=1)
windows = {
    "lidar-fit.xyz.f32": (-0.7, 3.0),
    "lidar-validation.xyz.f32": (5.0, 12.0),
}
for filename, (start, end) in windows.items():
    valid_lidar = (offset_at_point >= start) & (offset_at_point <= end) & (ranges < 5.4)
    if not valid_lidar.any():
        raise SystemExit(f"LiDAR timestamp window {start} to {end} seconds is empty.")
    points[valid_lidar].astype("<f4").tofile(directory / filename)
    print(f"{filename}: {valid_lidar.sum()} samples from {start} to {end} s relative to the depth receive time")
print(f"Camera: {valid.sum()} depth rays in registration range")
