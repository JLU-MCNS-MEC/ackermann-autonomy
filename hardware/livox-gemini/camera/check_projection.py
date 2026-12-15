import json
import math
import sys
from pathlib import Path

import numpy as np

def read_scene(folder):
    camera = json.loads((folder / "gemini-factory-calibration.json").read_text())["depth_intrinsics"]
    info = json.loads((folder / "depth-capture.json").read_text())
    w, h = info["width"], info["height"]
    image = np.fromfile(folder / "depth-native.u16", dtype="<u2").reshape(h, w).astype(np.float32) * info["scale_mm"] / 1000
    clouds = []
    for name in ("lidar-fit.xyz.f32", "lidar-validation.xyz.f32"):
        cloud = np.fromfile(folder / name, dtype="<f4").reshape(-1, 3)
        rng = np.random.default_rng(2026)
        if len(cloud) > 8500:
            cloud = cloud[rng.choice(len(cloud), 8500, replace=False)]
        clouds.append(cloud)
    candidates = []
    lines = (folder / "extrinsic-probe.log").read_text().splitlines()
    for index, line in enumerate(lines):
        if line.startswith("Candidate "):
            candidates.append(np.array([[float(item) for item in row.split()] for row in lines[index + 1:index + 5]]))
    return (camera, image, *clouds), candidates

def stats(scene, pose, validation=False):
    k, depth, fitting, held_out = scene
    h, w = depth.shape
    cloud = held_out if validation else fitting
    local = (cloud - pose[:3, 3]) @ pose[:3, :3]
    local = local[(local[:, 2] > 0.45) & (local[:, 2] < 4.6)]
    z = local[:, 2]
    u = np.rint(k["fx"] * local[:, 0] / z + k["cx"]).astype(np.int32)
    v = np.rint(k["fy"] * local[:, 1] / z + k["cy"]).astype(np.int32)
    frame = (u >= 0) & (u < w) & (v >= 0) & (v < h)
    z, u, v = z[frame], u[frame], v[frame]
    pixel = v * w + u
    nearest = np.lexsort((z, pixel))
    z, u, v, pixel = z[nearest], u[nearest], v[nearest], pixel[nearest]
    take = np.r_[True, pixel[1:] != pixel[:-1]] if len(pixel) else np.zeros(0, dtype=bool)
    z, u, v = z[take], u[take], v[take]
    measured = depth[v, u]
    valid = (measured >= 0.45) & (measured < 4.6)
    residuals = np.abs(measured[valid] - z[valid])
    if not len(residuals):
        return {"score": 0.0, "sample_count": 0}
    tile_count = len(np.unique((v[valid] * 6 // h) * 8 + u[valid] * 8 // w))
    tight = float((residuals < 0.06).mean())
    wide = float((residuals < 0.12).mean())
    support = min(len(residuals) / 180, 1)
    coverage = min(tile_count / 28, 1)
    return {
        "score": (0.55 * tight + 0.45 * wide) * support * (0.55 + 0.45 * coverage),
        "sample_count": len(residuals), "tile_count": tile_count, "within_6cm": tight, "within_12cm": wide,
        "median_error_m": float(np.median(residuals))
    }

def scores(scenes, pose, validation=False):
    result = [stats(scene, pose, validation) for scene in scenes]
    values = [metrics["score"] for metrics in result]
    return float(0.6 * min(values) + 0.4 * np.mean(values)), result

def rotation(axis, angle):
    bases = np.eye(3)
    x, y, z = bases[axis]
    skew = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
    return np.eye(3) + math.sin(angle) * skew + (1 - math.cos(angle)) * (skew @ skew)

folders = [Path(value) for value in sys.argv[1:]]
scenes, seeds = [], []
for folder in folders:
    scene, candidates = read_scene(folder)
    scenes.append(scene)
    seeds.extend(candidates)

results = []
for seed in seeds:
    current = seed.copy()
    best = scores(scenes, current)[0]
    for degrees, displacement in ((4, 0.08), (2, 0.04), (1, 0.02), (0.5, 0.01)):
        for _ in range(3):
            for coordinate in range(6):
                proposal = current.copy()
                for direction in (-1, 1):
                    update = current.copy()
                    if coordinate < 3:
                        update[:3, :3] = rotation(coordinate, math.radians(direction * degrees)) @ update[:3, :3]
                    else:
                        update[coordinate-3, 3] += direction * displacement
                    if np.linalg.norm(update[:3, 3]) > 0.70:
                        continue
                    score = scores(scenes, update)[0]
                    if score > best:
                        proposal = update
                        best = score
                current = proposal
    held_out_score, validation = scores(scenes, current, validation=True)
    results.append({"training_score": best, "validation_score": held_out_score,
                    "validation": validation, "depth_to_livox_candidate": current.tolist()})
results.sort(key=lambda result: result["validation_score"], reverse=True)
if not results:
    raise SystemExit("No geometric candidates found for cross-check.")
(folders[-1] / "cross-scene-calibration-diagnostic.json").write_text(json.dumps(results, indent=2) + "\n")
for candidate in results[:4]:
    position = np.array(candidate["depth_to_livox_candidate"])[:3, 3]
    print(f"Shared candidate score={candidate['validation_score']:.3f}, translation={position.round(3)} m")
    for index, metrics in enumerate(candidate["validation"], 1):
        print(f"  Scene {index}: {metrics}")
