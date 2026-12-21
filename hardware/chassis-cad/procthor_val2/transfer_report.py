"""Score completed simulation logs and retain failed attempts in the report."""

import argparse
import json
from pathlib import Path

import numpy as np

from inference_report import summarize


def score(folder):
    result = json.loads((folder / "scene_contacts.json").read_text())
    p = np.load(folder / "physics.npy")
    t = np.loadtxt(
        folder / "drive_telemetry.csv", delimiter=",", skiprows=1, usecols=[0, 3, 4, 6, 7]
    )
    loc = np.loadtxt(folder / "localization.csv", delimiter=",", skiprows=1)
    rounds = list(map(json.loads, (folder / "rounds.jsonl").read_text().splitlines()))
    replay = folder / "replay.log"
    if min(len(t), len(loc), len(p)) < 2 or not all(np.isfinite(a).all() for a in (p, t, loc)):
        raise ValueError("Invalid or incomplete run")
    result.update(
        path_m=np.linalg.norm(np.diff(t[:, 1:3], axis=0), axis=1).sum(),
        final_speed_mps=t[-1, 3],
        max_accel_50ms=np.max(abs(t[:, 4])),
        max_accel_2ms=np.max(abs(np.diff(np.linalg.norm(p[:, 3:], axis=1)))) / 0.002,
        max_curvature=np.max(abs(p[:, 2])),
        max_speed_cmd=np.max(p[:, 1]),
        position_p95_m=np.percentile(loc[:, 5], 95),
        position_max_m=np.max(loc[:, 5]),
        model_fraction=np.mean(loc[:, 6]),
        inference=summarize(rounds) if len(rounds) > 1 else None,
        replay=replay.read_text().strip() if replay.exists() else "",
    )
    expected = f"physics steps {len(p)} max qpos error 0.0 contacts 0"
    gates = {
        "arrived": result["state"] == "goal reached"
        and result["error_m"] <= 0.10
        and t[-1, 3] < 0.01,
        "contact_free": not result["contacts"],
        "position": result["localization"] == "icp"
        and result["position_p95_m"] <= 0.05
        and result["position_max_m"] <= 0.10,
        "model": result["model_fraction"] >= 0.10,
        "commands": result["max_curvature"] <= 1 / (0.435 / np.tan(np.deg2rad(39)) + 0.225) + 1e-8
        and p[:, 1].min() >= 0
        and result["max_speed_cmd"] <= 0.25,
        "smooth": result["max_accel_50ms"] <= 0.60,
        "realtime": result["wall_s"] <= 1.05 * result["time_s"],
        "replay": result["replay"] == expected,
    }
    result["failed"] = [key for key, value in gates.items() if not value]
    return result


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("runs", type=Path, nargs="+")
    args = parser.parse_args()
    if len({d.name for d in args.runs}) != len(args.runs):
        parser.error("Use distinct run names")
    print(json.dumps({d.name: score(d) for d in args.runs}, indent=2, allow_nan=False))
