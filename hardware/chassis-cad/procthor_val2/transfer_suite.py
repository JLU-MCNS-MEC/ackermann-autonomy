"""Reproducible headless simulations for the original apartment and a wider kitchen route."""

import argparse
import hashlib
import json
import os
import subprocess
import sys
import time
from pathlib import Path

import numpy as np

from transfer_report import score

BASE = Path(__file__).resolve().parent
ROUTES = {"rooms": "reference_route.json", "wide": "wide2.json"}
RESERVED = {"rooms": "rooms94.json", "wide": "long99.json"}
PLANNING_CAPS = {"rooms": 0.94, "wide": 0.99}
SEEDS = {"Nominal": None, "17": 17, "43": 43}


def run_one(root, route, label, reserve=False):
    name = route + label
    out = root / name
    (out / "ipc").mkdir(parents=True)
    run_env = os.environ.copy()
    run_env["PYTHONPATH"] = os.environ.get("INFER_PYTHONPATH", "")
    infer = [
        os.environ["INFER_PYTHON"],
        str(BASE.parent / "habitat_export/lightnav_worker.py"),
        os.environ["LIGHTNAV_SOURCE"],
        os.environ["LIGHTNAV_MODEL"],
        str(out / "ipc"),
        "--recent-frames",
        "8",
    ]
    sim = [
        sys.executable,
        "live_apartment.py",
        str(out),
        "--headless",
        "--realtime",
        "--lidar-guard",
        "--vehicle-hint",
        "--request-interval-ms",
        "200",
        "--route-supervised",
        "--horizon",
        "--scan-map",
        str(root / "map.npy"),
    ]
    if reserve:
        sim += [
            "--route",
            str(root / RESERVED[route]),
            "--curvature-cap",
            "1.09",
            "--guard-delay-ms",
            "80",
        ]
    elif route == "wide":
        sim += ["--route", str(root / ROUTES[route])]
    if SEEDS[label] is not None:
        sim += ["--stress-seed", label]
    (out / "launch.json").write_text(
        json.dumps(
            {
                "infer": infer,
                "sim": sim,
                "revision": subprocess.check_output(
                    ["git", "rev-parse", "HEAD"], cwd=BASE, text=True
                ).strip(),
            },
            indent=2,
        )
    )
    with (out / "worker.log").open("w") as log, (out / "sim.log").open("w") as simlog:
        worker = subprocess.Popen(
            infer, cwd=BASE, env=run_env, stdout=log, stderr=subprocess.STDOUT
        )
        try:
            simproc = subprocess.Popen(sim, cwd=BASE, stdout=simlog, stderr=subprocess.STDOUT)
            try:
                deadline = time.monotonic() + 800
                while simproc.poll() is None:
                    if worker.poll() is not None or time.monotonic() > deadline:
                        raise RuntimeError(f"Worker stopped or timeout, check {out}")
                    time.sleep(0.25)
                if simproc.returncode:
                    raise RuntimeError(f"Simulator failed, check {out}")
            finally:
                if simproc.poll() is None:
                    simproc.kill()
                    simproc.wait()
        finally:
            worker.terminate()
            try:
                worker.wait(timeout=10)
            except subprocess.TimeoutExpired:
                worker.kill()
                worker.wait()
    with (out / "replay.log").open("w") as log:
        subprocess.run(
            [sys.executable, "diagnose_drive.py", str(out)], cwd=BASE, stdout=log, check=True
        )


def audit(root, reserve=False):
    paths = [
        BASE / ROUTES["rooms"],
        root / "alternate.json",
        root / ROUTES["wide"],
        root / "map.npy",
    ]
    results = {}
    if reserve:
        from driver_replay import evaluate, load_config

        paths.remove(root / ROUTES["wide"])
        paths.extend(root / name for name in RESERVED.values())
    for route, filename in (RESERVED if reserve else ROUTES).items():
        target = json.loads(paths[int(route == "wide")].read_text())["goal"]
        for label, seed in ({"17": 17} if reserve else SEEDS).items():
            folder = root / (route + label)
            report = score(folder)
            if (
                report["route"] != filename
                or report["stress_seed"] != seed
                or not all(
                    report[k]
                    for k in ("vehicle_hint", "horizon", "route_supervised", "lidar_guard")
                )
            ):
                raise ValueError(f"Inconsistent experiment settings in {folder}")
            end = np.load(folder / "drive_poses.npy")[-1, :2]
            report["original_goal_error_m"] = float(np.linalg.norm(end - target))
            if report["original_goal_error_m"] > 0.10:
                report["failed"].append("original_goal")
            if report["path_m"] < 20:
                report["failed"].append("distance")
            if reserve:
                cfg = load_config()
                driver = evaluate(np.load(folder / "physics.npy")[::10, :3], cfg)
                report["memory_driver"] = driver
                plan = json.loads((root / filename).read_text())
                if (
                    plan.get("curvature_limit") != PLANNING_CAPS[route]
                    or report.get("curvature_limit") != 1.09
                    or report.get("guard_delay_ms") != 80
                    or report["max_curvature"] > 1.09 + 1e-8
                    or driver["steer_clipped"]
                    or not driver["watchdog_stopped"]
                ):
                    report["failed"].append("steering_reserve")
            results[folder.name] = report
    hashes = {f.name: hashlib.sha256(f.read_bytes()).hexdigest() for f in paths}
    return {
        "sha256": hashes,
        "passed": all(not r["failed"] for r in results.values()),
        "runs": results,
    }


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("root", type=Path)
    parser.add_argument("--audit-only", action="store_true")
    parser.add_argument(
        "--reserve",
        action="store_true",
        help="Test 0.94/0.99 planning and 1.09 tracking on both routes with seed 17",
    )
    args = parser.parse_args()
    root = args.root.resolve()
    if not args.audit_only:
        source = os.environ["LIGHTNAV_SOURCE"]
        if not all(os.environ.get(k) for k in ["LIGHTNAV_MODEL", "INFER_PYTHON"]):
            parser.error("Set LIGHTNAV_MODEL and INFER_PYTHON")
        root.mkdir(parents=True, exist_ok=True)
        if any(root.iterdir()):
            parser.error("Use an empty output directory")
        commands = [["build_route.py", source, "--alternate", root / "alternate.json"]]
        for route, filename in (RESERVED if args.reserve else {"wide": ROUTES["wide"]}).items():
            target = BASE / ROUTES["rooms"] if route == "rooms" else root / "alternate.json"
            command = [
                "build_route.py",
                source,
                "--alternate",
                root / filename,
                "--clearance-target",
                target,
            ]
            if args.reserve:
                command += ["--curvature-cap", str(PLANNING_CAPS[route]), "--envelope", "standard"]
            commands.append(command)
        commands.append(
            [
                "scan_localization.py",
                root / "map.npy",
                BASE / ROUTES["rooms"],
                root / "alternate.json",
            ]
        )
        for cmd in commands:
            subprocess.run([sys.executable, *cmd], cwd=BASE, check=True, stdout=sys.stderr)
        for route in ROUTES:
            for label in ["17"] if args.reserve else SEEDS:
                print(f"Running {route}{label}", file=sys.stderr, flush=True)
                run_one(root, route, label, args.reserve)
    report = audit(root, args.reserve)
    print(json.dumps(report, indent=2, allow_nan=False))
    sys.exit(0 if report["passed"] else 1)
