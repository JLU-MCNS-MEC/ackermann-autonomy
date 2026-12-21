"""Exercise the real controller without a live model, using recorded responses."""

import argparse
import json
import os
import runpy
import subprocess
import sys
import time
from pathlib import Path
from unittest.mock import patch

import numpy as np

BASE = Path(__file__).resolve().parent


def simulate(fault, folder, point_map):
    import realtime_drive as rt

    receive = rt.latest
    correct = rt.Localizer.correct

    def interrupted(queue, prev):
        sample = receive(queue, prev)
        if fault == "scan" and sample is not None and sample[0] >= 2.0:
            return None
        return sample

    def unmatched(self, stamp, cloud):
        if fault == "map" and stamp >= 2.0:
            # Supply a finite cloud outside the map matcher's height and distance gates.
            cloud = cloud + 20.0
        return correct(self, stamp, cloud)

    sys.argv = [
        "live_apartment.py",
        str(folder),
        "--headless",
        "--realtime",
        "--lidar-guard",
        "--route-supervised",
        "--horizon",
        "--scan-map",
        str(point_map),
        "--request-interval-ms",
        "200",
    ]
    with patch.object(rt, "latest", interrupted), patch.object(rt.Localizer, "correct", unmatched):
        runpy.run_path(str(BASE / "live_apartment.py"), run_name="__main__")


def check(fault, folder, point_map, records):
    ipc = folder / "ipc"
    ipc.mkdir(parents=True)
    cmd = [sys.executable, __file__, fault, str(folder), str(point_map), "--child"]
    child = subprocess.Popen(cmd, stdout=subprocess.DEVNULL)
    try:
        deadline = time.monotonic() + 90
        i = 0
        while child.poll() is None:
            if time.monotonic() > deadline:
                raise TimeoutError(fault)
            time.sleep(0.01)
            if not (ipc / "request.npz").exists() or (fault == "inference" and i >= 10):
                continue
            (ipc / "request.npz").unlink()
            r = records[i % len(records)]
            (ipc / "tmp").write_text(
                json.dumps({k: r[k] for k in ["waypoints", "stop", "latency_ms", "codes", "raw"]})
            )
            os.replace(ipc / "tmp", ipc / "response.json")
            i += 1
        if child.returncode:
            raise RuntimeError(f"simulation exited {child.returncode}")
    finally:
        if child.poll() is None:
            child.kill()
            child.wait()
    report = json.loads((folder / "scene_contacts.json").read_text())
    physics = np.load(folder / "physics.npy")
    expected = "inference timeout" if fault == "inference" else "scan timeout"
    speed = np.linalg.norm(physics[-1, 3:])
    if (
        report["state"] != expected
        or report["contacts"]
        or speed >= 0.01
        or physics[:, 1].max() < 0.18
        or np.any(physics[-100:, 1])
    ):
        raise AssertionError(report)
    return {
        "fault": fault,
        "state": expected,
        "end_s": report["time_s"],
        "peak_command_mps": physics[:, 1].max(),
        "final_mps": speed,
        "contacts": report["contacts"],
    }


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("fault", choices=["map", "scan", "inference"])
    parser.add_argument("folder", type=Path)
    parser.add_argument("point_map", type=Path)
    parser.add_argument("--records", type=Path)
    parser.add_argument("--child", action="store_true", help=argparse.SUPPRESS)
    args = parser.parse_args()
    if args.child:
        simulate(args.fault, args.folder, args.point_map)
    elif args.records:
        print(
            json.dumps(
                check(
                    args.fault,
                    args.folder,
                    args.point_map,
                    list(map(json.loads, args.records.read_text().splitlines())),
                )
            )
        )
    else:
        parser.error("Provide --records from a real run")
