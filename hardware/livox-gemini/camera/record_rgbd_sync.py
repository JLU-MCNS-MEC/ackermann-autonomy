#!/usr/bin/env python3
"""Record the production RGB-D profile and its exposure and reception timestamps."""

import argparse
import csv
import json
import os
from pathlib import Path
import struct
import subprocess
import time

HEADER = struct.Struct("<IIfIQQQQ")


def record(binary, directory, seconds, warmup):
    sdk = Path(__file__).resolve().parent / "sdk/v1.10.37/lib"
    env = os.environ.copy()
    env["LD_LIBRARY_PATH"] = str(sdk) + (":" + env["LD_LIBRARY_PATH"] if env.get("LD_LIBRARY_PATH") else "")
    process = subprocess.Popen([str(binary), "--stream-timed"], stdout=subprocess.PIPE, env=env)
    try:
        stream = process.stdout
        calibration = json.loads(stream.readline(4096))
        (directory / "camera-calibration.json").write_text(json.dumps(calibration) + "\n")
        rgb = calibration["rgb_intrinsics"]
        depth = calibration["depth_intrinsics"]
        expected_depth = depth["width"] * depth["height"] * 2
        start = time.monotonic() + warmup
        deadline = start + seconds
        count = 0
        with (directory / "rgb-timestamps.csv").open("x", newline="") as log:
            rows = csv.writer(log)
            rows.writerow(["index", "device_us", "sdk_host_us", "global_us", "dequeue_host_us",
                           "dequeue_steady_us", "frame_file", "depth_device_us", "depth_host_us",
                           "depth_scale_mm", "depth_file"])
            while time.monotonic() < deadline:
                packet = stream.read(HEADER.size)
                if len(packet) != HEADER.size:
                    raise EOFError("Gemini RGB-D stream ended.")
                depth_len, rgb_len, scale, kind, dep_device, rgb_device, dep_host, rgb_host = HEADER.unpack(packet)
                if depth_len != expected_depth or not (0 < rgb_len <= 8_000_000 and 0 < scale <= 100):
                    raise ValueError("Unexpected RGB-D frame layout.")
                raw_depth = stream.read(depth_len)
                raw_color = stream.read(rgb_len)
                if len(raw_depth) != depth_len or len(raw_color) != rgb_len:
                    raise EOFError("Incomplete RGB-D frame.")
                if time.monotonic() < start:
                    continue
                suffix = ".jpg" if kind == 5 else ".yuyv"
                color_name, depth_name = f"rgb-{count}{suffix}", f"depth-{count}.u16"
                if kind not in (0, 5) or not (dep_host and rgb_host):
                    raise ValueError("Missing camera timestamps or unsupported color format.")
                (directory / color_name).write_bytes(raw_color)
                (directory / depth_name).write_bytes(raw_depth)
                rows.writerow([count, rgb_device, rgb_host, 0, time.time_ns() // 1000,
                               time.monotonic_ns() // 1000, color_name, dep_device, dep_host,
                               scale, depth_name])
                count += 1
        if count < 15:
            raise ValueError("Too few RGB-D pairs.")
        (directory / "rgb-stream.json").write_text(json.dumps({
            "width": rgb["width"], "height": rgb["height"], "frame_count": count,
            "timestamp_source": "sdk_host_receive_clock", "sdk_frame_sync": False,
        }) + "\n")
        print(f"Recorded {count} timestamped RGB-D pairs.", flush=True)
    finally:
        process.terminate()
        try:
            process.wait(timeout=3)
        except subprocess.TimeoutExpired:
            process.kill()
            process.wait()
        process.stdout.close()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("binary", type=Path)
    parser.add_argument("directory", type=Path)
    parser.add_argument("seconds", type=float)
    parser.add_argument("--warmup", type=float, default=1.0)
    args = parser.parse_args()
    record(args.binary, args.directory, args.seconds, args.warmup)
