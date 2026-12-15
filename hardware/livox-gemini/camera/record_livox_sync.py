#!/usr/bin/env python3
"""Capture Livox ROS timing without changing the mapper or driver."""

import argparse
import time
from pathlib import Path

from livox_ros_driver2.msg import CustomMsg
import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path)
    parser.add_argument("seconds", type=float)
    parser.add_argument("--motion", action="store_true")
    parser.add_argument("--full-scan", action="store_true")
    args = parser.parse_args()
    if not 3 <= args.seconds <= 30:
        parser.error("Capture duration must be between 3 and 30 seconds.")
    args.directory.mkdir(parents=True, exist_ok=True)
    scans = []
    clouds = []
    point_stamps = []

    def arrived(message):
        receive = time.time_ns()
        if not message.points or message.header.frame_id != "livox_frame":
            return
        stamp = message.header.stamp
        header_ns = stamp.sec * 10**9 + stamp.nanosec
        base = int(message.timebase)
        points = message.points
        tail_ns = base + max(int(point.offset_time) for point in points)
        scans.append((header_ns, base, tail_ns, receive, len(points)))
        if args.motion:
            sample = points if args.full_scan else points[::3]
            coordinates = np.array([(p.x, p.y, p.z) for p in sample], dtype=np.float32)
            stamps = base + np.fromiter((p.offset_time for p in sample), dtype=np.int64, count=len(sample))
            useful = np.isfinite(coordinates).all(axis=1)
            useful &= (np.linalg.norm(coordinates, axis=1) >= .35) & (np.linalg.norm(coordinates, axis=1) <= 4.5)
            clouds.append(coordinates[useful])
            point_stamps.append(stamps[useful])

    rclpy.init()
    node = rclpy.create_node("livox_rgb_sync_recorder")
    node.create_subscription(CustomMsg, "/livox/lidar", arrived, qos_profile_sensor_data)
    try:
        deadline = time.monotonic() + args.seconds
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.15)
    finally:
        node.destroy_node()
        rclpy.shutdown()

    if len(scans) < 15:
        raise SystemExit(f"Received only {len(scans)} LiDAR frames.")
    np.savetxt(args.directory / "lidar-timestamps.csv", np.asarray(scans, dtype=np.int64),
               fmt="%d", delimiter=",", comments="",
               header="header_ns,timebase_ns,last_point_ns,host_callback_ns,point_count")
    if args.motion:
        np.savez_compressed(args.directory / "timed-livox-points.npz",
                            xyz=np.concatenate(clouds), stamp_ns=np.concatenate(point_stamps))


if __name__ == "__main__":
    main()
