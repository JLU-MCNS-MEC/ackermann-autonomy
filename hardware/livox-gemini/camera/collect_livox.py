import json
import math
import sys
import time
from array import array
from pathlib import Path

import numpy as np
import rclpy
from livox_ros_driver2.msg import CustomMsg
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu

directory = Path(sys.argv[1])
duration = float(sys.argv[2]) if len(sys.argv) > 2 else 10.0
directory.mkdir(parents=True, exist_ok=True)
scans = []
angular_rates = []
stamp_ns = []
frame_ids = set()

def on_lidar(message):
    frame_ids.add(message.header.frame_id)
    stamp = message.header.stamp
    stamp_ns.append(stamp.sec * 10**9 + stamp.nanosec)
    points = array("f", (coordinate for point in message.points[::3] for coordinate in (point.x, point.y, point.z)))
    xyz = np.frombuffer(points, dtype=np.float32).reshape(-1, 3)
    ranges = np.linalg.norm(xyz, axis=1)
    if not scans:
        print("Receiving Livox scans.", flush=True)
    scans.append(xyz[(ranges > 0.32) & (ranges < 18.0) & np.isfinite(ranges)])

def on_imu(message):
    w = message.angular_velocity
    angular_rates.append(math.sqrt(w.x * w.x + w.y * w.y + w.z * w.z))

rclpy.init()
node = rclpy.create_node("gemini_livox_calibration_collection")
node.create_subscription(CustomMsg, "/livox/lidar", on_lidar, qos_profile_sensor_data)
node.create_subscription(Imu, "/livox/imu", on_imu, qos_profile_sensor_data)
deadline = time.monotonic() + duration
while time.monotonic() < deadline:
    rclpy.spin_once(node, timeout_sec=0.15)
node.destroy_node()
rclpy.shutdown()

if len(scans) < 10 or not angular_rates or len(frame_ids) != 1:
    raise SystemExit(f"Insufficient LiDAR scans or IMU data: {len(scans)} scans, {len(angular_rates)} IMU messages, {frame_ids!r}")
points = np.concatenate(scans)
index = np.repeat(np.arange(len(scans), dtype=np.int32), [len(scan) for scan in scans])
np.savez_compressed(directory / "livox-raw.npz", xyz=points, scan_index=index, stamp_ns=np.array(stamp_ns, dtype=np.int64))
metadata = {
    "frame": frame_ids.pop(),
    "scan_count": len(scans),
    "points": len(points),
    "angular_speed_median_rad_s": float(np.median(angular_rates)),
    "angular_speed_p95_rad_s": float(np.percentile(angular_rates, 95)),
    "scan_stamp_range_ns": [int(min(stamp_ns)), int(max(stamp_ns))],
}
(directory / "lidar-capture.json").write_text(json.dumps(metadata, indent=2) + "\n")
print(json.dumps(metadata, indent=2))
