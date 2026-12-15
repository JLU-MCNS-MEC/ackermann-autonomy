#!/usr/bin/env python3
"""Expose valid Livox returns to RViz in their original LiDAR frame."""

from array import array
import signal

from livox_ros_driver2.msg import CustomMsg
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import PointCloud2, PointField


FIELDS = [PointField(name=name, offset=i * 4, datatype=PointField.FLOAT32, count=1)
          for i, name in enumerate(("x", "y", "z", "intensity"))]


class LivoxView(Node):
    def __init__(self):
        super().__init__("livox_dense_view_source")
        self.output = self.create_publisher(PointCloud2, "/livox/raw_dense_view", QoSProfile(depth=1))
        self.create_subscription(CustomMsg, "/livox/lidar", self.on_scan, qos_profile_sensor_data)

    def on_scan(self, scan):
        if not scan.points or not self.output.get_subscription_count():
            return
        points = np.array([(p.x, p.y, p.z, p.reflectivity) for p in scan.points], dtype="<f4")
        xyz = points[:, :3]
        valid = np.isfinite(xyz).all(axis=1) & np.any(xyz != 0, axis=1)
        points = points[valid]
        message = PointCloud2()
        message.header = scan.header
        message.height, message.width = 1, len(points)
        message.fields, message.point_step = FIELDS, 16
        message.row_step = points.nbytes
        message.data = array("B", points.tobytes())
        message.is_dense = True
        self.output.publish(message)


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    stopping = False

    def finish(_signal, _frame):
        nonlocal stopping
        stopping = True

    signal.signal(signal.SIGTERM, finish)
    signal.signal(signal.SIGINT, finish)
    node = LivoxView()
    try:
        while rclpy.ok() and not stopping:
            rclpy.spin_once(node, timeout_sec=.15)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
