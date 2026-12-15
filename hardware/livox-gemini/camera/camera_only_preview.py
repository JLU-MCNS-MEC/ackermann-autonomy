#!/usr/bin/env python3
"""Interactive Gemini Pro preview based on RGB and depth only."""

import argparse
from array import array
import json
import time

import cv2
import numpy as np
import rclpy
from builtin_interfaces.msg import Time
from geometry_msgs.msg import TransformStamped
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image, PointCloud2
from tf2_ros import StaticTransformBroadcaster

from live_fusion import CAMERA, FIELDS, PAIR_LIMIT_NS, LiveProjection, RgbdFeed

FRAME = "gemini_camera_preview"
OPTICAL_FRAME = "gemini_camera_preview_optical"


class CameraPreview(Node):
    def __init__(self, feed):
        super().__init__("gemini_camera_preview")
        self.feed = feed
        self.gpu = LiveProjection(feed, use_livox=False)
        transform = TransformStamped()
        transform.header.stamp = self.get_clock().now().to_msg()
        transform.header.frame_id = FRAME
        transform.child_frame_id = OPTICAL_FRAME
        q = transform.transform.rotation
        q.x, q.y, q.z, q.w = .5, .5, .5, .5
        self.static_tf = StaticTransformBroadcaster(self)
        self.static_tf.sendTransform(transform)
        timing = json.loads((CAMERA.parent / "config/livox-gemini-timing.json").read_text())
        sdk_rgb_ms = timing.get("sdk_rgb_minus_livox_ms", timing["rgb_minus_livox_ms"])
        self.rgb_relative_ns = round((sdk_rgb_ms - timing["depth_minus_livox_ms"]) * 1e6)
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE)
        self.cloud = self.create_publisher(PointCloud2, "/gemini_camera/points_rgb", qos)
        self.color = self.create_publisher(Image, "/gemini_camera/rgb", qos)
        self.depth = self.create_publisher(Image, "/gemini_camera/depth_preview", qos)
        self.last_depth = 0
        self.published = 0
        self.started = time.monotonic()
        self.create_timer(1 / 30, self.update)

    @staticmethod
    def image(pixels, stamp):
        message = Image()
        message.header.stamp = stamp
        message.header.frame_id = OPTICAL_FRAME
        message.height, message.width = pixels.shape[:2]
        message.encoding = "rgb8"
        message.step = message.width * 3
        message.data = array("B", pixels.tobytes())
        return message

    def update(self):
        if self.feed.failed:
            raise RuntimeError(self.feed.failed)
        depth_frames, color_frames = self.feed.frames()
        if not depth_frames or not color_frames:
            return
        depth_frame = depth_frames[-1]
        if depth_frame.stamp_ns <= self.last_depth or time.time_ns() - depth_frame.stamp_ns > 500_000_000:
            return
        target = depth_frame.stamp_ns + self.rgb_relative_ns
        if not self.feed.hd_depth and color_frames[-1].stamp_ns < target:
            return
        color_frame = min(color_frames, key=lambda frame: abs(frame.stamp_ns - target))
        if abs(color_frame.stamp_ns - target) > PAIR_LIMIT_NS:
            return

        depth, rgb, scale = self.feed.decode(depth_frame, color_frame)
        secs, nanos = divmod(depth_frame.stamp_ns, 1_000_000_000)
        stamp = Time(sec=secs, nanosec=nanos)
        self.last_depth = depth_frame.stamp_ns
        if self.color.get_subscription_count():
            self.color.publish(self.image(cv2.rotate(rgb, cv2.ROTATE_180), stamp))
        if self.depth.get_subscription_count():
            meters = depth * np.float32(scale / 1000)
            valid = (meters > .25) & (meters < 6.)
            level = np.rint((meters - .25).clip(0, 5.75) * (255 / 5.75)).astype(np.uint8)
            colors = cv2.cvtColor(cv2.applyColorMap(level, cv2.COLORMAP_TURBO), cv2.COLOR_BGR2RGB)
            colors[~valid] = 0
            self.depth.publish(self.image(cv2.rotate(colors, cv2.ROTATE_180), stamp))
        if self.cloud.get_subscription_count():
            points = self.gpu.camera_points(depth, rgb, scale)
            message = PointCloud2()
            message.header.stamp = stamp
            message.header.frame_id = OPTICAL_FRAME
            message.height, message.width = 1, len(points)
            message.fields = FIELDS
            message.point_step, message.row_step = 16, points.nbytes
            message.data = array("B", points.tobytes(order="C"))
            message.is_dense = True
            self.cloud.publish(message)
            self.published += 1
            if self.published in (1, 90):
                elapsed = time.monotonic() - self.started
                self.get_logger().info(f"Gemini RGB-D on {self.gpu.device.name}: {len(points)} camera points, "
                                       f"{self.published / elapsed:.1f} clouds/s since startup.")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--hd-color", action="store_true")
    parser.add_argument("--hd-depth", action="store_true")
    args = parser.parse_args()
    cv2.setNumThreads(1)
    rclpy.init()
    feed = node = None
    try:
        feed = RgbdFeed(hd_color=args.hd_color, hd_depth=args.hd_depth)
        node = CameraPreview(feed)
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if feed is not None:
            feed.close()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
