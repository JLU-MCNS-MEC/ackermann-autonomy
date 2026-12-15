#!/usr/bin/env python3
"""Fuse native-resolution Gemini RGB-D with every valid Livox return."""

from array import array
from collections import deque
import json
import signal
import time

from builtin_interfaces.msg import Time
import cv2
from geometry_msgs.msg import TransformStamped
from livox_ros_driver2.msg import CustomMsg
from nav_msgs.msg import Odometry
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import PointCloud2
from tf2_ros import StaticTransformBroadcaster
import yaml

from live_fusion import CAMERA, FIELDS, PAIR_LIMIT_NS, LiveProjection, RgbdFeed
from livox_geometry import deskew_points, scan_arrays


BASE = "/gemini_livox/hd_dense"
FRAME = "gemini_dense_preview"
OPTICAL = "gemini_dense_preview_optical"
SCAN_WINDOW_NS = 58_000_000


def voxel_ids(xyz):
    cell = np.floor(xyz / .045).astype(np.int64) + (1 << 20)
    return (cell[:, 0] << 42) | (cell[:, 1] << 21) | cell[:, 2]


class HoleCoverage:
    def __init__(self, camera, rgb_from_livox):
        depth_to_rgb = np.eye(4)
        depth_to_rgb[:3, :3] = np.asarray(camera["depth_to_rgb_rotation_row_major"]).reshape(3, 3)
        depth_to_rgb[:3, 3] = np.asarray(camera["depth_to_rgb_translation_mm"]) / 1000
        self.depth_from_livox = np.linalg.solve(depth_to_rgb, rgb_from_livox)
        kd, kc = camera["depth_intrinsics"], camera["rgb_intrinsics"]
        self.fx, self.fy, self.cx, self.cy = (float(kd[k]) for k in ("fx","fy","cx","cy"))
        self.width, self.height = kc["width"], kc["height"]
        self.K = np.array([[kc["fx"],0.,kc["cx"]], [0.,kc["fy"],kc["cy"]], [0.,0.,1.]])
        self.distortion = np.asarray(kc["distortion_k1_k2_p1_p2_k3_k4_k5_k6"])
        self.rvec = cv2.Rodrigues(rgb_from_livox[:3,:3])[0]
        self.tvec = rgb_from_livox[:3,3].copy()

    def in_holes(self, points, valid_depth):
        transform = self.depth_from_livox
        optical = points[:,:3] @ transform[:3,:3].T + transform[:3,3]
        candidates = np.flatnonzero((optical[:,2]>.25) & (optical[:,2]<10.))
        if not len(candidates):
            return points[:0]
        a = optical[candidates]
        x = np.rint(self.fx*a[:,0]/a[:,2]+self.cx).astype(np.int32)
        y = np.rint(self.fy*a[:,1]/a[:,2]+self.cy).astype(np.int32)
        h,w = valid_depth.shape
        inside = (x>=0) & (x<w) & (y>=0) & (y<h)
        missing = ~valid_depth[y[inside],x[inside]]
        selected = points[candidates[inside][missing]]
        if not len(selected):
            return selected
        uv,_ = cv2.projectPoints(selected[:,:3].astype(np.float64),self.rvec,self.tvec,self.K,self.distortion)
        u,v = uv.reshape(-1,2).T
        return selected[(u>=0)&(u<self.width-1)&(v>=0)&(v<self.height-1)]


class DensePreview(Node):
    def __init__(self, feed):
        super().__init__("gemini_livox_native_dense_preview")
        self.feed = feed
        self.gpu = LiveProjection(feed)
        self.decoded_scans = {}
        config = CAMERA.parent / "config"
        rgb_livox = np.asarray(json.loads((config / "livox-gemini-extrinsics.json").read_text())["T_rgb_from_livox"])
        self.holes = HoleCoverage(feed.calibration, rgb_livox)
        timing = json.loads((config / "livox-gemini-timing.json").read_text())
        self.depth_offset = round(float(timing["depth_minus_livox_ms"])*1_000_000)
        sdk_rgb_ms = timing.get("sdk_rgb_minus_livox_ms", timing["rgb_minus_livox_ms"])
        self.rgb_offset = round(float(sdk_rgb_ms) * 1_000_000)
        parameters = yaml.safe_load((config / "fastlio-mid360s.yaml").read_text())
        mapping = parameters["/**"]["ros__parameters"]["mapping"]
        self.body_rotation = np.asarray(mapping["extrinsic_R"], dtype=np.float64).reshape(3,3)
        self.body_translation = np.asarray(mapping["extrinsic_T"], dtype=np.float64)
        self.scans, self.poses = deque(maxlen=16), deque(maxlen=36)
        self.pending_depth = None
        self.last_depth_ns = 0
        self.last_warning = 0.
        self.sample_stats = []
        self.last_stats = time.monotonic()
        qos = QoSProfile(depth=1)
        self.fused = self.create_publisher(PointCloud2, BASE+"/points_rgb", qos)
        self.camera_only = self.create_publisher(PointCloud2, BASE+"/camera_points", qos)
        self.lidar_only = self.create_publisher(PointCloud2, BASE+"/livox_points", qos)
        self.fill_only = self.create_publisher(PointCloud2, BASE+"/hole_fill_points", qos)
        self.create_subscription(CustomMsg, "/livox/lidar", self.scan, qos_profile_sensor_data)
        self.create_subscription(Odometry, "/Odometry", self.odometry, qos_profile_sensor_data)
        transform = TransformStamped()
        transform.header.stamp = self.get_clock().now().to_msg()
        transform.header.frame_id, transform.child_frame_id = FRAME, OPTICAL
        q = transform.transform.rotation
        q.x, q.y, q.z, q.w = .5, .5, .5, .5
        self.static_tf = StaticTransformBroadcaster(self)
        self.static_tf.sendTransform(transform)
        self.create_timer(.02, self.update)
        depth_height, depth_width = feed.depth_shape
        color_height, color_width = feed.color_shape
        self.get_logger().info(
            f"Full-density Livox with Gemini depth {depth_width}x{depth_height} and "
            f"color {color_width}x{color_height} on {self.gpu.device.name}."
        )

    def scan(self, message):
        if message.header.frame_id != "livox_frame" or not message.points:
            return
        start = int(message.timebase)
        length = max(p.offset_time for p in message.points)
        midpoint = start + length//2
        if 50_000_000 <= length <= 170_000_000 and (not self.scans or midpoint > self.scans[-1][0]):
            self.scans.append((midpoint, message))

    def odometry(self, message):
        if message.header.frame_id != "camera_init" or message.child_frame_id != "body":
            return
        stamp = message.header.stamp
        tick = stamp.sec*1_000_000_000 + stamp.nanosec
        p, q = message.pose.pose.position, message.pose.pose.orientation
        values = (p.x,p.y,p.z,q.x,q.y,q.z,q.w)
        if np.isfinite(values).all() and np.linalg.norm(values[3:]) > .9 and (
                not self.poses or tick > self.poses[-1][0]):
            self.poses.append((tick, values))

    @staticmethod
    def publish(pub, points, stamp_ns):
        s, ns = divmod(stamp_ns, 1_000_000_000)
        message = PointCloud2()
        message.header.frame_id = OPTICAL
        message.header.stamp = Time(sec=s, nanosec=ns)
        message.height, message.width = 1, len(points)
        message.fields, message.point_step, message.row_step = FIELDS, 16, points.nbytes
        message.data = array("B", points.tobytes())
        message.is_dense = True
        pub.publish(message)

    def scan_arrays(self, mid, scan):
        cached = self.decoded_scans.get(mid)
        if cached is not None:
            return cached
        packed, ticks = scan_arrays(scan)
        self.decoded_scans[mid] = (packed,ticks)
        if len(self.decoded_scans)>20:
            self.decoded_scans.pop(next(iter(self.decoded_scans)))
        return packed,ticks

    def compensated_scan(self, mid, scan, tick, times, values):
        packed, ticks = self.scan_arrays(mid,scan)
        if len(times) < 2:
            return None
        corrected = deskew_points(packed[:, :3], ticks, times, values[:, :3], values[:, 3:],
                                  self.body_rotation, self.body_translation, target_ns=tick)
        if corrected is None:
            return None
        result = packed.copy()
        result[:,:3] = corrected
        return result

    def hole_supplement(self, current, valid_depth, tick, mid, times, values):
        measurements = []
        voxels = []
        for scan_mid, scan in reversed(self.scans):
            if scan_mid>=mid:
                continue
            if mid-scan_mid>550_000_000:
                break
            aligned = self.compensated_scan(scan_mid,scan,tick,times,values)
            if aligned is None:
                continue
            candidates = self.holes.in_holes(aligned,valid_depth)
            unique, indices = np.unique(voxel_ids(candidates[:,:3]),return_index=True)
            if len(unique):
                measurements.append(candidates[indices])
                voxels.append(unique)
        if len(measurements)<2:
            return current[:0]
        ids, first, visits = np.unique(np.concatenate(voxels),return_index=True,return_counts=True)
        confirmed = (visits>=2) & ~np.isin(ids,voxel_ids(current[:,:3]))
        return np.concatenate(measurements)[first[confirmed]]

    def update(self):
        if self.feed.failed:
            raise RuntimeError(self.feed.failed)
        depths, colors = self.feed.frames()
        if not self.scans or not depths or not colors:
            return
        if self.pending_depth is None:
            self.pending_depth = next((d for d in depths if d.stamp_ns > self.last_depth_ns
                                       and time.time_ns()-d.stamp_ns < 350_000_000), None)
        d = self.pending_depth
        if d is None:
            return
        tick = d.stamp_ns-self.depth_offset
        age = time.time_ns()-tick
        if age < 320_000_000 and self.scans[-1][0] < tick:
            return
        mid, scan = min(self.scans, key=lambda x: abs(x[0]-tick))
        c = min(colors, key=lambda x: abs(x.stamp_ns-self.rgb_offset-tick))
        if abs(mid-tick)>SCAN_WINDOW_NS or abs(c.stamp_ns-self.rgb_offset-tick)>PAIR_LIMIT_NS:
            self.last_depth_ns, self.pending_depth = d.stamp_ns, None
            return

        if age < 320_000_000 and (not self.poses or self.poses[-1][0] < max(
                tick, mid + (mid-int(scan.timebase)) + 1)):
            return
        self.last_depth_ns, self.pending_depth = d.stamp_ns, None
        times = np.asarray([x[0] for x in self.poses], dtype=np.int64)
        values = np.asarray([x[1] for x in self.poses])
        packed = self.compensated_scan(mid,scan,tick,times,values)
        compensated = packed is not None
        if not compensated:
            packed,_ = self.scan_arrays(mid,scan)
            if time.monotonic()-self.last_warning>5:
                self.get_logger().warning("FAST-LIO2 poses unavailable for this full scan; displaying raw LiDAR geometry.")
                self.last_warning = time.monotonic()
        if not len(packed):
            return

        depth, rgb, scale = self.feed.decode(d,c)
        metric = depth.astype(np.float32) * scale
        valid_depth = (depth!=65535) & (metric>250) & (metric<10000)
        single = len(self.holes.in_holes(packed,valid_depth))
        supplement = (self.hole_supplement(packed,valid_depth,tick,mid,times,values)
                      if compensated else packed[:0])
        cam, lidar, _ = self.gpu.fuse(depth,rgb,scale,np.concatenate((packed,supplement)))
        raw_count = len(lidar)-len(supplement)
        if self.fused.get_subscription_count():
            self.publish(self.fused,np.concatenate((cam,lidar)),tick)
        if self.camera_only.get_subscription_count():
            self.publish(self.camera_only,self.gpu.camera_points(depth,rgb,scale),tick)
        if self.lidar_only.get_subscription_count():
            self.publish(self.lidar_only,lidar[:raw_count],tick)
        if self.fill_only.get_subscription_count():
            self.publish(self.fill_only,lidar[raw_count:],tick)
        self.sample_stats.append((len(cam),raw_count,single,len(supplement),compensated))
        elapsed = time.monotonic()-self.last_stats
        if elapsed >= 4:
            c,l,s,f,m = np.asarray(self.sample_stats).T
            self.get_logger().info(
                f"{len(m)/elapsed:.2f} fused Hz; camera {int(np.median(c))}, Livox scan {int(np.median(l))}; "
                f"one-scan holes {int(np.median(s))}, additional confirmed hole points {int(np.median(f))}; "
                f"FAST-LIO2 compensation {int(m.sum())}/{len(m)}."
            )
            self.sample_stats.clear()
            self.last_stats = time.monotonic()


def main():
    cv2.setNumThreads(1)
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    stopping = False

    def finish(_signal, _frame):
        nonlocal stopping
        stopping = True

    signal.signal(signal.SIGTERM, finish)
    signal.signal(signal.SIGINT, finish)
    feed = node = None
    try:
        feed = RgbdFeed(hd_color=True, hd_depth=True)
        node = DensePreview(feed)
        while rclpy.ok() and not stopping:
            rclpy.spin_once(node, timeout_sec=.15)
    finally:
        if node is not None:
            node.destroy_node()
        if feed is not None:
            feed.close()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
