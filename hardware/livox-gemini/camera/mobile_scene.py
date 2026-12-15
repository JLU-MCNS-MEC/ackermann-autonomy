#!/usr/bin/env python3
"""Continuously construct a colored scene using Livox scans, synchronized RGB and FAST-LIO2."""

import argparse
from array import array
from concurrent.futures import ThreadPoolExecutor
from copy import copy
from bisect import bisect_left
from collections import deque
from datetime import datetime
import json
from pathlib import Path
import signal
import threading
import time

import cv2
from mobile_cloud import Cloud, unpack
from livox_ros_driver2.msg import CustomMsg
from nav_msgs.msg import Odometry
import numpy as np
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import CompressedImage, Image, PointCloud2, PointField
from std_msgs.msg import Empty, String, UInt32MultiArray
from visualization_msgs.msg import MarkerArray
import yaml

from livox_geometry import deskew_points
from mobile_tsdf import Volume
from rgb_livox import LidarProjection, RGB_TOPIC, RGB_QUEUE_DEPTH
from save_live_scene import write_floor_plan, write_ply, write_viewer

CAMERA = Path(__file__).resolve().parent
WORLD = "camera_init"
ROOT = Path.home() / "Documents" / "三维场景"


def stamp_ns(msg):
    stamp = msg.header.stamp
    return stamp.sec * 1_000_000_000 + stamp.nanosec


def rigid(rotation, translation):
    pose = np.eye(4)
    pose[:3, :3], pose[:3, 3] = rotation, translation
    return pose


class RgbInbox(Node):
    """Receive JPEGs even while the mapper is decoding scans or saving a map."""

    def __init__(self):
        super().__init__("gemini_mobile_rgb")
        self.images = deque(maxlen=90)
        self.decoders = ThreadPoolExecutor(max_workers=2, thread_name_prefix="jpeg")
        self.decoded = {}
        self.lock = threading.Lock()
        self.received = 0
        self.create_subscription(CompressedImage, RGB_TOPIC, self.receive, RGB_QUEUE_DEPTH)
        self.worker = SingleThreadedExecutor()
        self.worker.add_node(self)
        self.thread = threading.Thread(target=self.worker.spin, name="receive-rgb")
        self.thread.start()

    def receive(self, msg):
        with self.lock:
            if self.images and stamp_ns(msg) <= stamp_ns(self.images[-1]):
                return
            self.images.append(msg)
            self.received += 1
            # Decode in parallel with odometry. Bound both pending jobs and full RGB frames.
            if len(self.decoded) >= 12:
                self.decoded.pop(next(iter(self.decoded)))
            if sum(not job.done() for job in self.decoded.values()) < 4:
                self.decoded[stamp_ns(msg)] = self.decoders.submit(self.decode, msg)

    @staticmethod
    def decode(msg):
        image = cv2.imdecode(np.frombuffer(msg.data, np.uint8), cv2.IMREAD_COLOR)
        return None if image is None else image[:, :, ::-1]

    def rgb(self, msg):
        with self.lock:
            job = self.decoded.get(stamp_ns(msg))
        if job is None:
            return self.decode(msg)
        return job.result()

    def snapshot(self):
        with self.lock:
            return tuple(self.images), self.received

    def close(self):
        self.worker.shutdown()
        self.thread.join()
        self.decoders.shutdown(cancel_futures=True)
        self.destroy_node()


class Mapper(Node):
    def __init__(self, root, interval):
        super().__init__("gemini_livox_mobile_scene")
        self.root, self.interval = root, interval
        self.directory = None
        self.texture_images = ()
        self.rgb_stats_start = time.monotonic()
        self.last_rgb_count = self.last_scan_count = 0
        self.rgb_matches = []
        self.texture_pending = deque(maxlen=12)
        self.texture_records = []
        self.texture_calibration = None
        self.projector = None
        self.last_texture_ns = 0
        self.volume = Volume(voxel=.02)
        self.camera_tiles = Cloud("gemini_surface", .02, .006)
        self.lidar_tiles = Cloud("livox", .01, .0105)
        self.poses, self.frames, self.scans = deque(maxlen=75), deque(maxlen=5), deque(maxlen=12)
        self.intrinsics, self.body_from_depth = None, None
        self.last_pose = None
        self.last_rgb = None
        self.last_camera_ns = self.last_lidar_ns = 0
        self.frames_total = self.scans_total = self.lidar_returns = 0
        self.motion_distance, self.rotation_distance = 0., 0.
        self.saved_version = (0, 0)
        self.last_checkpoint = time.monotonic()
        self.last_publish = 0.
        self.viewer_counts = {}
        self.replay_requested = False
        self.history = ThreadPoolExecutor(max_workers=1, thread_name_prefix="map-colour")
        self.history_job = None
        self.history_views = self.last_history_ns = 0
        self.history_ms = []
        self.last_history_pose = None
        self.max_wait = np.zeros(2)
        self.sent_bytes = 0
        self.live_fields = [PointField(name=name, offset=i*4, datatype=PointField.FLOAT32, count=1)
                            for i, name in enumerate(("x", "y", "z", "rgb"))]
        self.live_pub = self.create_publisher(PointCloud2, "/gemini_livox/mobile_live",
                         QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.scan_age = []
        self.writer = ThreadPoolExecutor(max_workers=1, thread_name_prefix="map-save")
        self.saving = None
        self.tracking_reset = False
        config = CAMERA.parent / "config"
        extrinsics = json.loads((config / "livox-gemini-extrinsics.json").read_text())
        if extrinsics.get("state") != "validation_passed":
            raise ValueError("Gemini and Livox extrinsics must be validated.")
        params = yaml.safe_load((config / "fastlio-mid360s.yaml").read_text())
        lidar = params["/**"]["ros__parameters"]["mapping"]
        self.body_rotation = np.asarray(lidar["extrinsic_R"]).reshape(3, 3)
        self.body_translation = np.asarray(lidar["extrinsic_T"])
        self.body_from_rgb = (rigid(self.body_rotation, self.body_translation)
                              @ np.linalg.inv(np.asarray(extrinsics["T_rgb_from_livox"])))
        qos = QoSProfile(depth=2, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, "/gemini_livox/mapping/livox_range_calibration", self.calibrate, qos)
        mapping_qos = QoSProfile(depth=2, reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(Image, "/gemini_livox/mapping/livox_range_rgb", lambda msg: self.frames.append(msg), mapping_qos)
        self.create_subscription(Odometry, "/Odometry", self.odometry, qos_profile_sensor_data)
        self.create_subscription(CustomMsg, "/livox/lidar", self.receive_lidar, qos_profile_sensor_data, raw=True)
        self.map_layers = (
            (self.camera_tiles, self.create_publisher(MarkerArray, "/gemini_livox/mobile_tiles", 8)),
            (self.lidar_tiles, self.create_publisher(UInt32MultiArray, "/gemini_livox/mobile_map_updates", 12)),
        )
        self.get_logger().info(f"Waiting for synchronized Gemini and FAST-LIO2 data. GPU: {self.volume.device.name}.")
        self.create_subscription(Empty, "/gemini_livox/mobile_resend", self.request_map, 1)
        self.rgb_inbox = RgbInbox()

    def request_map(self, _msg):
        self.replay_requested = True

    def calibrate(self, msg):
        data = json.loads(msg.data)
        if data.get("range_source") != "livox":
            raise ValueError("Mapping requires Livox range measurements.")
        kd, kc = data["depth_intrinsics"], data["rgb_intrinsics"]
        self.projector = LidarProjection(kc)
        self.rgb_k = np.array([kc["fx"], kc["fy"], kc["cx"], kc["cy"],
                               *kc["distortion_k1_k2_p1_p2_k3_k4_k5_k6"]], dtype=np.float64)
        self.texture_calibration = {"depth": kd, "rgb": kc}
        self.color_size = (kc["width"], kc["height"])
        if data["mirrored"] or np.any(kd["distortion_k1_k2_p1_p2_k3_k4_k5_k6"]):
            raise ValueError("Expected the original rectified depth camera profile.")
        self.intrinsics = np.array([kd[k] for k in ("fx", "fy", "cx", "cy")], dtype=np.float64)
        self.camera_shape = (kd["height"], kd["width"])
        self.body_from_depth = self.body_from_rgb @ rigid(
            np.asarray(data["depth_to_rgb_rotation_row_major"]).reshape(3, 3),
            np.asarray(data["depth_to_rgb_translation_mm"]) / 1000,
        )

    def odometry(self, msg):
        if msg.header.frame_id != WORLD or msg.child_frame_id != "body":
            return
        stamp, p, q = stamp_ns(msg), msg.pose.pose.position, msg.pose.pose.orientation
        xyz = np.array([p.x, p.y, p.z])
        quaternion = np.array([q.x, q.y, q.z, q.w])
        if not np.isfinite(xyz).all() or not np.isfinite(quaternion).all() or np.linalg.norm(quaternion) < .9:
            return
        rotation = Rotation.from_quat(quaternion)
        if self.poses:
            previous, last_xyz, last_rotation = self.poses[-1]
            if stamp <= previous:
                return
            if (self.frames_total or self.scans_total) and stamp - previous < 500_000_000:
                if np.linalg.norm(xyz - last_xyz) > 1.0 or (last_rotation.inv() * rotation).magnitude() > .8:
                    self.tracking_reset = True
                    return
        self.poses.append((stamp, xyz, rotation))

    def pose_at(self, stamp):
        if not self.poses:
            return None
        index = bisect_left(self.poses, stamp, key=lambda item: item[0])
        if index == len(self.poses):
            return None
        later, xyz2, r2 = self.poses[index]
        if later == stamp:
            return rigid(r2.as_matrix(), xyz2)
        if not index:
            return None
        earlier, xyz1, r1 = self.poses[index-1]
        if later - earlier > 250_000_000:
            return None
        alpha = (stamp - earlier) / (later - earlier)
        rotation = r1 * Rotation.from_rotvec((r1.inv() * r2).as_rotvec() * alpha)
        return rigid(rotation.as_matrix(), (1-alpha)*xyz1 + alpha*xyz2)

    def take(self, messages):
        while messages and self.poses:
            message = messages[0]
            stamp = stamp_ns(message)
            if stamp > self.poses[-1][0]:
                return
            messages.popleft()
            pose = self.pose_at(stamp)
            if pose is not None:
                yield message, stamp, pose

    def reproject(self, geometry, inverse, k, frame, depth):
        started = time.monotonic()
        rgb = self.rgb_inbox.rgb(frame)
        if rgb is None:
            return None, 0.
        return geometry.recolour(inverse, k, rgb, depth), 1000*(time.monotonic()-started)

    def finish_history(self, wait=False):
        if self.history_job is None or (not wait and not self.history_job.done()):
            return
        try:
            result, ms = self.history_job.result()
            if result is not None:
                self.lidar_tiles.apply(result)
                self.history_views += 1
                self.history_ms.append(ms)
        except Exception as error:
            self.get_logger().error(f"History projection failed: {error}")
        finally:
            self.history_job = None

    def schedule_history(self, stamp, camera_pose, packet):
        # No backlog of stale RGB views. The Livox packet is rectified to the
        # colour exposure time and already motion compensated by live_fusion.
        if self.history_job is not None or not self.scans_total:
            return
        elapsed = stamp - self.last_history_ns
        if elapsed < 130_000_000:
            return
        if self.last_history_pose is not None and elapsed < 900_000_000:
            old = self.last_history_pose
            if (np.linalg.norm(camera_pose[:3, 3]-old[:3, 3]) < .025 and
                    np.linalg.norm(camera_pose[:3, :3]-old[:3, :3]) < .045):
                return
        frame = next((f for f in reversed(self.texture_images) if stamp_ns(f)==stamp), None)
        if frame is None:
            return
        depth = np.ascontiguousarray(packet[..., :2]).view("<u2").reshape(self.camera_shape)
        self.history_job = self.history.submit(self.reproject, self.lidar_tiles.snapshot(),
                                               np.linalg.inv(camera_pose), self.rgb_k, frame, depth)
        self.last_history_ns = stamp
        self.last_history_pose = camera_pose

    def integrate_camera(self, message, stamp, body_pose):
        if self.intrinsics is None or stamp <= self.last_camera_ns:
            return
        if (message.height, message.width, message.encoding, message.step) != (
                *self.camera_shape, "8UC6", self.camera_shape[1]*6):
            return
        packet = np.frombuffer(message.data, dtype="u1").reshape(*self.camera_shape, 6)
        self.schedule_history(stamp, body_pose @ self.body_from_rgb, packet)
        pose = body_pose @ self.body_from_depth
        shift, angle = 0., 0.
        if self.last_pose is not None:
            shift = float(np.linalg.norm(pose[:3, 3] - self.last_pose[:3, 3]))
            angle = Rotation.from_matrix(self.last_pose[:3, :3].T @ pose[:3, :3]).magnitude()
            if self.frames_total >= 3 and shift < .045 and angle < .055:
                return
        depth = np.ascontiguousarray(packet[..., :2]).view("<u2").reshape(self.camera_shape)
        rgba = np.ascontiguousarray(packet[..., 2:])
        if not self.volume.integrate(depth, rgba, self.intrinsics, pose):
            return
        self.last_camera_ns, self.last_pose = stamp, pose
        self.frames_total += 1
        self.texture_pending.append((stamp, pose, depth))
        self.last_rgb = rgba[..., :3].copy()
        self.motion_distance += shift
        self.rotation_distance += angle
        xyz, good = self.volume.project(depth, self.intrinsics, pose, 2)
        sampled = rgba[::2, ::2][good]
        visible = sampled[:, 3] != 0
        self.camera_tiles.add(xyz[visible], sampled[visible, :3])
        if self.frames_total == 1:
            self.get_logger().info("Building the first colored surface in camera_init.")
        elif self.frames_total % 20 == 0:
            self.get_logger().info(f"Integrated {self.frames_total} colored LiDAR keyframes, "
                                   f"{self.scans_total} LiDAR scans, {self.motion_distance:.2f} m of keyframe travel.")

    def ensure_scene_directory(self):
        if self.directory is None:
            stamp = datetime.now().astimezone().strftime("%Y%m%d-%H%M%S-%f")
            self.directory = self.root / ("移动场景-" + stamp)
            self.directory.mkdir(parents=True, exist_ok=False)
        return self.directory

    def record_texture_frames(self):
        if not self.texture_images or not self.poses:
            return
        latest_pose = self.poses[-1][0]
        while self.texture_pending:
            depth_ns, depth_pose, depth = self.texture_pending[0]
            color = min(self.texture_images, key=lambda msg: abs(stamp_ns(msg) - depth_ns))
            color_ns = stamp_ns(color)
            if abs(color_ns - depth_ns) > 25_000_000 or color_ns <= self.last_texture_ns:
                if latest_pose - depth_ns <= 500_000_000:
                    return
                self.texture_pending.popleft()
                continue
            if latest_pose < color_ns:
                return
            self.texture_pending.popleft()
            color_pose = self.pose_at(color_ns)
            if color_pose is None:
                continue
            folder = self.ensure_scene_directory() / "Keyframes"
            index = len(self.texture_records) + 1
            rgb_name, depth_name = f"{index:06d}.jpg", f"{index:06d}-depth.png"
            try:
                folder.mkdir(exist_ok=True)
                ok, encoded = cv2.imencode(".png", depth, [cv2.IMWRITE_PNG_COMPRESSION, 1])
                if not ok:
                    raise OSError("Could not encode the depth keyframe.")
                (folder / depth_name).write_bytes(encoded.tobytes())
                (folder / rgb_name).write_bytes(bytes(color.data))
            except (OSError, cv2.error) as error:
                self.get_logger().warning(f"Texture keyframe could not be saved: {error}")
                continue
            self.texture_records.append({
                "rgb": rgb_name, "depth_mm": depth_name, "rgb_ns": color_ns, "depth_ns": depth_ns,
                "world_from_rgb": (color_pose @ self.body_from_rgb).tolist(),
                "world_from_depth": depth_pose.tolist(),
            })
            self.last_texture_ns = color_ns

    def save_texture_manifest(self, final, records):
        if not records:
            return
        folder = self.directory / "Keyframes"
        part = folder / ".manifest.json.part"
        manifest = {"version": 1, "world_frame": WORLD, "range_source": "livox", "finished": final,
                    "intrinsics": self.texture_calibration, "frames": records}
        try:
            part.write_text(json.dumps(manifest, ensure_ascii=False) + "\n", encoding="utf-8")
            part.replace(folder / "manifest.json")
        except OSError as error:
            self.get_logger().warning(f"Texture manifest could not be saved: {error}")

    def receive_lidar(self, raw):
        scan = unpack(raw)
        if scan is None:
            return
        start, end, _, _ = scan
        if 0 < end - start < 250_000_000 and (not self.scans or start > self.scans[-1][0]):
            self.scans.append(scan)

    def publish_scan(self, stamp, xyz, colors):
        if not self.live_pub.get_subscription_count():
            return
        data = np.empty((len(xyz), 4), dtype="<f4")
        data[:, :3] = xyz
        r, g, b = colors.astype(np.uint32).T
        data[:, 3].view("<u4")[:] = (r << 16) | (g << 8) | b
        cloud = PointCloud2()
        cloud.header.frame_id = WORLD
        cloud.header.stamp.sec, cloud.header.stamp.nanosec = divmod(stamp, 1_000_000_000)
        cloud.height, cloud.width = 1, len(data)
        cloud.fields = self.live_fields
        cloud.point_step, cloud.row_step = 16, data.nbytes
        cloud.data = array("B", data.tobytes())
        cloud.is_dense = True
        self.live_pub.publish(cloud)

    def integrate_lidar(self):
        if not self.scans or len(self.poses) < 2 or self.scans[0][1] > self.poses[-1][0]:
            return
        times = np.asarray([stamp for stamp, _, _ in self.poses], dtype=np.int64)
        positions = np.asarray([position for _, position, _ in self.poses])
        quaternions = np.asarray([rotation.as_quat() for _, _, rotation in self.poses])
        while self.scans and self.scans[0][1] <= times[-1]:
            start, end, packed, ticks = self.scans[0]
            mid = (start + end) // 2
            if (times[-1] - mid < 450_000_000 and
                    (not self.texture_images or stamp_ns(self.texture_images[-1]) < mid)):
                break
            frame = None
            if self.projector and self.texture_images:
                frame = min(self.texture_images, key=lambda msg: abs(stamp_ns(msg) - mid))
                tick = stamp_ns(frame)
                if abs(tick - mid) > 58_000_000:
                    frame = None
                elif tick > times[-1]:
                    # The independent camera stream can arrive ahead of odometry.
                    break
            self.scans.popleft()
            if start <= self.last_lidar_ns or start < times[0]:
                continue
            xyz = packed[:, :3]
            distances = np.linalg.norm(xyz, axis=1)
            keep = (distances >= .35) & (distances <= 35.)
            world = deskew_points(xyz[keep], ticks[keep], times, positions, quaternions,
                                  self.body_rotation, self.body_translation)
            if world is None or not len(world):
                continue
            colors = np.full((len(world), 3), 138, dtype=np.uint8)
            visible = view = None
            if frame is not None:
                pose = self.pose_at(tick)
                if pose is not None:
                    rgb = self.rgb_inbox.rgb(frame)
                    if rgb is not None:
                        view = (np.linalg.inv(pose @ self.body_from_rgb), self.rgb_k, rgb)
                        self.rgb_matches.append(abs(tick - mid) / 1e6)
                        xyz_body = (world - pose[:3, 3]) @ pose[:3, :3]
                        at_color = (xyz_body - self.body_translation) @ self.body_rotation
                        lidar = np.column_stack((at_color, packed[keep, 3])).astype(np.float32)
                        cloud, _, visible = self.projector.project(lidar, rgb)
                        bits = cloud[:, 3].view(np.uint32)
                        colors = np.column_stack((bits >> 16, bits >> 8, bits)).astype(np.uint8)
            self.publish_scan(mid, world, colors)
            self.scan_age.append((time.time_ns() - mid) / 1e6)
            self.lidar_tiles.add(world, colors, visible, view)
            self.lidar_returns += len(world)
            self.scans_total += 1
            self.last_lidar_ns = start

    def publish_updates(self):
        for source, publisher in self.map_layers:
            count = publisher.get_subscription_count()
            lidar = source is self.lidar_tiles
            if count and (count > self.viewer_counts.get(source, 0) or (lidar and self.replay_requested)):
                source.resend()
                if lidar:
                    self.replay_requested = False
            self.viewer_counts[source] = count
            if not count or not source.pending:
                continue
            if not lidar:
                publisher.publish(source.markers(12))
                continue
            stats = source.stats()
            self.max_wait = np.maximum(self.max_wait, [stats["oldest_new_ms"], stats["oldest_patch_ms"]])
            # Independent budgets prevent recolouring or reconnects from starving new scans.
            data = source.delta(24000, 64000, 48000)
            msg = UInt32MultiArray()
            msg.data = array("I", data)
            publisher.publish(msg)
            self.sent_bytes += len(data)

    def update(self):
        if self.tracking_reset:
            return
        self.finish_history()
        self.texture_images, received = self.rgb_inbox.snapshot()
        for args in self.take(self.frames):
            self.integrate_camera(*args)
        self.record_texture_frames()
        self.integrate_lidar()
        now = time.monotonic()
        elapsed = now - self.rgb_stats_start
        if elapsed >= 10:
            scans = self.scans_total - self.last_scan_count
            median = np.median(self.rgb_matches) if self.rgb_matches else float("nan")
            p50, p95 = np.percentile(self.scan_age, [50, 95]) if self.scan_age else (np.nan, np.nan)
            self.scan_age.clear()
            stats = self.lidar_tiles.stats()
            cost = np.median(self.history_ms) if self.history_ms else 0.
            self.history_ms.clear()
            self.get_logger().info(
                f"Map points {stats['points']}, measured {stats['measured']}, "
                f"history filled {stats['history_filled']}, better views {stats['better_views']}, "
                f"reprojections {self.history_views} ({cost:.1f} ms median). "
                f"Pending new/colour/replay {stats['new_pending']}/{stats['patch_pending']}/"
                f"{stats['replay_pending']}, peak oldest new/colour {self.max_wait[0]:.1f}/"
                f"{self.max_wait[1]:.1f} ms, map {self.sent_bytes / 1e6 / elapsed:.2f} MB/s.")
            self.sent_bytes = 0
            self.max_wait.fill(0)
            self.get_logger().info(
                f"LiDAR {scans / elapsed:.2f} Hz, scan midpoint to live publish p50/p95 "
                f"{p50:.1f}/{p95:.1f} ms. "
                f"RGB received {(received - self.last_rgb_count) / elapsed:.2f} Hz; "
                f"matched {len(self.rgb_matches)}/{scans} integrated scans, median gap {median:.1f} ms.")
            self.rgb_stats_start = now
            self.last_rgb_count, self.last_scan_count = received, self.scans_total
            self.rgb_matches.clear()
        if now - self.last_publish >= .040:
            self.publish_updates()
            self.last_publish = now
        if self.saving is not None and self.saving.done():
            try:
                self.saving.result()
            except Exception as error:
                self.saved_version = None
                self.get_logger().error(f"Background save failed: {error}")
            self.saving = None
        if self.saving is None and now - self.last_checkpoint >= self.interval:
            self.checkpoint()
            self.last_checkpoint = time.monotonic()

    def checkpoint(self, final=False):
        version = self.frames_total, self.lidar_tiles.revision
        if not self.scans_total and not self.frames_total:
            return
        if (version == self.saved_version and not final):
            return
        self.ensure_scene_directory()
        if final:
            self.record_texture_frames()
        # Volume.integrate replaces whole blocks, so a shallow block snapshot is immutable.
        volume = copy(self.volume)
        volume.blocks = self.volume.blocks.copy()
        laser, laser_rgb = self.lidar_tiles.points()
        info = {
            "world_frame": WORLD, "meters": True, "surface_voxel_m": self.volume.voxel,
            "rgb_size": list(self.color_size) if self.texture_calibration else None, "livox_range_grid_size": list(reversed(self.camera_shape)) if self.texture_calibration else None,
            "geometry_source": "livox", "camera_streams": ["rgb"],
            "livox_surface_keyframes": self.frames_total, "texture_keyframes": len(self.texture_records),
            "deskewed_lidar_scans": self.scans_total,
            "lidar_source": "/livox/lidar", "lidar_input_points": self.lidar_returns,
            "lidar_voxel_m": self.lidar_tiles.voxel,
            "keyframe_travel_m": round(self.motion_distance, 3),
            "keyframe_rotation_rad": round(self.rotation_distance, 3),
            "lidar_points": len(laser),
            "lidar_colouring": dict(self.lidar_tiles.stats(), views_processed=self.history_views),
            "gpu": self.volume.device.name, "saved_at": datetime.now().astimezone().isoformat(),
        }
        args = (final, volume, laser, laser_rgb, info, self.texture_records.copy())
        if final:
            self.write_snapshot(*args)
        else:
            self.saving = self.writer.submit(self.write_snapshot, *args)
        self.saved_version = version

    def write_snapshot(self, final, volume, laser, laser_rgb, info, records):
        vertices, colors, faces, camera_color = volume.mesh()
        positions = np.concatenate((vertices, laser))
        point_colors = np.concatenate((colors, laser_rgb))
        part = self.directory / ".Scene.ply.part"
        write_ply(part, positions, point_colors, faces, frame="FAST-LIO2 camera_init")
        part.replace(self.directory / "Scene.ply")
        info.update(mesh_vertices=len(vertices), mesh_faces=len(faces))
        part = self.directory / ".Scene.json.part"
        part.write_text(json.dumps(info, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
        part.replace(self.directory / "Scene.json")
        self.save_texture_manifest(final, records)
        if final:
            html_part = self.directory / ".Scene.html.part"
            write_viewer(html_part, positions, point_colors, faces, len(vertices), self.last_rgb if self.last_rgb is not None else np.zeros((1, 1, 3), np.uint8),
                         world=True, camera_color=camera_color, show_lidar=True, view_direction=self.last_pose[:3, 2] if self.last_pose is not None else None)
            html_part.replace(self.directory / "Scene.html")
            plan_part = self.directory / ".地图俯视.part.png"
            if write_floor_plan(plan_part, laser):
                plan_part.replace(self.directory / "地图俯视.png")
        self.get_logger().info(f"Auto-saved {len(faces)} triangles and {len(laser)} LiDAR points to {self.directory}.")
        print(self.directory, flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=ROOT)
    parser.add_argument("--checkpoint", type=float, default=25.)
    parser.add_argument("--seconds", type=float)
    args = parser.parse_args()
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    stopping = False

    def stop(_signal, _frame):
        nonlocal stopping
        stopping = True

    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    node = None
    try:
        node = Mapper(args.output, args.checkpoint)
        deadline = time.monotonic() + args.seconds if args.seconds else float("inf")
        while rclpy.ok() and not stopping and not node.tracking_reset and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.008)
            node.update()
        if node.tracking_reset:
            node.get_logger().error("FAST-LIO2 pose jumped; saving the current session before stopping.")
    finally:
        if node is not None:
            node.history.shutdown(wait=True)
            node.finish_history(wait=True)
            node.rgb_inbox.close()
            node.writer.shutdown(wait=True)
            try:
                node.checkpoint(final=True)
            finally:
                node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
