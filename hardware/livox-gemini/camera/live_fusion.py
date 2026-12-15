#!/usr/bin/env python3
"""Live RGB-D and Livox color preview in the calibrated RGB optical frame."""

from array import array
from collections import deque
from concurrent.futures import ThreadPoolExecutor
import fcntl
import json
import os
from pathlib import Path
import signal
import struct
import subprocess
import threading
import time
from typing import NamedTuple

import cv2
from builtin_interfaces.msg import Time
from livox_ros_driver2.msg import CustomMsg
from nav_msgs.msg import Odometry
import numpy as np
import pyopencl as cl
import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from rclpy.task import Future
from scipy.spatial.transform import Rotation, Slerp
from sensor_msgs.msg import CompressedImage, Image, PointCloud2, PointField
from std_msgs.msg import String
from std_srvs.srv import Trigger
import yaml

from livox_geometry import deskew_points, scan_arrays
from rgbd_opencl import nvidia_device, projection_parameters
from save_live_scene import save_scene
from rgb_livox import ColorFeed, LidarProjection, RGB_TOPIC, RGB_QUEUE_DEPTH

CAMERA = Path(__file__).resolve().parent
FRAME_HEADER = struct.Struct("<IIfIQQQQ")
PAIR_LIMIT_NS = 25_000_000
SCAN_WINDOW_NS = 58_000_000
PREVIEW_LAG_NS = 150_000_000
PREVIEW_PERIOD_S = .05
DEPTH_STEP = 1
FIELDS = [PointField(name=name, offset=index*4, datatype=PointField.FLOAT32, count=1)
          for index, name in enumerate(("x", "y", "z", "rgb"))]


class DepthFrame(NamedTuple):
    stamp_ns: int
    data: bytes
    scale: float


class ColorFrame(NamedTuple):
    stamp_ns: int
    data: bytes
    format: int


class RgbdFeed:
    def __init__(self, *, hd_color=False, hd_depth=False):
        runtime = Path(os.environ.get("XDG_RUNTIME_DIR", f"/run/user/{os.getuid()}"))
        self.lock = (runtime / "fast-lio2-a4-capture.lock").open("a")
        try:
            fcntl.flock(self.lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError as error:
            self.lock.close()
            raise RuntimeError("Gemini Pro is already in use by a capture program.") from error
        env = os.environ.copy()
        sdk = str(CAMERA / "sdk/v1.10.37/lib")
        env["LD_LIBRARY_PATH"] = sdk + (":" + env["LD_LIBRARY_PATH"] if env.get("LD_LIBRARY_PATH") else "")
        self.hd_depth = hd_depth
        mode = "--stream-timed-hd" if hd_color else "--stream-timed"
        if hd_depth:
            mode = "--stream-timed-hd-rgbd"
        self.process = subprocess.Popen(
            [str(CAMERA / "capture-rgbd"), mode],
            stdout=subprocess.PIPE, cwd=CAMERA, env=env,
        )
        self.depth_frames = deque(maxlen=32)
        self.color_frames = deque(maxlen=32)
        self.frames_lock = threading.Lock()
        self.failed = None
        try:
            header = self.process.stdout.readline(4096)
            self.calibration = json.loads(header)
            if hd_color or hd_depth:
                profile = "gemini-rgbd-native.json" if hd_depth else "gemini-rgb-1080p.json"
                verified = json.loads((CAMERA.parent / "config" / profile).read_text())
                native_depth = self.calibration["depth_intrinsics"]
                stream_color = self.calibration["rgb_intrinsics"]
                fields = ("width", "height", "fx", "fy", "cx", "cy")
                if (not np.allclose([native_depth[k] for k in fields],
                                    [verified["depth_intrinsics"][k] for k in fields])
                        or any(stream_color[k] != verified["rgb_intrinsics"][k] for k in ("width", "height"))
                        or verified["rgb_profile_validation"]["validation_p90_px"] > 3.3):
                    raise ValueError("The 1080p preview needs the validated color and depth profile.")
                self.calibration = verified
            kd, kc = self.calibration["depth_intrinsics"], self.calibration["rgb_intrinsics"]
            self.depth_shape = (kd["height"], kd["width"])
            self.color_shape = (kc["height"], kc["width"])
            if self.calibration["mirrored"] or np.any(kd["distortion_k1_k2_p1_p2_k3_k4_k5_k6"]):
                raise ValueError("This live mode requires the original unmirrored, rectified depth profile.")
            self.thread = threading.Thread(target=self._run, daemon=True)
            self.thread.start()
        except BaseException:
            self.close()
            raise

    def _run(self):
        stream = self.process.stdout
        expected_depth = int(np.prod(self.depth_shape)) * 2
        try:
            while True:
                header = stream.read(FRAME_HEADER.size)
                if len(header) != FRAME_HEADER.size:
                    raise EOFError("The Gemini Pro stream ended.")
                depth_len, rgb_len, scale, kind, _, _, depth_host, rgb_host = FRAME_HEADER.unpack(header)
                if not (depth_host and rgb_host):
                    raise ValueError("Missing Gemini Pro timestamps.")
                if depth_len != expected_depth or not (0 < rgb_len <= 8_000_000) or not (0 < scale <= 100):
                    raise ValueError("Unexpected Gemini Pro frame dimensions or depth scale.")
                depth = stream.read(depth_len)
                rgb = stream.read(rgb_len)
                if len(depth) != depth_len or len(rgb) != rgb_len:
                    raise EOFError("The Gemini Pro frame was incomplete.")
                with self.frames_lock:
                    self.depth_frames.append(DepthFrame(depth_host * 1000, depth, scale))
                    self.color_frames.append(ColorFrame(rgb_host * 1000, rgb, kind))
        except (OSError, ValueError, EOFError) as error:
            self.failed = str(error)

    def frames(self):
        with self.frames_lock:
            return tuple(self.depth_frames), tuple(self.color_frames)

    def decode(self, depth_frame, color_frame):
        scale, kind = depth_frame.scale, color_frame.format
        depth = np.frombuffer(depth_frame.data, dtype="<u2").reshape(self.depth_shape)
        pixels = np.frombuffer(color_frame.data, dtype=np.uint8)
        if kind == 5:
            bgr = cv2.imdecode(pixels, cv2.IMREAD_COLOR)
            if bgr is None:
                raise ValueError("Could not decode the Gemini Pro JPEG frame.")
            rgb = cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)
        elif kind == 0:
            rgb = cv2.cvtColor(pixels.reshape(*self.color_shape, 2), cv2.COLOR_YUV2RGB_YUY2)
        else:
            raise ValueError(f"Unsupported Gemini Pro color format {kind}.")
        if rgb.shape[:2] != self.color_shape:
            raise ValueError("Decoded RGB image does not match the calibrated profile.")
        return np.ascontiguousarray(depth[::DEPTH_STEP, ::DEPTH_STEP]), rgb, scale

    def close(self):
        if self.process.poll() is None:
            self.process.terminate()
            try:
                self.process.wait(timeout=3)
            except subprocess.TimeoutExpired:
                self.process.kill()
                self.process.wait()
        if hasattr(self, "thread"):
            self.thread.join(timeout=1)
        self.process.stdout.close()
        self.lock.close()


class LiveProjection:
    def __init__(self, frame_feed, *, use_livox=True):
        calibration = frame_feed.calibration
        self.depth_shape = tuple((size + DEPTH_STEP - 1) // DEPTH_STEP for size in frame_feed.depth_shape)
        self.rgb_height, self.rgb_width = frame_feed.color_shape
        self.device = nvidia_device()
        self.context = cl.Context([self.device])
        self.queue = cl.CommandQueue(self.context)
        self.flags = cl.mem_flags
        program = cl.Program(self.context, (CAMERA / "rgbd_opencl.cl").read_text()).build(options=["-cl-std=CL1.2"])
        self.depth_project = cl.Kernel(program, "project_depth")
        self.shade = cl.Kernel(program, "color_visible")
        self.pack = cl.Kernel(program, "pack_live_points")
        self.build_faces = cl.Kernel(program, "build_faces")

        params = projection_parameters(calibration, DEPTH_STEP)
        self.camera_params = self._constant(params)
        if use_livox:
            self.livox_project = cl.Kernel(program, "project_livox")
            result = json.loads((CAMERA.parent / "config/livox-gemini-extrinsics.json").read_text())
            transform = np.asarray(result["T_rgb_from_livox"], dtype=np.float64)
            if (result["state"] != "validation_passed" or transform.shape != (4, 4)
                    or not np.isfinite(transform).all()):
                raise ValueError("No valid Livox-to-Gemini extrinsic is configured.")
            livox_params = np.r_[transform[:3, :3].ravel(), transform[:3, 3]]
            self.livox_params = self._constant(livox_params)
        self.depth_count = int(np.prod(self.depth_shape))
        self.depth_raw = self._buffer(self.depth_count * 2)
        self.rgb = self._buffer(self.rgb_width * self.rgb_height * 3)
        self.z_bytes = self.rgb_width * self.rgb_height * 4
        self.nearest = self._buffer(self.z_bytes)
        self.depth = self._geometry(self.depth_count)
        self.livox = None
        self.livox_in = None
        self.livox_capacity = 0

    def _constant(self, value):
        return cl.Buffer(self.context, self.flags.READ_ONLY | self.flags.COPY_HOST_PTR, hostbuf=value)

    def _buffer(self, length):
        return cl.Buffer(self.context, self.flags.READ_WRITE, length)

    def _geometry(self, count):
        return (self._buffer(16 * count), self._buffer(32 * count), self._buffer(4 * count),
                self._buffer(16 * count))

    def _shade_pack(self, buffers, count, depth_frame):
        points, projected, colors, packed = buffers
        self.shade(self.queue, (count,), None, projected, self.rgb, self.nearest,
                   np.int32(self.rgb_width), colors)
        self.pack(self.queue, (count,), None, points, colors, self.camera_params, np.int32(depth_frame), packed)
        result = np.empty((count, 4), dtype="<f4")
        cl.enqueue_copy(self.queue, result, packed)
        return result

    def mapping_pixels(self, depth, scale_mm):
        packet = np.empty((*depth.shape, 6), dtype=np.uint8)
        mm = depth if scale_mm == 1 else np.rint(depth * scale_mm).clip(0, 65535).astype("<u2")
        packet[..., :2] = mm.view(np.uint8).reshape(*depth.shape, 2)
        rgba = np.empty((*depth.shape, 4), dtype=np.uint8)
        cl.enqueue_copy(self.queue, rgba, self.depth[2])
        packet[..., 2:] = rgba
        return packet

    def surface_triangles(self, valid):
        height, width = self.depth_shape
        cells = (height - 1) * (width - 1)
        first = np.empty((cells, 4), dtype="<i4")
        second = np.empty_like(first)
        first_buffer = self._buffer(first.nbytes)
        second_buffer = self._buffer(second.nbytes)
        self.build_faces(self.queue, (cells,), None, self.depth[0], self.depth[2],
                         np.int32(width), np.int32(1), np.int32(width), first_buffer, second_buffer)
        cl.enqueue_copy(self.queue, first, first_buffer, is_blocking=False)
        cl.enqueue_copy(self.queue, second, second_buffer)
        triangles = np.concatenate((first[first[:, 0] >= 0, :3], second[second[:, 0] >= 0, :3]))
        index = np.full(len(valid), -1, dtype="<i4")
        index[valid] = np.arange(np.count_nonzero(valid), dtype="<i4")
        faces = index[triangles]
        return faces[(faces >= 0).all(axis=1)]

    def project_camera(self, depth, rgb, scale):
        inf_bits = np.float32(np.inf).view(np.uint32)
        cl.enqueue_fill_buffer(self.queue, self.nearest, inf_bits, 0, self.z_bytes)
        cl.enqueue_copy(self.queue, self.depth_raw, depth, is_blocking=False)
        cl.enqueue_copy(self.queue, self.rgb, rgb, is_blocking=False)
        self.depth_project(self.queue, (self.depth_count,), None, self.depth_raw,
                           np.int32(self.depth_shape[1]), np.int32(self.rgb_width), np.int32(self.rgb_height),
                           np.float32(scale), self.camera_params, *self.depth[:2], self.nearest)

    def camera_points(self, depth, rgb, scale):
        self.project_camera(depth, rgb, scale)
        points = self._shade_pack(self.depth, self.depth_count, True)
        return points[points[:, 2] > 0]

    def fuse(self, depth, rgb, scale, lid, build_surface=False):
        lidar_count = len(lid)
        if lidar_count > self.livox_capacity:
            self.livox_capacity = max(lidar_count, self.livox_capacity * 2, 8192)
            self.livox = self._geometry(self.livox_capacity)
            self.livox_in = self._buffer(16 * self.livox_capacity)

        self.project_camera(depth, rgb, scale)
        cl.enqueue_copy(self.queue, self.livox_in, lid, is_blocking=False)
        self.livox_project(self.queue, (lidar_count,), None, self.livox_in, np.int32(self.rgb_width),
                           np.int32(self.rgb_height), self.camera_params, self.livox_params,
                           *self.livox[:2], self.nearest)
        depth_points = self._shade_pack(self.depth, self.depth_count, True)
        lidar_points = self._shade_pack(self.livox, lidar_count, False)
        valid_depth = depth_points[:, 2] > 0
        valid_lidar = np.any(lidar_points[:, :3] != 0, axis=1)
        faces = self.surface_triangles(valid_depth) if build_surface else None
        return depth_points[valid_depth], lidar_points[valid_lidar], faces


class Preview(Node):
    def __init__(self, feed):
        super().__init__("gemini_livox_live_preview")
        self.feed = feed
        self.projector = LidarProjection(feed.intrinsics)
        config = json.loads((CAMERA.parent / "config/livox-gemini-timing.json").read_text())
        offset = float(config["rgb_minus_livox_ms"])
        if config["state"] != "validated" or not np.isfinite(offset) or abs(offset) > 240:
            raise ValueError("Invalid RGB time offset.")
        self.rgb_offset_ns = round(offset * 1_000_000)
        self.scans = deque(maxlen=8)
        self.poses = deque(maxlen=30)
        lidar = yaml.safe_load((CAMERA.parent / "config/fastlio-mid360s.yaml").read_text())["/**"]["ros__parameters"]["mapping"]
        self.body_rotation = np.asarray(lidar["extrinsic_R"], dtype=np.float64).reshape(3, 3)
        self.body_translation = np.asarray(lidar["extrinsic_T"], dtype=np.float64)
        self.last_scan_ns = 0
        self.last_rgb_ns = 0
        self.last_fused_scan_ns = 0
        self.last_mapping_scan_ns = 0
        self.cached_scan = None
        self.cached_world = None
        self.recent_world_scans = deque(maxlen=5)
        self.next_preview = 0.
        self.fusion_stats = []
        self.stats_start = time.monotonic()
        self.scene_writer = ThreadPoolExecutor(max_workers=1, thread_name_prefix="scene-save")
        self.scene_request = None
        self.scene_busy = False
        self.save_service = self.create_service(
            Trigger, "/gemini_livox/save_scene", self.capture_scene,
            callback_group=ReentrantCallbackGroup(),
        )
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE)
        self.output = self.create_publisher(PointCloud2, "/gemini_livox/points_rgb", qos)
        mapping_qos = QoSProfile(depth=2, reliability=ReliabilityPolicy.RELIABLE)
        self.mapping_output = self.create_publisher(Image, "/gemini_livox/mapping/livox_range_rgb", mapping_qos)
        self.mapping_color = self.create_publisher(CompressedImage, RGB_TOPIC, RGB_QUEUE_DEPTH)
        calibration_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.mapping_calibration = self.create_publisher(String, "/gemini_livox/mapping/livox_range_calibration", calibration_qos)
        self.mapping_calibration.publish(String(data=json.dumps(self.projector.calibration)))
        self.create_subscription(CustomMsg, "/livox/lidar", self.receive, qos_profile_sensor_data)
        self.create_subscription(Odometry, "/Odometry", self.receive_pose, qos_profile_sensor_data)
        self.create_timer(.01, self.update)
        self.get_logger().info(f"Gemini RGB only, dense Livox geometry, RGB offset {offset} ms.")
        self.stop_rgb = threading.Event()
        self.rgb_thread = threading.Thread(target=self.publish_rgb, name="mapping-rgb")
        self.rgb_thread.start()

    def publish_rgb(self):
        # Drain the native JPEG ring independently of scan selection and projection.
        last_stamp = 0
        try:
            while not self.stop_rgb.is_set():
                for frame in self.feed.frames_after(last_stamp):
                    last_stamp = frame.stamp_ns
                    if not self.mapping_color.get_subscription_count():
                        continue
                    packet = CompressedImage()
                    seconds, nanos = divmod(frame.stamp_ns - self.rgb_offset_ns, 1_000_000_000)
                    packet.header.stamp = Time(sec=seconds, nanosec=nanos)
                    packet.header.frame_id = "gemini_rgb_optical_frame"
                    packet.format = "jpeg"
                    packet.data = array("B", frame.data)
                    self.mapping_color.publish(packet)
        except Exception as error:
            self.feed.failed = f"RGB publication failed: {error}"

    async def capture_scene(self, request, response):
        if self.scene_busy:
            response.message = "正在保存上一份场景。"
            return response
        self.scene_busy = True
        result = Future()
        self.scene_request = (time.time_ns(), time.monotonic() + 6, result)
        try:
            path = await result
            response.success = True
            response.message = str(path)
            self.get_logger().info(f"Saved synchronized 3D scene to {path}.")
        except TimeoutError:
            response.message = "没有收到同步的 RGB 图像和 Livox 扫描，请检查两路数据。"
        except Exception as error:
            response.message = f"场景保存失败：{error}"
            self.get_logger().error(response.message)
        finally:
            self.scene_busy = False
        return response

    @staticmethod
    def complete_scene_write(job, result):
        try:
            result.set_result(job.result())
        except Exception as error:
            result.set_exception(error)

    def receive(self, message):
        if message.header.frame_id != "livox_frame" or not message.points:
            return
        scan_start = int(message.timebase)
        span = max(p.offset_time for p in message.points)
        if scan_start <= self.last_scan_ns or not (0 < span < 250_000_000):
            return
        self.last_scan_ns = scan_start
        self.scans.append((scan_start + span // 2, scan_start + span, message))

    def receive_pose(self, message):
        if message.header.frame_id != "camera_init" or message.child_frame_id != "body":
            return
        stamp = message.header.stamp
        tick = stamp.sec * 1_000_000_000 + stamp.nanosec
        p, q = message.pose.pose.position, message.pose.pose.orientation
        values = (p.x, p.y, p.z, q.x, q.y, q.z, q.w)
        if np.isfinite(values).all() and np.linalg.norm(values[3:]) > .9 and (
                not self.poses or tick > self.poses[-1][0]):
            self.poses.append((tick, values))

    def select_frame(self, now_ns, preview, mapping, requested):
        colors = self.feed.colors()
        if not colors or not self.scans:
            return None

        poses_ready = len(self.poses) >= 2 and now_ns - self.poses[-1][0] < 450_000_000
        if poses_ready:
            times = np.asarray([stamp for stamp, _ in self.poses], dtype=np.int64)
            values = np.asarray([pose for _, pose in self.poses])
            latest = min(now_ns - PREVIEW_LAG_NS, int(times[-1]))
            available_scans = [scan for scan in self.scans if scan[1] <= times[-1]]
            if not available_scans:
                return None
        else:
            latest = self.scans[-1][0] + PAIR_LIMIT_NS
            available_scans = self.scans

        for color_frame in reversed(colors):
            rgb_ns = color_frame.stamp_ns - self.rgb_offset_ns
            if rgb_ns <= self.last_rgb_ns or now_ns - rgb_ns > 550_000_000:
                break
            if rgb_ns > latest:
                continue
            scan_ns, _, scan = min(available_scans, key=lambda item: abs(item[0] - rgb_ns))
            if abs(scan_ns - rgb_ns) > SCAN_WINDOW_NS:
                continue
            if not preview and not (mapping and scan_ns > self.last_mapping_scan_ns
                                    or requested and scan_ns >= requested[0]):
                continue
            if self.cached_scan is None or self.cached_scan[0] != scan_ns:
                self.cached_scan = (scan_ns, *scan_arrays(scan))
                self.cached_world = None
            _, lidar, ticks = self.cached_scan
            if not len(lidar):
                continue
            compensated = None
            if poses_ready and times[0] <= rgb_ns:
                if self.cached_world is None:
                    self.cached_world = deskew_points(lidar[:, :3], ticks, times, values[:, :3], values[:, 3:],
                                                      self.body_rotation, self.body_translation)
                if self.cached_world is not None:
                    right = int(np.searchsorted(times, rgb_ns))
                    if times[right] == rgb_ns:
                        rotation = Rotation.from_quat(values[right, 3:])
                        center = values[right, :3]
                    elif times[right] - times[right-1] <= 250_000_000:
                        ratio = (rgb_ns - times[right-1]) / (times[right] - times[right-1])
                        pose_range = values[right-1:right+1]
                        rotation = Slerp([0., 1.], Rotation.from_quat(pose_range[:, 3:]))(ratio)
                        center = pose_range[0, :3] * (1-ratio) + pose_range[1, :3] * ratio
                    else:
                        rotation = None
                    if rotation is not None:
                        history = self.recent_world_scans
                        if history and (scan_ns < history[-1][0] or scan_ns - history[-1][0] > 250_000_000):
                            history.clear()
                        while history and scan_ns - history[0][0] > 450_000_000:
                            history.popleft()
                        if not history or history[-1][0] != scan_ns:
                            history.append((scan_ns, self.cached_world, lidar[:, 3]))
                        world = np.concatenate([item[1] for item in history])
                        intensity = np.concatenate([item[2] for item in history])
                        at_color = (world - center) @ rotation.as_matrix()
                        compensated = (at_color - self.body_translation) @ self.body_rotation
            if compensated is not None:
                lidar = np.column_stack((compensated, intensity)).astype(np.float32)
            elif (scan_ns <= self.last_fused_scan_ns or abs(scan_ns - rgb_ns) > PAIR_LIMIT_NS):
                continue
            return color_frame, rgb_ns, scan_ns, scan.point_num, lidar, compensated is not None
        return None

    def update(self):
        if self.feed.failed:
            raise RuntimeError(self.feed.failed)
        now = time.monotonic()
        requested = self.scene_request
        if requested is not None and now >= requested[1]:
            self.scene_request = None
            requested[2].set_exception(TimeoutError())
            requested = None
        if now < self.next_preview:
            return
        preview = self.output.get_subscription_count() > 0
        mapping = self.mapping_output.get_subscription_count() > 0
        if not (preview or mapping or requested):
            return
        frame = self.select_frame(time.time_ns(), preview, mapping, requested)
        if frame is None:
            return
        paired_at = time.monotonic()
        color_frame, rgb_ns, scan_ns, point_num, lidar, compensated = frame
        self.last_rgb_ns, self.last_fused_scan_ns = rgb_ns, scan_ns
        self.next_preview = max(self.next_preview + PREVIEW_PERIOD_S, now + .025)
        rgb = self.feed.decode(color_frame)
        save_requested = requested is not None and scan_ns >= requested[0]
        laser, packet, visible = self.projector.project(lidar, rgb)
        projected_at = time.monotonic()
        if preview:
            cloud = PointCloud2()
            cloud.header.frame_id = "gemini_rgb_optical_frame"
            secs, nanos = divmod(rgb_ns, 1_000_000_000)
            cloud.header.stamp = Time(sec=secs, nanosec=nanos)
            cloud.height, cloud.width = 1, len(laser)
            cloud.fields = FIELDS
            cloud.point_step, cloud.row_step = 16, laser.nbytes
            point_bytes = array("B")
            point_bytes.frombytes(memoryview(laser).cast("B"))
            cloud.data = point_bytes
            cloud.is_dense = True
            self.output.publish(cloud)
        sent_at = time.monotonic()
        if mapping and compensated and scan_ns > self.last_mapping_scan_ns:
            self.last_mapping_scan_ns = scan_ns
            time_s, time_ns = divmod(rgb_ns, 1_000_000_000)
            image = Image()
            image.header.stamp = Time(sec=time_s, nanosec=time_ns)
            image.header.frame_id = "gemini_rgb_optical_frame"
            image.height, image.width = packet.shape[:2]
            image.encoding = "8UC6"
            image.step = image.width * 6
            image.data = array("B", packet.tobytes())
            self.mapping_output.publish(image)
        if save_requested and len(laser):
            self.scene_request = None
            result = requested[2]
            job = self.scene_writer.submit(save_scene, laser, np.empty((0, 3), dtype=np.int32), 0, rgb,
                                           scan_ns, None, rgb_ns)
            job.add_done_callback(lambda completed: self.complete_scene_write(completed, result))
        if preview:
            self.fusion_stats.append((int(visible.sum()), len(laser), int(compensated),
                                      1e3*(paired_at-now), 1e3*(projected_at-paired_at), 1e3*(sent_at-projected_at)))
            elapsed = now - self.stats_start
            if elapsed >= 4:
                stats = np.asarray(self.fusion_stats)
                pairs, projection, publish = np.median(stats[:, 3:], axis=0)
                self.get_logger().info(
                    f"{len(stats)/elapsed:.1f} fused clouds/s; median {int(np.median(stats[:, 0]))} RGB-colored points "
                    f"among {int(np.median(stats[:, 1]))} Livox points per frame; "
                    f"motion compensated {int(stats[:, 2].sum())}/{len(stats)}. Last raw scan {point_num} returns. "
                    f"Median milliseconds: pairing {pairs:.1f}, projection {projection:.1f}, publish {publish:.1f}."
                )
                self.stats_start = now
                self.fusion_stats.clear()



def main():
    cv2.setNumThreads(1)
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    stopping = False

    def stop(_signal, _frame):
        nonlocal stopping
        stopping = True

    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    feed = None
    node = None
    try:
        runtime = Path(os.environ.get("XDG_RUNTIME_DIR", f"/run/user/{os.getuid()}"))
        camera_lock = (runtime / "fast-lio2-a4-capture.lock").open("a")
        fcntl.flock(camera_lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        feed = ColorFeed()
        node = Preview(feed)
        while rclpy.ok() and not stopping:
            rclpy.spin_once(node, timeout_sec=.15)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.stop_rgb.set()
            node.rgb_thread.join()
            node.scene_writer.shutdown()
            node.destroy_node()
        if feed is not None:
            feed.close()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
