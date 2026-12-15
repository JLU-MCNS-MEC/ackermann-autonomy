"""Gemini RGB acquisition and projection of Livox geometry."""
from collections import deque
import json
from pathlib import Path
import threading
import time
from typing import NamedTuple

import cv2
import numpy as np

from preview_mjpeg import color_device

CONFIG = Path(__file__).resolve().parent.parent / "config"


COLOR_PROFILE = "gemini-rgb-1440p.json"
RGB_TOPIC = "/gemini_livox/mapping/rgb_jpeg"
RGB_QUEUE_DEPTH = 30


class ColorFrame(NamedTuple):
    stamp_ns: int
    data: bytes


class ColorFeed:
    def __init__(self):
        calibration = json.loads((CONFIG / COLOR_PROFILE).read_text())
        self.intrinsics = calibration["rgb_intrinsics"]
        self.stream = cv2.VideoCapture(color_device(), cv2.CAP_V4L2)
        try:
            fourcc = cv2.VideoWriter_fourcc(*"MJPG")
            for prop, value in ((cv2.CAP_PROP_FOURCC, fourcc),
                                (cv2.CAP_PROP_FRAME_WIDTH, self.intrinsics["width"]),
                                (cv2.CAP_PROP_FRAME_HEIGHT, self.intrinsics["height"]),
                                (cv2.CAP_PROP_FPS, 30), (cv2.CAP_PROP_BUFFERSIZE, 1),
                                (cv2.CAP_PROP_CONVERT_RGB, 0)):
                if not self.stream.set(prop, value):
                    raise RuntimeError(f"Cannot configure Gemini color stream (property {prop}).")
            self.frames = deque(maxlen=32)
            self.lock = threading.Condition()
            self.stop = threading.Event()
            self.failed = None
            self.thread = threading.Thread(target=self.run, daemon=True)
            self.thread.start()
        except BaseException:
            self.stream.release()
            raise

    def run(self):
        try:
            while not self.stop.is_set():
                ok, jpeg = self.stream.read()
                stamp = time.time_ns()
                if not ok:
                    raise RuntimeError("Gemini RGB stream stopped.")
                data = jpeg.tobytes()
                if not data.startswith(b"\xff\xd8"):
                    raise ValueError("Expected native MJPEG data.")
                with self.lock:
                    self.frames.append(ColorFrame(stamp, data))
                    self.lock.notify_all()
        except Exception as error:
            self.failed = str(error)

    def colors(self):
        with self.lock:
            return tuple(self.frames)

    def frames_after(self, stamp_ns):
        with self.lock:
            self.lock.wait_for(lambda: self.frames and self.frames[-1].stamp_ns > stamp_ns,
                               timeout=.1)
            return tuple(frame for frame in self.frames if frame.stamp_ns > stamp_ns)

    def decode(self, frame):
        bgr = cv2.imdecode(np.frombuffer(frame.data, np.uint8), cv2.IMREAD_COLOR)
        if bgr is None or bgr.shape[:2] != (self.intrinsics["height"], self.intrinsics["width"]):
            raise ValueError("RGB frame dimensions differ from the calibrated profile.")
        return cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)

    def close(self):
        self.stop.set()
        self.thread.join()
        self.stream.release()


class LidarProjection:
    def __init__(self, rgb):
        extrinsic = json.loads((CONFIG / "livox-gemini-extrinsics.json").read_text())
        if extrinsic["state"] != "validation_passed":
            raise ValueError("Missing validated LiDAR to RGB transform.")
        self.transform = np.array(extrinsic["T_rgb_from_livox"], dtype=np.float32)
        self.matrix = np.array([[rgb["fx"], 0, rgb["cx"]], [0, rgb["fy"], rgb["cy"]], [0, 0, 1.]])
        self.distortion = np.array(rgb["distortion_k1_k2_p1_p2_k3_k4_k5_k6"])
        # Bin measured ranges on a rectified grid for TSDF and texture visibility.
        scale = 8
        self.grid = {k: rgb[k] / scale for k in ("fx", "fy")}
        self.grid.update({k: (rgb[k] + .5) / scale - .5 for k in ("cx", "cy")})
        self.grid.update(width=rgb["width"] // scale, height=rgb["height"] // scale,
                         distortion_k1_k2_p1_p2_k3_k4_k5_k6=[0.] * 8)
        self.calibration = dict(rgb_intrinsics=rgb, depth_intrinsics=self.grid, mirrored=False,
                                range_source="livox", depth_to_rgb_rotation_row_major=np.eye(3).ravel().tolist(),
                                depth_to_rgb_translation_mm=[0, 0, 0])

    def project(self, lidar, rgb):
        xyz = lidar[:, :3] @ self.transform[:3, :3].T + self.transform[:3, 3]
        gray = np.clip(55 + lidar[:, 3] * .75, 0, 255).astype(np.uint32)
        packed = gray * 0x010101
        measured_color = np.zeros(len(lidar), dtype=bool)
        grid = self.grid
        packet = np.zeros((grid["height"], grid["width"], 6), np.uint8)
        ids = np.flatnonzero(xyz[:, 2] > .05)
        if ids.size:
            x, y, z = xyz[ids].T
            u = np.rint(x/z * grid["fx"] + grid["cx"]).astype(int)
            v = np.rint(y/z * grid["fy"] + grid["cy"]).astype(int)
            valid = (u >= 0) & (v >= 0) & (u < grid["width"]) & (v < grid["height"])
            ids, u, v = ids[valid], u[valid], v[valid]
            if ids.size:
                pixels = cv2.projectPoints(xyz[ids], np.zeros(3), np.zeros(3), self.matrix, self.distortion)[0]
                col, row = np.rint(pixels.reshape(-1, 2)).astype(int).T
                valid = (col >= 0) & (row >= 0) & (col < rgb.shape[1]) & (row < rgb.shape[0])
                ids, u, v, col, row = (a[valid] for a in (ids, u, v, col, row))
                # The closest return in each cell determines visibility.
                order = np.argsort(xyz[ids, 2], kind="stable")
                _, first = np.unique(v[order]*grid["width"] + u[order], return_index=True)
                nearest = order[first]
                front = np.full(packet.shape[:2], np.inf, dtype=np.float32)
                front[v[nearest], u[nearest]] = xyz[ids[nearest], 2]
                visible = xyz[ids, 2] <= front[v, u] + .04
                r, g, b = rgb[row[visible], col[visible]].astype(np.uint32).T
                measured_color[ids[visible]] = True
                packed[ids[visible]] = (r << 16) | (g << 8) | b
                hits = nearest[xyz[ids[nearest], 2] < 65.]
                mm = np.rint(xyz[ids[hits], 2] * 1000).astype(np.uint16)
                packet[v[hits], u[hits], 0] = mm & 255
                packet[v[hits], u[hits], 1] = mm >> 8
                packet[v[hits], u[hits], 2:5] = rgb[row[hits], col[hits]]
                packet[v[hits], u[hits], 5] = 255
        return np.column_stack((xyz, packed.view(np.float32))).astype("<f4"), packet, measured_color


def capture(folder):
    feed = ColorFeed()
    try:
        deadline = time.monotonic() + 6
        while time.monotonic() < deadline:
            frames = feed.colors()
            if feed.failed:
                raise RuntimeError(feed.failed)
            if len(frames) >= 15:
                frame = frames[-1]
                feed.decode(frame)
                (folder / "color-native.bin").write_bytes(frame.data)
                (folder / "rgb-capture.json").write_text(json.dumps(dict(
                    color_width=feed.intrinsics["width"], color_height=feed.intrinsics["height"],
                    color_format=5, host_receive_us=frame.stamp_ns // 1000)))
                (folder / "gemini-factory-calibration.json").write_text(json.dumps(dict(
                    rgb_intrinsics=feed.intrinsics, mirrored=False, source=COLOR_PROFILE)))
                return
            time.sleep(.02)
        raise TimeoutError("Timed out waiting for Gemini RGB frames.")
    finally:
        feed.close()


if __name__ == "__main__":
    import sys
    capture(Path(sys.argv[1]))
