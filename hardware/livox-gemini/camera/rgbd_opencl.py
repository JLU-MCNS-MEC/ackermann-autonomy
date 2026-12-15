from pathlib import Path

import numpy as np
import pyopencl as cl


def nvidia_device():
    for platform in cl.get_platforms():
        if "NVIDIA" not in platform.vendor:
            continue
        for device in platform.get_devices(device_type=cl.device_type.GPU):
            if device.double_fp_config:
                return device
    raise RuntimeError("No NVIDIA OpenCL GPU with double precision is available.")



def projection_parameters(calibration, depth_step=1):
    depth = calibration["depth_intrinsics"]
    rgb = calibration["rgb_intrinsics"]
    keys = ("fx", "fy", "cx", "cy")
    return np.array(
        [depth[key] / depth_step for key in keys] + [rgb[key] for key in keys]
        + rgb["distortion_k1_k2_p1_p2_k3_k4_k5_k6"]
        + calibration["depth_to_rgb_rotation_row_major"]
        + [mm / 1000 for mm in calibration["depth_to_rgb_translation_mm"]],
        dtype=np.float64,
    )


class GpuScene:
    def __init__(self, depth, color, scale_mm, calibration):
        device = nvidia_device()
        self.device_name = device.name
        self.context = cl.Context([device])
        self.queue = cl.CommandQueue(self.context, properties=cl.command_queue_properties.PROFILING_ENABLE)
        self.flags = cl.mem_flags
        source = Path(__file__).with_name("rgbd_opencl.cl").read_text()
        self.program = cl.Program(self.context, source).build(options=["-cl-std=CL1.2"])
        self.kernel_ms = {}

        self.height, self.width = depth.shape
        color_height, color_width = color.shape[:2]
        params = projection_parameters(calibration)
        raw = self._input(depth)
        rgb = self._input(color)
        calib = self._input(params)
        pixels = depth.size
        self.point_buffer = cl.Buffer(self.context, self.flags.READ_WRITE, 4 * 4 * pixels)
        self.color_buffer = cl.Buffer(self.context, self.flags.READ_WRITE, 4 * pixels)
        coordinates = cl.Buffer(self.context, self.flags.READ_WRITE, 4 * 8 * pixels)
        nearest_bytes = color_height * color_width * np.dtype(np.uint32).itemsize
        nearest = cl.Buffer(self.context, self.flags.READ_WRITE, nearest_bytes)
        infinity = np.float32(np.inf).view(np.uint32)
        cl.enqueue_fill_buffer(self.queue, nearest, infinity, 0, nearest_bytes)
        projected = self.program.project_depth(
            self.queue, (pixels,), None,
            raw, np.int32(self.width), np.int32(color_width), np.int32(color_height),
            np.float32(scale_mm), calib, self.point_buffer, coordinates, nearest,
        )
        shaded = self.program.color_visible(
            self.queue, (pixels,), None, coordinates, rgb, nearest, np.int32(color_width), self.color_buffer,
        )
        self.points = np.empty((*depth.shape, 4), dtype=np.float32)
        self.colors = np.empty((*depth.shape, 4), dtype=np.uint8)
        cl.enqueue_copy(self.queue, self.points, self.point_buffer, is_blocking=False)
        cl.enqueue_copy(self.queue, self.colors, self.color_buffer)
        self._record("depth_projection", projected)
        self._record("color_visibility", shaded)
        self.valid_depth_count = int(np.count_nonzero(self.points[..., 3]))
        if np.count_nonzero(self.colors[..., 3]) < 1000:
            raise SystemExit("Insufficient visible RGB and depth overlap.")

    def _input(self, values):
        return cl.Buffer(self.context, self.flags.READ_ONLY | self.flags.COPY_HOST_PTR,
                         hostbuf=np.ascontiguousarray(values))

    def _record(self, name, event):
        self.kernel_ms[name] = round((event.profile.end - event.profile.start) / 1e6, 4)

    def mesh(self, stride):
        points = self.points[::stride, ::stride]
        colors = self.colors[::stride, ::stride]
        visible = colors[..., 3] != 0
        vertices = points[..., :3][visible].astype("<f4", copy=False)
        vertex_colors = colors[..., :3][visible]
        height, width = visible.shape
        if min(height, width) < 2:
            return vertices, vertex_colors, np.empty((0, 3), dtype=np.int32)

        cells = (height - 1) * (width - 1)
        first = np.empty((cells, 4), dtype=np.int32)
        second = np.empty_like(first)
        first_buffer = cl.Buffer(self.context, self.flags.WRITE_ONLY, first.nbytes)
        second_buffer = cl.Buffer(self.context, self.flags.WRITE_ONLY, second.nbytes)
        built = self.program.build_faces(
            self.queue, (cells,), None, self.point_buffer, self.color_buffer,
            np.int32(self.width), np.int32(stride), np.int32(width), first_buffer, second_buffer,
        )
        cl.enqueue_copy(self.queue, first, first_buffer, is_blocking=False)
        cl.enqueue_copy(self.queue, second, second_buffer)
        self._record(f"mesh_stride_{stride}", built)
        triangles = np.concatenate((first[first[:, 0] >= 0, :3], second[second[:, 0] >= 0, :3]))
        index = np.full(height * width, -1, dtype=np.int32)
        index[visible.ravel()] = np.arange(len(vertices), dtype=np.int32)
        return vertices, vertex_colors, index[triangles]
