"""Sparse OpenCL TSDF integration in FAST-LIO2 world coordinates."""

from itertools import product
from pathlib import Path

import numpy as np
import pyopencl as cl
from skimage.measure import marching_cubes

from rgbd_opencl import nvidia_device


CORNERS = tuple(product((0, 1), repeat=3))
AXIS_BITS = 21
AXIS_BASE = 1 << AXIS_BITS
AXIS_HALF = AXIS_BASE // 2


class Volume:
    def __init__(self, voxel=.025, max_depth=5.0):
        self.voxel = voxel
        self.max_depth = max_depth
        self.edge = 16
        self.truncation = 3 * voxel
        self.blocks = {}
        self.device = nvidia_device()
        self.context = cl.Context([self.device])
        self.queue = cl.CommandQueue(self.context)
        self.flags = cl.mem_flags
        source = Path(__file__).with_name("mobile_tsdf.cl").read_text()
        self.kernel = cl.Kernel(cl.Program(self.context, source).build(), "integrate")

    def project(self, depth, intrinsics, pose, step):
        height, width = depth.shape
        v, u = np.mgrid[:height:step, :width:step]
        z = depth[::step, ::step].astype(np.float32) * .001
        good = (z >= .28) & (z <= self.max_depth)
        u, v, z = u[good], v[good], z[good]
        fx, fy, cx, cy = intrinsics
        camera = np.column_stack(((u-cx)*z/fx, (v-cy)*z/fy, z))
        return camera @ pose[:3, :3].T + pose[:3, 3], good

    def active_blocks(self, points):
        if not len(points):
            return np.empty((0, 3), dtype=np.int32)
        size = self.voxel * self.edge
        halo = self.truncation * 1.5
        lo = np.floor((points - halo) / size).astype(np.int64)
        hi = np.floor((points + halo) / size).astype(np.int64)
        keys = []
        for corner in CORNERS:
            xyz = np.where(corner, hi, lo) + AXIS_HALF
            keys.append((xyz[:, 0] << (2 * AXIS_BITS)) | (xyz[:, 1] << AXIS_BITS) | xyz[:, 2])
        ids = np.unique(np.concatenate(keys))
        mask = AXIS_BASE - 1
        return (np.column_stack((ids >> (2*AXIS_BITS), (ids >> AXIS_BITS) & mask, ids & mask))
                - AXIS_HALF).astype(np.int32)

    def integrate(self, depth, rgba, intrinsics, pose):
        centers, _ = self.project(depth, intrinsics, pose, 6)
        blocks = self.active_blocks(centers)
        if not len(blocks):
            return False
        shape = (self.edge, self.edge, self.edge, 4)
        field = np.zeros((len(blocks), *shape), dtype=np.float32)
        ids = [tuple(map(int, block)) for block in blocks]
        for i, key in enumerate(ids):
            if key in self.blocks:
                field[i] = self.blocks[key]
        addresses = np.zeros((len(ids), 4), dtype=np.int32)
        addresses[:, :3] = blocks
        camera = np.r_[np.linalg.inv(pose)[:3].ravel(), intrinsics].astype(np.float32)
        field_gpu = cl.Buffer(self.context, self.flags.READ_WRITE | self.flags.COPY_HOST_PTR, hostbuf=field)
        inputs = [cl.Buffer(self.context, self.flags.READ_ONLY | self.flags.COPY_HOST_PTR,
                            hostbuf=np.ascontiguousarray(x))
                  for x in (addresses, depth, rgba, camera)]
        height, width = depth.shape
        self.kernel(self.queue, (len(ids) * self.edge**3,), None, field_gpu, *inputs,
                    np.int32(width), np.int32(height), np.int32(self.edge), np.float32(self.voxel),
                    np.float32(self.truncation), np.float32(self.max_depth))
        cl.enqueue_copy(self.queue, field, field_gpu)
        for key, item in zip(ids, field):
            if np.any(item[..., 1]):
                self.blocks[key] = item.copy()
        return True

    def mesh_block(self, key):
        edge = self.edge
        halo = np.zeros((edge + 1, edge + 1, edge + 1, 4), dtype=np.float32)
        for offset in CORNERS:
            block = self.blocks.get(tuple(i + j for i, j in zip(key, offset)))
            if block is not None:
                target = tuple(slice(edge, edge+1) if i else slice(0, edge) for i in offset)
                source = tuple(slice(0, 1) if i else slice(0, edge) for i in offset)
                halo[target] = block[source]
        supported = halo[..., 1] >= 1
        if not np.any(supported & (halo[..., 0] < 0)) or not np.any(supported & (halo[..., 0] > 0)):
            return None
        field = np.where(supported, halo[..., 0], 1.0)
        vertices, triangles, _, _ = marching_cubes(field, 0, allow_degenerate=False)
        low = np.floor(vertices + 1e-5).astype(np.int32)
        high = np.ceil(vertices - 1e-5).astype(np.int32)
        low_samples, high_samples = halo[tuple(low.T)], halo[tuple(high.T)]
        valid = (low_samples[:, 1] > 0) & (high_samples[:, 1] > 0)
        triangles = triangles[valid[triangles].all(axis=1)]
        if not len(triangles):
            return None
        chosen, reindexed = np.unique(triangles, return_inverse=True)

        def unpack(samples):
            packed = samples[:, 2].view(np.uint32)
            return np.column_stack((packed >> 16, packed >> 8, packed)).astype(np.uint8)

        mix = np.linalg.norm(vertices - low, axis=1, keepdims=True)
        low_rgb, high_rgb = unpack(low_samples), unpack(high_samples)
        mix[low_samples[:, 3] == 0] = 1
        mix[high_samples[:, 3] == 0] = 0
        rgb = np.rint(low_rgb * (1-mix) + high_rgb * mix).astype(np.uint8)
        has_color = (low_samples[:, 3] > 0) | (high_samples[:, 3] > 0)
        rgb[~has_color] = 145
        positions = ((vertices[chosen] + .5 + np.asarray(key)*edge) * self.voxel).astype("<f4")
        return positions, rgb[chosen], reindexed.reshape(-1, 3).astype("<i4"), has_color[chosen]

    def mesh(self):
        positions, colors, faces, camera_color = [], [], [], []
        count = 0
        for key in self.blocks:
            data = self.mesh_block(key)
            if data is None:
                continue
            xyz, rgb, triangles, colored = data
            positions.append(xyz)
            colors.append(rgb)
            faces.append(triangles + count)
            camera_color.append(colored)
            count += len(xyz)
        if not faces:
            return (np.empty((0, 3), "<f4"), np.empty((0, 3), "u1"),
                    np.empty((0, 3), "<i4"), np.empty(0, dtype=bool))
        return tuple(np.concatenate(part) for part in (positions, colors, faces, camera_color))
