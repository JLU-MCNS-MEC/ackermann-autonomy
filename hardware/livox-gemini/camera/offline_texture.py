#!/usr/bin/env python3
"""Texture a completed Gemini + Livox mobile mesh from recorded RGB keyframes."""

import argparse
import base64
import json
from pathlib import Path
import struct
import tempfile

import cv2
import numpy as np


TEMPLATE = Path(__file__).with_name("texture_viewer.html")
VERTEX = np.dtype([("xyz", "<f4", 3), ("rgb", "u1", 3)])
TRIANGLE = np.dtype([("count", "u1"), ("indices", "<i4", 3)])


def read_mesh(path, mesh_count):
    with path.open("rb") as stream:
        counts = {}
        for _ in range(64):
            line = stream.readline()
            if line == b"end_header\n":
                break
            if line.startswith(b"element "):
                _, name, count = line.split()
                counts[name] = int(count)
        else:
            raise ValueError("Scene.ply 的文件头不受支持。")
        if not 0 < mesh_count <= counts.get(b"vertex", 0) or counts.get(b"face", 0) <= 0:
            raise ValueError("Scene.ply 缺少可贴图的三角网格。")
        vertices = np.fromfile(stream, VERTEX, count=mesh_count)
        stream.seek((counts[b"vertex"] - mesh_count) * VERTEX.itemsize, 1)
        triangles = np.fromfile(stream, TRIANGLE, count=counts[b"face"])
    faces = triangles["indices"]
    if (len(vertices) != mesh_count or len(triangles) != counts[b"face"]
            or not (triangles["count"] == 3).all() or faces.min() < 0 or faces.max() >= mesh_count):
        raise ValueError("Scene.ply 的网格数据不完整。")
    return np.ascontiguousarray(vertices["xyz"]), np.ascontiguousarray(vertices["rgb"]), faces


def camera_matrix(intrinsics):
    return np.array([[intrinsics["fx"], 0., intrinsics["cx"]],
                     [0., intrinsics["fy"], intrinsics["cy"]],
                     [0., 0., 1.]])


def optical_points(world, world_from_optical):
    transform = np.asarray(world_from_optical, dtype=np.float32)
    return (world - transform[:3, 3]) @ transform[:3, :3]


def rgb_coordinates(points, intrinsics):
    uv, _ = cv2.projectPoints(points, np.zeros(3), np.zeros(3), camera_matrix(intrinsics),
                              np.asarray(intrinsics["distortion_k1_k2_p1_p2_k3_k4_k5_k6"]))
    return uv.reshape(-1, 2)


def select_views(points, faces, frames, calibration, folder):
    depth_intr = calibration["depth"]
    rgb_intr = calibration["rgb"]
    height, width = depth_intr["height"], depth_intr["width"]
    origin = points[faces[:, 0]]
    normal = np.cross(points[faces[:, 1]] - origin, points[faces[:, 2]] - origin)
    norm = np.linalg.norm(normal, axis=1)
    normal /= np.maximum(norm[:, None], 1e-9)
    selected = np.full(len(faces), -1, dtype=np.int32)
    best = np.zeros(len(faces), dtype=np.float32)
    for frame_id, frame in enumerate(frames):
        depth = cv2.imread(str(folder / frame["depth_mm"]), cv2.IMREAD_UNCHANGED)
        if depth is None or depth.dtype != np.uint16 or depth.shape != (height, width):
            raise ValueError(f"第 {frame_id+1} 帧的深度图缺失或尺寸错误。")
        local = optical_points(points, frame["world_from_depth"])
        z = local[:, 2]
        ids = np.flatnonzero((z >= .28) & (z <= 5.2))
        if not len(ids):
            continue
        pixels = local[ids, :2] / z[ids, None]
        u = np.rint(pixels[:, 0] * depth_intr["fx"] + depth_intr["cx"]).astype(np.int32)
        v = np.rint(pixels[:, 1] * depth_intr["fy"] + depth_intr["cy"]).astype(np.int32)
        inside = (u >= 0) & (u < width) & (v >= 0) & (v < height)
        ids, u, v = ids[inside], u[inside], v[inside]
        observed = depth[v, u] * .001
        error = np.abs(observed - z[ids])
        tolerance = .04 + .014 * z[ids]
        measured = (observed >= .28) & (observed <= 5.) & (error <= tolerance)
        ids, error, tolerance = ids[measured], error[measured], tolerance[measured]
        if not len(ids):
            continue
        color = optical_points(points[ids], frame["world_from_rgb"])
        front = color[:, 2] > .25
        ids, error, tolerance, color = ids[front], error[front], tolerance[front], color[front]
        if not len(ids):
            continue
        uv = rgb_coordinates(color, rgb_intr)
        rw, rh = rgb_intr["width"], rgb_intr["height"]
        border = np.minimum(np.minimum(uv[:, 0], rw - 1 - uv[:, 0]),
                            np.minimum(uv[:, 1], rh - 1 - uv[:, 1]))
        valid = np.isfinite(uv).all(axis=1) & (border > 1)
        weight = np.zeros(len(points), dtype=np.float32)
        weight[ids[valid]] = (np.clip(border[valid] / 40, .15, 1)
                              * (1. - .75 * error[valid] / tolerance[valid])
                              / np.maximum(color[valid, 2], .4)**2)
        score = weight[faces].min(axis=1)
        candidates = np.flatnonzero(score > best)
        position = np.asarray(frame["world_from_rgb"], dtype=np.float32)[:3, 3]
        ray = position - origin[candidates]
        angle = np.abs(np.einsum("ij,ij->i", ray, normal[candidates])) / np.maximum(np.linalg.norm(ray, axis=1), 1e-9)
        score = score[candidates] * angle
        prefer = (angle >= .15) & (score > best[candidates])
        best[candidates[prefer]] = score[prefer]
        selected[candidates[prefer]] = frame_id
    return selected


class Glb:
    def __init__(self):
        self.data = bytearray()
        self.mesh = []
        self.document = {
            "asset": {"version": "2.0", "generator": "Gemini Livox offline texture"},
            "extensionsUsed": ["KHR_materials_unlit"],
            "scene": 0, "scenes": [{"nodes": [0]}], "nodes": [{"mesh": 0}],
            "meshes": [{"primitives": self.mesh}],
            "buffers": [{"byteLength": 0}],
            "bufferViews": [], "accessors": [], "materials": [], "images": [], "textures": [],
            "samplers": [{"magFilter": 9729, "minFilter": 9729, "wrapS": 33071, "wrapT": 33071}],
        }

    def block(self, value, target=None):
        self.data.extend(b"\0" * (-len(self.data) % 4))
        record = {"buffer": 0, "byteOffset": len(self.data), "byteLength": len(value)}
        if target is not None:
            record["target"] = target
        self.data.extend(value)
        self.document["bufferViews"].append(record)
        return len(self.document["bufferViews"]) - 1

    def accessor(self, data, attribute, component, *, bounds=False, normalized=False):
        target = 34963 if attribute == "SCALAR" else 34962
        item = {"bufferView": self.block(data.tobytes(), target), "componentType": component,
                "count": len(data), "type": attribute}
        if bounds:
            item["min"], item["max"] = data.min(axis=0).tolist(), data.max(axis=0).tolist()
        if normalized:
            item["normalized"] = True
        self.document["accessors"].append(item)
        return len(self.document["accessors"]) - 1

    def primitive(self, positions, faces, *, pixels=None, uv=None, jpeg=None):
        attrs = {"POSITION": self.accessor(positions, "VEC3", 5126, bounds=True)}
        triangles = self.accessor(faces.astype("<u4").ravel(), "SCALAR", 5125)
        pbr = {"metallicFactor": 0, "roughnessFactor": 1}
        if jpeg is None:
            attrs["COLOR_0"] = self.accessor(pixels, "VEC3", 5121, normalized=True)
        else:
            attrs["TEXCOORD_0"] = self.accessor(uv, "VEC2", 5126)
            images = self.document["images"]
            images.append({"bufferView": self.block(jpeg), "mimeType": "image/jpeg"})
            textures = self.document["textures"]
            textures.append({"source": len(images) - 1, "sampler": 0})
            pbr["baseColorTexture"] = {"index": len(textures) - 1}
        materials = self.document["materials"]
        materials.append({"pbrMetallicRoughness": pbr, "doubleSided": True,
                          "extensions": {"KHR_materials_unlit": {}}})
        self.mesh.append({"attributes": attrs, "indices": triangles, "material": len(materials) - 1})

    def encode(self, info):
        self.data.extend(b"\0" * (-len(self.data) % 4))
        self.document["buffers"][0]["byteLength"] = len(self.data)
        self.document["extras"] = info
        json_data = json.dumps(self.document, separators=(",", ":")).encode("utf-8")
        json_data += b" " * (-len(json_data) % 4)
        size = 12 + 8 + len(json_data) + 8 + len(self.data)
        if size >= 2**32:
            raise ValueError("贴图模型过大，请分段采集后再导出。")
        return (struct.pack("<4sII", b"glTF", 2, size) + struct.pack("<I4s", len(json_data), b"JSON")
                + json_data + struct.pack("<I4s", len(self.data), b"BIN\0") + self.data)


def texture_scene(scene):
    folder = scene / "Keyframes"
    manifest_path = folder / "manifest.json"
    if not manifest_path.is_file():
        raise ValueError("这个场景缺少高清关键帧。请用更新后的移动三维建图重新扫描。")
    manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
    if not manifest.get("finished"):
        raise ValueError("请先结束移动三维建图，等待场景保存完成。")
    frames = manifest["frames"]
    if not frames:
        raise ValueError("这个场景没有同步的高清关键帧。")
    metadata = json.loads((scene / "Scene.json").read_text(encoding="utf-8"))
    points, colors, faces = read_mesh(scene / "Scene.ply", metadata["mesh_vertices"])
    cal = manifest["intrinsics"]
    selected = select_views(points, faces, frames, cal, folder)
    used = np.unique(selected[selected >= 0])
    if not len(used):
        raise ValueError("高清照片与网格没有足够的可见重叠，请沿表面补扫后重新贴图。")

    gltf = Glb()
    # Map from the FAST-LIO2 world axes (z up) to glTF axes (y up).
    display_points = np.ascontiguousarray(points[:, (1, 2, 0)] * [-1, 1, -1], dtype="<f4")
    rgb_intr = cal["rgb"]
    for number in [-1, *used]:
        group = faces[selected == number]
        if not len(group):
            continue
        indices, remapped = np.unique(group, return_inverse=True)
        remapped = remapped.reshape(-1, 3)
        if number < 0:
            gltf.primitive(display_points[indices], remapped, pixels=colors[indices])
        else:
            frame = frames[int(number)]
            color = optical_points(points[indices], frame["world_from_rgb"])
            uv = (rgb_coordinates(color, rgb_intr) + .5) / [rgb_intr["width"], rgb_intr["height"]]
            jpeg = (folder / frame["rgb"]).read_bytes()
            if not jpeg.startswith(b"\xff\xd8"):
                raise ValueError("关键帧彩色文件不是原始 JPEG。")
            gltf.primitive(display_points[indices], remapped,
                           uv=np.ascontiguousarray(uv, dtype="<f4"), jpeg=jpeg)

    count = int(np.count_nonzero(selected >= 0))
    info = {"triangles": len(faces), "textured": count, "views": len(used), "recorded": len(frames)}
    glb = gltf.encode(info)

    lo, hi = np.percentile(display_points, (2, 98), axis=0)
    direction = np.asarray(frames[int(used[0])]["world_from_rgb"])[:3, 2]
    info["view"] = {"target": ((lo + hi) / 2).tolist(), "span": float(np.linalg.norm(hi - lo)),
                    "yaw": -float(np.arctan2(direction[1], direction[0])),
                    "pitch": -float(np.arctan2(direction[2], np.hypot(*direction[:2])))}
    with tempfile.TemporaryDirectory(prefix=".texture-", dir=scene) as temporary:
        temp = Path(temporary)
        (temp / "SceneTextured.glb").write_bytes(glb)
        template = TEMPLATE.read_text(encoding="utf-8")
        html = template.replace("__VIEW__", json.dumps(info)).replace(
            "__GLB__", base64.b64encode(glb).decode("ascii"))
        (temp / "纹理预览.html").write_text(html, encoding="utf-8")
        for name in ("SceneTextured.glb", "纹理预览.html"):
            (temp / name).replace(scene / name)
    print(f"完成贴图，{len(used)} 张照片覆盖 {count:,} / {len(faces):,} 个三角面。")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("scene", type=Path)
    args = parser.parse_args()
    try:
        texture_scene(args.scene.resolve(strict=True))
    except (OSError, ValueError, KeyError, cv2.error) as error:
        parser.exit(1, f"{error}\n")


if __name__ == "__main__":
    main()
