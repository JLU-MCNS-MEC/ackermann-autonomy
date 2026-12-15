import argparse
import base64
import io
import json
import math
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw, ImageFont

parser = argparse.ArgumentParser(description="Reconstruct a Gemini Pro RGB-D scene.")
parser.add_argument("capture", type=Path)
parser.add_argument("--backend", choices=("opencl", "cpu"), default="opencl")
args = parser.parse_args()
capture = args.capture
metadata = json.loads((capture / "depth-capture.json").read_text())
calibration = json.loads((capture / "gemini-factory-calibration.json").read_text())
kd = calibration["depth_intrinsics"]
kc = calibration["rgb_intrinsics"]
width, height = metadata["width"], metadata["height"]
cw, ch = metadata["color_width"], metadata["color_height"]
if (width, height) != (kd["width"], kd["height"]) or (cw, ch) != (kc["width"], kc["height"]):
    raise SystemExit("Capture resolutions do not match the stored calibration.")
if calibration["mirrored"] or np.any(kd["distortion_k1_k2_p1_p2_k3_k4_k5_k6"]):
    raise SystemExit("This capture requires depth rectification.")

data = (capture / "color-native.bin").read_bytes()
if metadata["color_format"] == 5:
    color = np.array(Image.open(io.BytesIO(data)).convert("RGB"))
elif metadata["color_format"] == 0:
    yuyv = np.frombuffer(data, dtype=np.uint8).reshape(ch, cw // 2, 4)
    pixels = np.empty((ch, cw, 3), dtype=np.uint8)
    pixels[:, ::2, 0], pixels[:, 1::2, 0] = yuyv[:, :, 0], yuyv[:, :, 2]
    pixels[:, ::2, 1] = pixels[:, 1::2, 1] = yuyv[:, :, 1]
    pixels[:, ::2, 2] = pixels[:, 1::2, 2] = yuyv[:, :, 3]
    color = np.array(Image.fromarray(pixels, "YCbCr").convert("RGB"))
else:
    raise SystemExit("Unsupported RGB frame format.")
if color.shape != (ch, cw, 3):
    raise SystemExit("Decoded RGB image has unexpected dimensions.")

depth_raw = np.fromfile(capture / "depth-native.u16", dtype="<u2").reshape(height, width)
def cpu_geometry(depth_raw, color):
    z = depth_raw.astype(np.float32) * metadata["scale_mm"] / 1000
    rows, columns = np.indices(z.shape)
    in_range = (depth_raw > 0) & (depth_raw < 65535) & (z > 0.25) & (z < 10)
    xyz = np.stack(((columns - kd["cx"])*z/kd["fx"], (rows - kd["cy"])*z/kd["fy"], z), axis=-1)
    depth_rows, depth_cols = np.nonzero(in_range)
    points = xyz[depth_rows, depth_cols]
    rotation = np.array(calibration["depth_to_rgb_rotation_row_major"]).reshape(3, 3)
    translation = np.array(calibration["depth_to_rgb_translation_mm"]) / 1000
    rgb_xyz = points @ rotation.T + translation

    with np.errstate(divide="ignore", invalid="ignore"):
        x, y = rgb_xyz[:, 0] / rgb_xyz[:, 2], rgb_xyz[:, 1] / rgb_xyz[:, 2]
        radius = x*x + y*y
        k1, k2, p1, p2, k3, k4, k5, k6 = kc["distortion_k1_k2_p1_p2_k3_k4_k5_k6"]
        radial = (1+k1*radius+k2*radius**2+k3*radius**3) / (1+k4*radius+k5*radius**2+k6*radius**3)
        u = kc["fx"]*(x*radial + 2*p1*x*y + p2*(radius+2*x*x)) + kc["cx"]
        v = kc["fy"]*(y*radial + p1*(radius+2*y*y) + 2*p2*x*y) + kc["cy"]

    inside = (rgb_xyz[:, 2] > 0.1) & np.isfinite(u) & np.isfinite(v) & (u >= 0) & (u < cw-1) & (v >= 0) & (v < ch-1)
    depth_rows, depth_cols = depth_rows[inside], depth_cols[inside]
    u, v, rgb_z = u[inside], v[inside], rgb_xyz[inside, 2]
    bins = np.rint(v).astype(int)*cw + np.rint(u).astype(int)
    closest = np.full(ch*cw, np.inf)
    np.minimum.at(closest, bins, rgb_z)
    visible = rgb_z <= closest[bins] + 0.025
    u, v, depth_rows, depth_cols = u[visible], v[visible], depth_rows[visible], depth_cols[visible]
    if len(u) < 1000:
        raise SystemExit("Insufficient visible RGB and depth overlap.")
    x0, y0 = u.astype(int), v.astype(int)
    du, dv = (u-x0)[:, None], (v-y0)[:, None]
    rgb_values = (
        color[y0, x0]*(1-du)*(1-dv) + color[y0, x0+1]*du*(1-dv)
        + color[y0+1, x0]*(1-du)*dv + color[y0+1, x0+1]*du*dv
    ).round().clip(0, 255).astype(np.uint8)

    colored = np.zeros((height, width, 3), dtype=np.uint8)
    colored[depth_rows, depth_cols] = rgb_values
    has_color = np.zeros((height, width), dtype=bool)
    has_color[depth_rows, depth_cols] = True

    def mesh(stride):
        chosen = has_color[::stride, ::stride]
        vertices = xyz[::stride, ::stride][chosen].astype("<f4")
        vertex_colors = colored[::stride, ::stride][chosen]
        index = np.full(chosen.shape, -1, dtype=np.int32)
        index[chosen] = np.arange(len(vertices), dtype=np.int32)
        a, b = index[:-1, :-1], index[:-1, 1:]
        c, d = index[1:, :-1], index[1:, 1:]
        faces = np.concatenate((np.stack((a, c, b), axis=-1).reshape(-1, 3),
                                np.stack((c, d, b), axis=-1).reshape(-1, 3)))
        faces = faces[(faces >= 0).all(axis=1)]
        spans = vertices[faces, 2]
        faces = faces[np.ptp(spans, axis=1) < 0.035 + 0.026*np.min(spans, axis=1)]
        return vertices, vertex_colors, faces
    return mesh, int(in_range.sum())


gpu = None
if args.backend == "opencl":
    from rgbd_opencl import GpuScene

    gpu = GpuScene(depth_raw, color, metadata["scale_mm"], calibration)
    mesh = gpu.mesh
    valid_depth_count = gpu.valid_depth_count
else:
    mesh, valid_depth_count = cpu_geometry(depth_raw, color)

vertices, vertex_colors, faces = mesh(1)
vertex_records = np.empty(len(vertices), dtype=[
    ("x", "<f4"), ("y", "<f4"), ("z", "<f4"), ("red", "u1"), ("green", "u1"), ("blue", "u1")
])
for index, name in enumerate(("x", "y", "z")):
    vertex_records[name] = vertices[:, index]
for index, name in enumerate(("red", "green", "blue")):
    vertex_records[name] = vertex_colors[:, index]
face_records = np.empty(len(faces), dtype=[("size", "u1"), ("indices", "<i4", (3,))])
face_records["size"] = 3
face_records["indices"] = faces
header = f"""ply
format binary_little_endian 1.0
comment Orbbec Gemini Pro single-view RGB-D reconstruction
comment coordinates in metres, x right, y down, z forward
element vertex {len(vertices)}
property float x
property float y
property float z
property uchar red
property uchar green
property uchar blue
element face {len(faces)}
property list uchar int vertex_indices
end_header
"""
with (capture / "RGBD-Scene.ply").open("wb") as file:
    file.write(header.encode("ascii"))
    vertex_records.tofile(file)
    face_records.tofile(file)

stride = max(2, math.ceil(math.sqrt(width * height / 64000)))
preview_xyz, preview_rgb, preview_triangles = mesh(stride)
target = np.median(preview_xyz, axis=0)
distance = max(float(target[2]), 0.8)
geometry = (preview_xyz - target) * np.array([1, -1, -1])
yaw, pitch = 0.12, -0.07
sy, cy, sx, cx = math.sin(yaw), math.cos(yaw), math.sin(pitch), math.cos(pitch)
rotate_y = np.array([[cy, 0, sy], [0, 1, 0], [-sy, 0, cy]])
rotate_x = np.array([[1, 0, 0], [0, cx, -sx], [0, sx, cx]])
view = geometry @ rotate_y.T @ rotate_x.T
view[:, 2] -= distance
resolution = (1000, 670)
image = Image.new("RGB", resolution, "#101923")
draw = ImageDraw.Draw(image)
focal = 575
valid_view = view[:, 2] < -0.1
indices = np.where(valid_view)[0]
indices = indices[np.argsort(view[indices, 2])]
screen = (view[indices, :2] * np.array([1, -1]) / -view[indices, 2, None]) * focal + np.array([500, 356])
for location, pixel in zip(screen, preview_rgb[indices]):
    x, y = location
    draw.rectangle((x-2, y-2, x+2, y+2), fill=tuple(pixel))
font = "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf"
draw.rounded_rectangle((20, 17, 585, 87), radius=10, fill="#172637")
draw.text((34, 22), "Gemini Pro | RGB-D scene", font=ImageFont.truetype(font, 27), fill="#f4f7fa")
draw.text((35, 61), f"{len(vertices):,} measured points  •  {len(faces):,} surface triangles", font=ImageFont.truetype(font, 14), fill="#bdd0de")
preview = capture / "RGBD-Scene-Preview.png"
image.save(preview)

def encoded(values):
    return base64.b64encode(values.tobytes()).decode("ascii")

payload = {
    "positions": encoded(preview_xyz),
    "colors": encoded(preview_rgb),
    "faces": encoded(preview_triangles.astype("<u2")),
    "target": target.tolist(),
    "distance": distance,
    "vertexCount": len(vertices),
    "faceCount": len(faces),
}
template = Path(__file__).with_name("rgbd_scene_viewer.html").read_text()
html = template.replace("__SCENE_DATA__", json.dumps(payload, separators=(",", ":"))).replace(
    "__PREVIEW_DATA__", base64.b64encode(preview.read_bytes()).decode("ascii")
)
(capture / "RGBD-Scene.html").write_text(html)
print(json.dumps({
    "colored_vertices": len(vertices), "mesh_faces": len(faces),
    "viewer_vertices": len(preview_xyz), "viewer_faces": len(preview_triangles),
    "color_fraction_of_valid_depth": len(vertices) / valid_depth_count,
    "backend": args.backend,
    "gpu": gpu.device_name if gpu else None,
    "gpu_kernel_ms": gpu.kernel_ms if gpu else {},
    "meters": True,
}, indent=2))
