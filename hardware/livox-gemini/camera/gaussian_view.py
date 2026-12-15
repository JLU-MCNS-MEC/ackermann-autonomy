"""Embed trained Brush splats in an offline viewer at the capture viewpoint."""
import base64
import json
from pathlib import Path
import cv2
import numpy as np
from scipy.spatial.transform import Rotation
from offline_texture import camera_matrix


def write_preview(scene, model, output):
    manifest = json.loads((scene / "Keyframes/manifest.json").read_text())
    k = manifest["intrinsics"]["rgb"]
    width, height = k["width"], k["height"]
    size = (width, height)
    rect, _ = cv2.getOptimalNewCameraMatrix(camera_matrix(k), np.array(
        k["distortion_k1_k2_p1_p2_k3_k4_k5_k6"]), size, 0, size)
    with model.open("rb") as stream:
        fields = []
        for _ in range(100):
            line = stream.readline().decode("ascii").strip()
            if line.startswith("element vertex "):
                count = int(line.split()[-1])
            if line.startswith("property float "):
                fields.append((line.split()[-1], "<f4"))
            if line == "end_header":
                break
        data = np.fromfile(stream, dtype=fields, count=count)
    def columns(keys):
        return np.column_stack([data[key] for key in keys])
    xyz = columns("xyz")
    rotation = Rotation.from_quat(columns(["rot_1", "rot_2", "rot_3", "rot_0"])).as_matrix()
    scale = np.exp(columns([f"scale_{i}" for i in range(3)]))
    axes = (rotation * scale[:, None, :]).transpose(0, 2, 1).reshape(-1, 9)
    dc = .5 + .28209479 * columns([f"f_dc_{i}" for i in range(3)])
    opacity = 1 / (1 + np.exp(-np.clip(data["opacity"], -70, 70)))
    sh = columns([f"f_rest_{i}" for i in range(9)])
    packed = np.column_stack((xyz, axes, dc, opacity, sh)).astype("<f4")
    pose = np.array(manifest["frames"][0]["world_from_rgb"], dtype=float)
    cx, cy = rect[0, 2], rect[1, 2]
    # Optical +Y points down. Only the old inverted mount maps it toward world +Z.
    if pose[2, 1] > 0:
        pose[:3, :2] *= -1
        cx, cy = width - 1 - cx, height - 1 - cy
    z = ((xyz - pose[:3, 3]) @ pose[:3, 2])
    focus = float(np.median(z[z > .1])) if (z > .1).any() else 1.
    params = dict(pose=pose.tolist(), focus=focus, size=size, count=count,
                  k=[rect[0,0], rect[1,1], cx, cy])
    template = Path(__file__).with_name("gaussian_viewer.html").read_text()
    html = template.replace("__CAMERA__", json.dumps(params)).replace(
        "__SPLATS__", base64.b64encode(packed.tobytes()).decode())
    output.write_text(html)
