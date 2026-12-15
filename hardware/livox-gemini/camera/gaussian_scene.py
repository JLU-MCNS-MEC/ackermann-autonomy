"""Train a Brush Gaussian scene from a completed Gemini/Livox map."""
import argparse
import json
import os
from pathlib import Path
import subprocess
import tempfile

import cv2
import numpy as np

from offline_texture import VERTEX, camera_matrix
from gaussian_view import write_preview

BRUSH = Path(__file__).resolve().parents[1] / "vendor/brush-0.3.0/brush_app"
FIELDS = ["x", "y", "z", "red", "green", "blue"]


def seed_points(path):
    with path.open("rb") as stream:
        header = []
        while len(header) < 64:
            line = stream.readline().decode("ascii").strip()
            if line == "end_header":
                break
            header.append(line)
        else:
            raise ValueError("无法识别场景点云文件头。")
        start = next(i for i, line in enumerate(header) if line.startswith("element vertex "))
        if "format binary_little_endian 1.0" not in header or [
                line.split()[-1] for line in header[start+1:start+7]] != FIELDS:
            raise ValueError("场景顶点格式不受支持。")
        count = int(header[start].split()[-1])
        vertices = np.memmap(path, dtype=VERTEX, mode="r", offset=stream.tell(), shape=(count,))
        indices = np.random.default_rng(42).choice(count, min(count, 200000), replace=False)
        return vertices[indices].copy()


def prepare(scene, dataset):
    folder = scene / "Keyframes"
    manifest = json.loads((folder / "manifest.json").read_text())
    if not manifest.get("finished") or not manifest.get("frames"):
        raise ValueError("请先结束移动建图并保存 RGB 关键帧。")
    k = manifest["intrinsics"]["rgb"]
    matrix = camera_matrix(k)
    size = (k["width"], k["height"])
    distortion = np.array(k["distortion_k1_k2_p1_p2_k3_k4_k5_k6"])
    rect, _ = cv2.getOptimalNewCameraMatrix(matrix, distortion, size, 0, size)
    maps = cv2.initUndistortRectifyMap(matrix, distortion, None, rect, size, cv2.CV_16SC2)
    vertices = seed_points(scene / "Scene.ply")
    visible = np.zeros(len(vertices), dtype=bool)
    frames = []
    for i, frame in enumerate(manifest["frames"]):
        image = cv2.imread(str(folder / frame["rgb"]))
        if image is None or image.shape[:2] != size[::-1]:
            raise ValueError(f"关键帧尺寸不匹配：{frame['rgb']}")
        image = cv2.remap(image, *maps, cv2.INTER_LINEAR)
        name = f"rgb-{i:06d}.jpg"
        if not cv2.imwrite(str(dataset / name), image, [cv2.IMWRITE_JPEG_QUALITY, 96]):
            raise OSError("无法保存去畸变图像。")
        pose = np.asarray(frame["world_from_rgb"])
        camera = (vertices["xyz"] - pose[:3, 3]) @ pose[:3, :3]
        x, y, z = camera.T
        visible |= ((z > .15) & (x*rect[0, 0] > -rect[0, 2]*z)
                    & (x*rect[0, 0] < (size[0]-rect[0, 2])*z)
                    & (y*rect[1, 1] > -rect[1, 2]*z)
                    & (y*rect[1, 1] < (size[1]-rect[1, 2])*z))
        frames.append(dict(file_path=name, transform_matrix=(pose @ np.diag([1,-1,-1,1])).tolist()))
    vertices = vertices[visible]
    if not len(vertices):
        raise ValueError("关键帧视野内没有可初始化的几何点。")
    with (dataset / "init.ply").open("wb") as file:
        header = ["ply", "format binary_little_endian 1.0", f"element vertex {len(vertices)}"]
        header += [f"property {kind} {key}" for key, kind in zip(FIELDS, ["float"]*3+["uchar"]*3)]
        file.write(("\n".join(header) + "\nend_header\n").encode())
        vertices.tofile(file)
    meta = dict(w=size[0], h=size[1], fl_x=rect[0,0], fl_y=rect[1,1], cx=rect[0,2],
                cy=rect[1,2], frames=frames, ply_file_path="init.ply")
    (dataset / "transforms.json").write_text(json.dumps(meta))
    return len(frames), len(vertices)


def train(scene):
    output = scene / "高斯泼溅"
    output.mkdir(exist_ok=True)
    model = output / "SceneGaussian.ply"
    if model.is_file():
        return model
    with tempfile.TemporaryDirectory(dir=output, prefix=".train-") as work:
        dataset = Path(work) / "dataset"
        dataset.mkdir()
        count, seeds = prepare(scene, dataset)
        steps = min(15000, max(1500, count*100))
        print(f"训练 {count} 个 RGB 视角，{seeds} 个初始几何点，{steps} 步。", flush=True)
        with (output / "训练.log").open("w") as log:
            subprocess.run([str(BRUSH), str(dataset), "--total-steps", str(steps),
                            "--max-resolution", "1280", "--max-splats", "350000",
                            "--sh-degree", "1", "--export-every", str(steps),
                            "--export-path", work, "--export-name", model.name],
                           check=True, stdout=log, stderr=subprocess.STDOUT)
        result = Path(work) / model.name
        with result.open("rb") as file:
            header = file.read(2048).split(b"end_header")[0]
        if not all(key in header for key in (b"opacity", b"scale_0", b"rot_0", b"f_dc_0")):
            raise ValueError("训练器未生成有效的高斯模型。")
        os.replace(result, model)
    return model


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("scene", type=Path)
    args = parser.parse_args()
    scene = args.scene.resolve()
    model = train(scene)
    html = model.parent / "高斯预览.html"
    inputs = (model, scene / "Keyframes/manifest.json", Path(__file__).with_name("gaussian_view.py"),
              Path(__file__).with_name("gaussian_viewer.html"))
    if not html.is_file() or not html.stat().st_size or any(
            source.stat().st_mtime_ns > html.stat().st_mtime_ns for source in inputs):
        with tempfile.TemporaryDirectory(dir=model.parent) as temp:
            preview = Path(temp) / html.name
            write_preview(scene, model, preview)
            os.replace(preview, html)
    print(html)
