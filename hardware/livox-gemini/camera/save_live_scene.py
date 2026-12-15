"""Write a full-resolution scene from one synchronized live fusion frame."""

import base64
from datetime import datetime
import json
from pathlib import Path
import shutil
import tempfile

import cv2
import numpy as np


SCENE_ROOT = Path.home() / "Documents" / "三维场景"
TEMPLATE = Path(__file__).with_name("rgbd_scene_viewer.html")


def payload_bytes(values):
    return base64.b64encode(values.tobytes()).decode("ascii")


def write_ply(path, positions, colors, triangles, frame="Gemini RGB optical frame (x right, y down, z forward)"):
    vertices = np.empty(len(positions), dtype=[
        ("position", "<f4", (3,)), ("color", "u1", (3,)),
    ])
    vertices["position"], vertices["color"] = positions, colors
    faces = np.empty(len(triangles), dtype=[("count", "u1"), ("indices", "<i4", (3,))])
    faces["count"], faces["indices"] = 3, triangles
    header = (
        "ply\nformat binary_little_endian 1.0\n"
        "comment coloured geometry in metres\n"
        f"comment metres, {frame}\n"
        f"element vertex {len(vertices)}\n"
        "property float x\nproperty float y\nproperty float z\n"
        "property uchar red\nproperty uchar green\nproperty uchar blue\n"
        f"element face {len(faces)}\n"
        "property list uchar int vertex_indices\nend_header\n"
    )
    with path.open("wb") as file:
        file.write(header.encode("ascii"))
        vertices.tofile(file)
        faces.tofile(file)


def write_floor_plan(path, lidar):
    """Draw a horizontal LiDAR slice above the estimated floor."""
    if len(lidar) < 100:
        return False

    heights = lidar[:, 2]
    low, high = np.percentile(heights, (2, 35))
    bins = np.arange(low, high + .12, .06)
    density, _ = np.histogram(heights, bins=bins)
    floor = bins[int(density.argmax())] + .03
    bottom, top = .65, 1.90
    band = lidar[(heights >= floor + bottom) & (heights <= floor + top), :2]
    if len(band) < 100:
        return False

    lo, hi = np.percentile(band, (.25, 99.75), axis=0)
    band = band[((band >= lo) & (band <= hi)).all(axis=1)]
    if len(band) < 100 or max(hi - lo) < .10:
        return False

    pixels_per_metre = min(90., 1080. / max(hi - lo))
    columns, rows = np.maximum(1, np.ceil((hi - lo) * pixels_per_metre).astype(int) + 1)
    u, v = np.rint((band - lo) * pixels_per_metre).astype(int).T
    hits = np.zeros((rows, columns), dtype=np.uint32)
    np.add.at(hits, (rows - 1 - v, u), 1)
    shade = (180. * np.clip(np.log1p(hits) / np.log(4), 0., 1.)).astype(np.uint8)
    paper = np.empty((rows + 86, max(360, columns + 48), 3), dtype=np.uint8)
    paper[:] = (246, 249, 252)
    overlay = paper[38:38+rows, 24:24+columns]
    overlay[:] = np.array([246, 249, 252], dtype=np.uint8) - shade[..., None]
    ink = (52, 71, 90)
    cv2.putText(paper, f"LiDAR slice  |  {bottom:.2f}-{top:.2f} m above floor", (24, 24),
                cv2.FONT_HERSHEY_SIMPLEX, .52, ink, 1, cv2.LINE_AA)
    scale_end = 24 + int(round(pixels_per_metre))
    cv2.line(paper, (24, rows+58), (scale_end, rows+58), ink, 2, cv2.LINE_AA)
    cv2.putText(paper, "1 m", (24, rows+76), cv2.FONT_HERSHEY_SIMPLEX, .42, ink, 1, cv2.LINE_AA)
    return cv2.imwrite(str(path), paper)


def remove_mesh_fragments(positions, triangles):
    """Hide isolated surface fragments smaller than 0.005 square metres."""
    from scipy.sparse import coo_matrix
    from scipy.sparse.csgraph import connected_components

    _, weld = np.unique(np.rint(positions * 10_000).astype(np.int32), axis=0, return_inverse=True)
    welded_faces = weld[triangles]
    count = int(weld.max()) + 1
    starts = welded_faces.reshape(-1)
    ends = welded_faces[:, (1, 2, 0)].reshape(-1)
    graph = coo_matrix((np.ones(len(starts), dtype=np.uint8), (starts, ends)), shape=(count, count))
    _, labels = connected_components(graph.tocsr(), directed=False)
    component = labels[welded_faces[:, 0]]
    xyz = positions[triangles]
    face_area = np.linalg.norm(np.cross(xyz[:, 1] - xyz[:, 0], xyz[:, 2] - xyz[:, 0]), axis=1) / 2
    areas = np.bincount(component, weights=face_area)
    keep = (areas[component] >= .005) | (component == areas.argmax())
    return triangles[keep]


def write_viewer(path, positions, colors, triangles, depth_count, rgb, *, world=False,
                 camera_color=None, view_direction=None, show_lidar=False):
    focus = positions[:depth_count] if depth_count else positions
    if world:
        if len(triangles):
            triangles = remove_mesh_fragments(positions[:depth_count], triangles)
        positions = np.ascontiguousarray(positions[:, (1, 2, 0)] * [-1, -1, 1], dtype="<f4")
        bounds = np.percentile(positions[:depth_count] if depth_count else positions, (2, 98), axis=0)
        target = bounds.mean(axis=0)
        distance = max(float(np.linalg.norm(bounds[1] - bounds[0])), .8)
    else:
        target = np.median(focus, axis=0)
        distance = max(float(target[2]), .8)
    if camera_color is not None:
        visible_faces = triangles[camera_color[triangles].all(axis=1)]
        keep = np.concatenate((camera_color, np.ones(len(positions) - depth_count, dtype=bool)))
        index = np.cumsum(keep, dtype=np.int32) - 1
        triangles = index[visible_faces]
        positions, colors = positions[keep], colors[keep]
        depth_count = int(np.count_nonzero(camera_color))
    template = TEMPLATE.read_text(encoding="utf-8")
    if "__SCENE_DATA__" not in template or "__PREVIEW_DATA__" not in template:
        raise ValueError("The offline scene viewer template is incomplete.")
    payload = {
        "positions": payload_bytes(positions),
        "colors": payload_bytes(colors),
        "faces": payload_bytes(triangles.astype("<u4")),
        "indexBits": 32,
        "target": target.tolist(),
        "distance": distance,
        "vertexCount": len(positions),
        "faceCount": len(triangles),
        "depthCount": depth_count,
        "pointCount": len(positions) - depth_count,
        "independentLidar": world,
        "showLidar": show_lidar,
        "title": ("彩色三维网格" if depth_count == len(positions) else
                  "Gemini + Livox 移动三维场景" if world else "Gemini + Livox 三维场景"),
    }
    if view_direction is not None:
        x, y, z = view_direction
        payload["viewAngles"] = [-float(np.arctan2(y, x)), -float(np.arctan2(z, np.hypot(x, y)))]
    ok, fallback = cv2.imencode(".png", cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR))
    if not ok:
        raise ValueError("Could not encode the scene preview.")
    html = template.replace("__SCENE_DATA__", json.dumps(payload, separators=(",", ":"))).replace(
        "__PREVIEW_DATA__", payload_bytes(fallback),
    )
    path.write_text(html, encoding="utf-8")


def save_scene(points, triangles, depth_count, rgb, scan_ns, depth_ns, color_ns):
    stamp = datetime.fromtimestamp(scan_ns // 1_000_000_000).astimezone()
    name = stamp.strftime("场景-%Y%m%d-%H%M%S") + f"-{scan_ns // 1_000_000 % 1000:03d}"
    SCENE_ROOT.mkdir(parents=True, exist_ok=True)
    directory = SCENE_ROOT / name
    pending = Path(tempfile.mkdtemp(prefix=".scene-", dir=SCENE_ROOT))
    try:
        positions = points[:, :3].astype("<f4")
        packed = points[:, 3].view("<u4")
        colors = np.stack((packed >> 16, packed >> 8, packed), axis=1).astype(np.uint8)
        write_ply(pending / "Scene.ply", positions, colors, triangles)
        saved = {
            "captured_at": stamp.isoformat(),
            "frame": "gemini_rgb_optical_frame",
            "unit": "m",
            "geometry_source": "livox" if depth_ns is None else "rgbd_and_livox",
            "depth_vertices": depth_count,
            "livox_points": len(points) - depth_count,
            "mesh_faces": len(triangles),
            "scan_midpoint_ns": scan_ns,
            "corrected_depth_stamp_ns": depth_ns,
            "corrected_rgb_stamp_ns": color_ns,
        }
        (pending / "Scene.json").write_text(json.dumps(saved, ensure_ascii=False, indent=2) + "\n",
                                            encoding="utf-8")
        write_viewer(pending / "Scene.html", positions, colors, triangles, depth_count, rgb)
        pending.rename(directory)
    except BaseException:
        shutil.rmtree(pending)
        raise
    return directory / "Scene.html"
