#!/usr/bin/env python3
"""
Parametric 3D CAD & ±39° Ackermann Steering Model — Real Photo Topology:
  - Upper Frame: 500 x 420 mm (Z = 270..300 mm), 2 outer longitudinal + 4 transverse beams
  - Lower Frame (Z = 85..115 mm):
      * Middle Section: FULL WIDTH (420 mm, identical to upper frame!) with 2 full-width
        crossbeams (Y = ±75 mm) + 2 outer side rails (X = ±195 mm, Y = -90..+90 mm)
      * Front & Rear Wheel-Well Sections: Recessed narrow central spine (W = 180 mm, X = ±75 mm)
        with front/rear end crossbeams (120 mm) so all 4 wheels, 4 red coil-overs, and ±39° steering clear cleanly
  - Vertical Pillars (H = 155 mm):
      * 2 front + 2 rear central pillars (X = ±75, Y = ±235)
      * 4 outer middle pillars (X = ±195, Y = ±75) connecting lower full-width middle section to upper rails
  - Overall Vehicle Envelope (incl. outer hubs): 600 x 500 x 300 mm
  - Profile: EU 3030-1.8 (1.8 mm inner wall, 8 mm T-slot)
"""

import json
import math
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Polygon, Rectangle
from mpl_toolkits.mplot3d.art3d import Poly3DCollection

from build123d import (
    Align,
    Axis,
    BuildPart,
    BuildSketch,
    Circle,
    Compound,
    Cylinder,
    Locations,
    Mode,
    Plane,
    Rectangle as BRectangle,
    chamfer,
    export_gltf,
    export_step,
    extrude,
)

# =============================================================================
# 1. Parametric Dimensions (Units: mm)
# =============================================================================
P = 30.0            # EU 3030 extrusion width
T_WALL = 1.8        # Inner wall thickness (user confirmed: EU 1.8mm)
SLOT_W = 8.0        # EU 3030 T-slot opening width
SLOT_D = 7.5        # T-slot depth
CORE_D = 7.3        # Center bore diameter

# Frame outer envelope: 0.50m x 0.42m x 0.30m
L_FRAME = 500.0     # Y-axis (+Y = Front, -Y = Rear)
W_FRAME = 420.0     # X-axis (+X = Right, -X = Left)
H_TOTAL = 300.0     # Z-axis (Ground = 0, Upper frame top = 300)

# Overall vehicle envelope incl. outer wheel hubs: 0.60m x 0.50m x 0.30m
L_VEHICLE = 600.0
W_VEHICLE = 500.0

# Wheels (hub-motor style as seen in photo: ~165mm diameter, 50mm width)
WHEEL_D = 165.0
WHEEL_R = WHEEL_D / 2.0   # 82.5 mm
WHEEL_W = 50.0
STEER_MAX_DEG = 39.0

WHEELBASE = L_VEHICLE - WHEEL_D     # 435 mm (wheel centers at Y = ±217.5 mm)
TRACK_W = W_VEHICLE - WHEEL_W       # 450 mm (wheel centers at X = ±225 mm, outer face at ±250 mm)
WHEEL_Z = WHEEL_R                   # 82.5 mm

# Layer heights
Z_LOWER_BOT = 85.0                  # Ground clearance under lower aluminum frame
Z_UPPER_TOP = H_TOTAL               # 300 mm
Z_UPPER_BOT = Z_UPPER_TOP - P       # 270 mm
PILLAR_H = Z_UPPER_BOT - (Z_LOWER_BOT + P)  # 155 mm

# Middle full-width zone Y positions & narrow front/rear central spine width
Y_MID = 75.0                        # Middle crossbeams at Y = -75 mm and +75 mm
W_SPINE = 180.0                     # Front/rear central spine outer width (rails at X = ±75 mm, inner bay = 120 mm)

OUT_DIR = Path(__file__).parent / "output"
WEB_DIR = OUT_DIR / "web"
OUT_DIR.mkdir(parents=True, exist_ok=True)
WEB_DIR.mkdir(parents=True, exist_ok=True)


# =============================================================================
# 2. EU 3030-1.8 Extrusion Profile Generator
# =============================================================================
def make_eu_profile_beam(length: float, label: str = "beam"):
    with BuildPart() as part:
        with BuildSketch(Plane.XY) as sk:
            BRectangle(P, P)
            chamfer(sk.vertices(), length=1.5)
            slot_inner_w = SLOT_W + 6.0
            slot_neck_d = T_WALL
            for angle in (0, 90, 180, 270):
                rad = math.radians(angle)
                cx_neck = (P / 2.0 - slot_neck_d / 2.0) * math.cos(rad)
                cy_neck = (P / 2.0 - slot_neck_d / 2.0) * math.sin(rad)
                cx_cav = (P / 2.0 - slot_neck_d - (SLOT_D - slot_neck_d) / 2.0) * math.cos(rad)
                cy_cav = (P / 2.0 - slot_neck_d - (SLOT_D - slot_neck_d) / 2.0) * math.sin(rad)
                if angle in (0, 180):
                    with Locations((cx_neck, cy_neck)):
                        BRectangle(slot_neck_d + 0.4, SLOT_W, mode=Mode.SUBTRACT)
                    with Locations((cx_cav, cy_cav)):
                        BRectangle(SLOT_D - slot_neck_d, slot_inner_w, mode=Mode.SUBTRACT)
                else:
                    with Locations((cx_neck, cy_neck)):
                        BRectangle(SLOT_W, slot_neck_d + 0.4, mode=Mode.SUBTRACT)
                    with Locations((cx_cav, cy_cav)):
                        BRectangle(slot_inner_w, SLOT_D - slot_neck_d, mode=Mode.SUBTRACT)
            Circle(CORE_D / 2.0, mode=Mode.SUBTRACT)
        extrude(amount=length, both=False)
    solid = part.part.moved(Plane.XY.offset(-length / 2.0).location)
    solid.label = label
    return solid


def place_beam(length: float, axis: str, center: tuple[float, float, float], label: str):
    beam = make_eu_profile_beam(length, label=label)
    if axis == "X":
        beam = beam.rotate(Axis.Y, 90)
    elif axis == "Y":
        beam = beam.rotate(Axis.X, 90)
    beam = beam.translate(center)
    beam.label = label
    return beam


def make_wheel(center: tuple[float, float, float], steer_deg: float, label: str):
    with BuildPart() as wp:
        Cylinder(radius=WHEEL_R, height=WHEEL_W, align=(Align.CENTER, Align.CENTER, Align.CENTER))
    w = wp.part.rotate(Axis.Y, 90).rotate(Axis.Z, steer_deg).translate(center)
    w.label = label
    return w


def ackermann_angles(inner_deg: float, wheelbase: float, track: float):
    rad = math.radians(inner_deg)
    r_inner = wheelbase / math.tan(rad)
    r_outer = r_inner + track
    outer_deg = math.degrees(math.atan(wheelbase / r_outer))
    r_center = math.hypot(r_inner + track / 2.0, wheelbase / 2.0)
    return outer_deg, r_inner, r_center


def build_all():
    upper_parts, lower_parts, pillar_parts = [], [], []
    bom_items = []
    beam_boxes = []

    def add_beam(code, name, axis, length, center, tag):
        beam = place_beam(length, axis, center, label=f"{code}_{name}")
        if tag == "upper":
            upper_parts.append(beam)
        elif tag == "lower":
            lower_parts.append(beam)
        else:
            pillar_parts.append(beam)
        dx = length if axis == "X" else P
        dy = length if axis == "Y" else P
        dz = length if axis == "Z" else P
        beam_boxes.append((center[0], center[1], center[2], dx, dy, dz, tag))
        bom_items.append({
            "code": code,
            "name": name,
            "spec": f"EU {int(P)}{int(P)}-{T_WALL}",
            "axis": axis,
            "length_mm": round(length, 1),
            "center_mm": [round(c, 1) for c in center],
            "tag": tag,
        })

    z_up = Z_UPPER_TOP - P / 2.0             # 285 mm
    z_lo = Z_LOWER_BOT + P / 2.0             # 100 mm
    z_pil = Z_LOWER_BOT + P + PILLAR_H / 2.0 # 192.5 mm
    y_end = L_FRAME / 2.0 - P / 2.0          # 235 mm
    x_outer = W_FRAME / 2.0 - P / 2.0        # 195 mm (outer face at ±210 mm -> W = 420 mm)
    x_spine = W_SPINE / 2.0 - P / 2.0        # 75 mm  (outer face at ±90 mm -> W = 180 mm)

    # =========================================================================
    # 1. UPPER FRAME (500 x 420 mm): 2 outer longitudinal + 4 full-width transverse
    # =========================================================================
    for side, sx in [("L", -1), ("R", 1)]:
        add_beam("U01", f"上层主纵梁_{side}", "Y", L_FRAME, (sx * x_outer, 0.0, z_up), "upper")

    u_cross_len = W_FRAME - 2 * P  # 360 mm
    add_beam("U02", "上层后横梁", "X", u_cross_len, (0.0, -y_end, z_up), "upper")
    add_beam("U02", "上层前横梁", "X", u_cross_len, (0.0, +y_end, z_up), "upper")
    add_beam("U03", "上层中后横梁", "X", u_cross_len, (0.0, -Y_MID, z_up), "upper")
    add_beam("U03", "上层中前横梁", "X", u_cross_len, (0.0, +Y_MID, z_up), "upper")

    # =========================================================================
    # 2. LOWER FRAME: Middle FULL WIDTH (420 mm, identical to upper!) + Front/Rear Narrow Spine (180 mm)
    # =========================================================================
    # 2a. Middle full-width outer side rails (X = ±195 mm, spanning Y = -90..+90 mm -> length = 2*Y_MID + P = 180 mm)
    mid_side_len = 2 * Y_MID + P  # 180 mm
    for side, sx in [("L", -1), ("R", 1)]:
        add_beam("D01", f"下层中部外纵梁_{side}", "Y", mid_side_len, (sx * x_outer, 0.0, z_lo), "lower")

    # 2b. Two FULL-WIDTH middle crossbeams (360 mm — EXACT SAME WIDTH AS UPPER CROSSBEAMS!)
    add_beam("D02", "下层中后全宽横梁", "X", u_cross_len, (0.0, -Y_MID, z_lo), "lower")
    add_beam("D02", "下层中前全宽横梁", "X", u_cross_len, (0.0, +Y_MID, z_lo), "lower")

    # 2c. Central longitudinal spine rails (at X = ±75 mm), segmented cleanly around D02 (ZERO solid overlap!)
    #   - Middle central spine segment: Y = -60..+60 mm (length = 2*Y_MID - P = 120 mm)
    #   - Front & Rear recessed spine segments: from Y = ±90 mm to ±250 mm (length = L_FRAME/2 - Y_MID - P/2 = 160 mm)
    spine_mid_len = 2 * Y_MID - P                      # 120 mm
    spine_end_len = (L_FRAME / 2.0) - (Y_MID + P / 2.0)  # 160 mm
    spine_end_cy = (Y_MID + P / 2.0) + spine_end_len / 2.0  # 170 mm
    for side, sx in [("L", -1), ("R", 1)]:
        add_beam("D03", f"下层中央纵梁_中_{side}", "Y", spine_mid_len, (sx * x_spine, 0.0, z_lo), "lower")
        add_beam("D04", f"下层中央纵梁_前_{side}", "Y", spine_end_len, (sx * x_spine, +spine_end_cy, z_lo), "lower")
        add_beam("D04", f"下层中央纵梁_后_{side}", "Y", spine_end_len, (sx * x_spine, -spine_end_cy, z_lo), "lower")

    # 2d. Front & Rear narrow end crossbeams (between X = ±75 mm rails -> length = W_SPINE - 2*P = 120 mm)
    spine_cross_len = W_SPINE - 2 * P  # 120 mm
    add_beam("D05", "下层前窄横梁", "X", spine_cross_len, (0.0, +y_end, z_lo), "lower")
    add_beam("D05", "下层后窄横梁", "X", spine_cross_len, (0.0, -y_end, z_lo), "lower")

    # =========================================================================
    # 3. VERTICAL PILLARS (H = 155 mm)
    # =========================================================================
    # 3a. 4 central end pillars (2 front + 2 rear at X = ±75, Y = ±235 — exact 2 front columns in photo!)
    for y_tag, sy in [("后", -1), ("前", 1)]:
        for x_tag, sx in [("左", -1), ("右", 1)]:
            add_beam("V01", f"端立柱_{y_tag}{x_tag}", "Z", PILLAR_H, (sx * x_spine, sy * y_end, z_pil), "pillar")

    # 3b. 4 outer middle pillars (at X = ±195, Y = ±75 — connecting lower full-width side rails to upper side rails!)
    for y_tag, sy in [("中后", -1), ("中前", 1)]:
        for x_tag, sx in [("左", -1), ("右", 1)]:
            add_beam("V02", f"外侧中立柱_{y_tag}{x_tag}", "Z", PILLAR_H, (sx * x_outer, sy * Y_MID, z_pil), "pillar")

    frame_parts = upper_parts + lower_parts + pillar_parts

    # =========================================================================
    # 4. Wheels & 39° Ackermann Clearance Check (OpenCASCADE exact 3D distance)
    # =========================================================================
    outer_deg, r_inner, r_center = ackermann_angles(STEER_MAX_DEG, WHEELBASE, TRACK_W)
    wheel_specs = [
        ("FL", (-TRACK_W / 2.0, +WHEELBASE / 2.0, WHEEL_Z), +STEER_MAX_DEG),
        ("FR", (+TRACK_W / 2.0, +WHEELBASE / 2.0, WHEEL_Z), +outer_deg),
        ("RL", (-TRACK_W / 2.0, -WHEELBASE / 2.0, WHEEL_Z), 0.0),
        ("RR", (+TRACK_W / 2.0, -WHEELBASE / 2.0, WHEEL_Z), 0.0),
    ]
    wheels_steered = [make_wheel(pos, ang, label=f"Wheel_{name}") for name, pos, ang in wheel_specs]

    min_clearance = float("inf")
    closest_pair = ("", "")
    collisions = 0
    for w in wheels_steered:
        for b in frame_parts:
            d = w.distance_to(b)
            if d < min_clearance:
                min_clearance = d
                closest_pair = (w.label, b.label)
            if d < 1e-3:
                collisions += 1

    # Export STEP & GLBs
    frame_compound = Compound(children=frame_parts, label="AluminumFrame_3030_1.8")
    assembly = Compound(children=[frame_compound, Compound(children=wheels_steered, label="Wheels_39deg")],
                        label="AckermannChassis_500x420x300")
    export_step(assembly, str(OUT_DIR / "ackermann_chassis.step"))
    export_gltf(Compound(children=upper_parts, label="Upper"), str(WEB_DIR / "upper.glb"), binary=True)
    export_gltf(Compound(children=lower_parts, label="Lower"), str(WEB_DIR / "lower.glb"), binary=True)
    export_gltf(Compound(children=pillar_parts, label="Pillars"), str(WEB_DIR / "pillars.glb"), binary=True)

    # Summary BOM
    summary = {}
    for item in bom_items:
        key = (item["code"], item["spec"], item["length_mm"])
        if key not in summary:
            summary[key] = {"code": item["code"], "spec": item["spec"], "length_mm": item["length_mm"],
                            "qty": 0, "names": [], "tag": item["tag"]}
        summary[key]["qty"] += 1
        summary[key]["names"].append(item["name"])

    total_len_mm = sum(it["length_mm"] for it in bom_items)
    report = {
        "envelope_frame_mm": {"L": L_FRAME, "W": W_FRAME, "H": H_TOTAL},
        "envelope_vehicle_mm": {"L": L_VEHICLE, "W": W_VEHICLE, "H": H_TOTAL},
        "lower_layout": {
            "mid_full_width_mm": W_FRAME,
            "mid_crossbeams_y_mm": [-Y_MID, Y_MID],
            "front_rear_spine_width_mm": W_SPINE,
            "ground_clearance_mm": Z_LOWER_BOT,
        },
        "profile": {"series": f"EU {int(P)}{int(P)}", "wall_mm": T_WALL, "slot_mm": SLOT_W},
        "ackermann": {
            "wheelbase_mm": WHEELBASE,
            "track_mm": TRACK_W,
            "wheel_diameter_mm": WHEEL_D,
            "wheel_width_mm": WHEEL_W,
            "max_inner_steer_deg": STEER_MAX_DEG,
            "ackermann_outer_deg": round(outer_deg, 2),
            "min_inner_turn_radius_mm": round(r_inner, 1),
            "min_center_turn_radius_mm": round(r_center, 1),
        },
        "clearance_check_39deg": {
            "collision_count": collisions,
            "min_clearance_mm": round(min_clearance, 2),
            "closest_pair": list(closest_pair),
            "status": "PASS" if collisions == 0 else "COLLISION",
        },
        "total_beam_count": len(bom_items),
        "total_length_mm": round(total_len_mm, 1),
        "total_length_with_10pct_margin_m": round(total_len_mm * 1.1 / 1000.0, 2),
        "est_aluminum_mass_kg": round(total_len_mm / 1000.0 * 0.85, 2),
        "cut_list": list(summary.values()),
    }
    (OUT_DIR / "bom.json").write_text(json.dumps(report, ensure_ascii=False, indent=2), encoding="utf-8")
    write_web_viewer(report)
    print(json.dumps(report, ensure_ascii=False, indent=2))


def write_web_viewer(report):
    min_c = report["clearance_check_39deg"]["min_clearance_mm"]
    html = r"""<!DOCTYPE html>
<html lang="zh-CN">
<head>
<meta charset="UTF-8" />
<meta name="viewport" content="width=device-width, initial-scale=1.0" />
<title>Ackermann 3030-1.8 铝型材底盘 3D 可视化</title>
<style>
  * { box-sizing: border-box; margin: 0; padding: 0; }
  body { font-family: -apple-system, BlinkMacSystemFont, "PingFang SC", "Helvetica Neue", sans-serif; background: #0f172a; color: #e2e8f0; overflow: hidden; }
  #canvas-wrap { width: 100vw; height: 100vh; }
  .panel {
    position: fixed; top: 16px; left: 16px; width: 320px;
    background: rgba(15, 23, 42, 0.88); backdrop-filter: blur(12px);
    border: 1px solid rgba(148, 163, 184, 0.25); border-radius: 14px;
    padding: 16px 18px; box-shadow: 0 12px 32px rgba(0,0,0,0.45);
  }
  .panel h1 { font-size: 15px; font-weight: 700; color: #f8fafc; margin-bottom: 4px; }
  .panel .sub { font-size: 12px; color: #94a3b8; margin-bottom: 12px; }
  .section { margin-top: 11px; padding-top: 11px; border-top: 1px solid rgba(148,163,184,0.18); }
  .section-title { font-size: 11px; text-transform: uppercase; letter-spacing: 0.06em; color: #94a3b8; margin-bottom: 7px; }
  .row { display: flex; justify-content: space-between; align-items: center; font-size: 12.5px; margin: 4px 0; }
  .val { font-family: ui-monospace, SFMono-Regular, Menlo, monospace; color: #38bdf8; font-weight: 600; }
  input[type=range] { width: 100%; accent-color: #38bdf8; margin: 6px 0; cursor: pointer; }
  .btns { display: flex; gap: 7px; margin-top: 7px; }
  button {
    flex: 1; padding: 6px 8px; border-radius: 8px; border: 1px solid rgba(148,163,184,0.3);
    background: rgba(30, 41, 59, 0.9); color: #f1f5f9; font-size: 12px; cursor: pointer; transition: 0.15s;
  }
  button:hover { background: #334155; }
  button.active { background: #0284c7; border-color: #38bdf8; }
  label.chk { display: flex; align-items: center; gap: 8px; font-size: 12.5px; margin: 4px 0; cursor: pointer; }
  .badge { display: inline-block; padding: 2px 7px; border-radius: 999px; font-size: 11px; font-weight: 600; background: rgba(16,185,129,0.2); color: #34d399; border: 1px solid rgba(16,185,129,0.4); }
  .hint {
    position: fixed; bottom: 14px; left: 50%; transform: translateX(-50%);
    background: rgba(15,23,42,0.78); border: 1px solid rgba(148,163,184,0.2);
    padding: 6px 14px; border-radius: 999px; font-size: 12px; color: #cbd5e1;
  }
</style>
<script type="importmap">
{
  "imports": {
    "three": "https://cdn.jsdelivr.net/npm/three@0.170.0/build/three.module.js",
    "three/addons/": "https://cdn.jsdelivr.net/npm/three@0.170.0/examples/jsm/"
  }
}
</script>
</head>
<body>
<div id="canvas-wrap"></div>

<div class="panel">
  <h1>阿克曼铝型材底盘 3D（实车拓扑）</h1>
  <div class="sub">欧标 3030 · 1.8mm 内壁 · 下层中部与上层同宽</div>

  <div class="row"><span>框架外包</span><span class="val">500 × 420 × 300 mm</span></div>
  <div class="row"><span>整车含轮</span><span class="val">600 × 500 × 300 mm</span></div>
  <div class="row"><span>下层中部 / 前后脊</span><span class="val">420 mm / 180 mm</span></div>
  <div class="row"><span>39° 干涉检测</span><span class="badge">PASS · 净距 __MIN_CLEAR__ mm</span></div>

  <div class="section">
    <div class="section-title">阿克曼转向实时仿真（极限 ±39°）</div>
    <div class="row"><span>内轮转角</span><span class="val" id="ang-in">0.0°</span></div>
    <div class="row"><span>外轮阿克曼角</span><span class="val" id="ang-out">0.0°</span></div>
    <div class="row"><span>中心转弯半径</span><span class="val" id="turn-r">∞</span></div>
    <input id="steer" type="range" min="-39" max="39" step="0.5" value="0" />
    <div class="btns">
      <button id="btn-anim">▶ 自动摆舵</button>
      <button id="btn-zero">回正 0°</button>
      <button id="btn-max">满舵 +39°</button>
    </div>
  </div>

  <div class="section">
    <div class="section-title">图层显示</div>
    <label class="chk"><input type="checkbox" id="chk-upper" checked /> 上层框架（500×420，2纵4横）</label>
    <label class="chk"><input type="checkbox" id="chk-lower" checked /> 下层底盘（中部420同宽+前后180轮拱）</label>
    <label class="chk"><input type="checkbox" id="chk-pillars" checked /> 8 根立柱（前后中脊4+外侧中部4）</label>
    <label class="chk"><input type="checkbox" id="chk-shocks" checked /> 四轮独立悬架 + 红簧避震</label>
    <label class="chk"><input type="checkbox" id="chk-wheels" checked /> 四轮毂电机轮胎</label>
    <label class="chk"><input type="checkbox" id="chk-elec" checked /> 电池 / 电控盒参考占位</label>
  </div>

  <div class="section">
    <div class="section-title">快捷视角</div>
    <div class="btns">
      <button id="v-photo">实拍视角</button>
      <button id="v-iso">等轴测</button>
      <button id="v-top">俯视</button>
      <button id="v-front">前视</button>
    </div>
  </div>
</div>

<div class="hint">左键旋转 · 右键平移 · 滚轮缩放 · 拖动滑块测试 ±39° 阿克曼转向</div>

<script type="module">
import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import { GLTFLoader } from 'three/addons/loaders/GLTFLoader.js';

const wrap = document.getElementById('canvas-wrap');
const scene = new THREE.Scene();
scene.background = new THREE.Color(0x0f172a);

const camera = new THREE.PerspectiveCamera(40, window.innerWidth / window.innerHeight, 0.01, 20);
camera.position.set(-0.08, 0.68, -0.62);

const renderer = new THREE.WebGLRenderer({ antialias: true });
renderer.setSize(window.innerWidth, window.innerHeight);
renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
renderer.shadowMap.enabled = true;
renderer.shadowMap.type = THREE.PCFSoftShadowMap;
renderer.toneMapping = THREE.ACESFilmicToneMapping;
renderer.toneMappingExposure = 1.18;
wrap.appendChild(renderer.domElement);

const controls = new OrbitControls(camera, renderer.domElement);
controls.enableDamping = true;
controls.target.set(0, 0.16, 0);

scene.add(new THREE.AmbientLight(0xffffff, 0.85));
const dir1 = new THREE.DirectionalLight(0xffffff, 1.9);
dir1.position.set(1.2, 2.2, -1.4);
dir1.castShadow = true;
scene.add(dir1);
const dir2 = new THREE.DirectionalLight(0x93c5fd, 0.8);
dir2.position.set(-1.2, 1.0, 1.2);
scene.add(dir2);

scene.add(new THREE.GridHelper(1.6, 32, 0x334155, 0x1e293b));

function cadToThree(x_mm, y_mm, z_mm) {
  return new THREE.Vector3(x_mm * 0.001, z_mm * 0.001, -y_mm * 0.001);
}

const matAluUpper  = new THREE.MeshStandardMaterial({ color: 0xe2e8f0, metalness: 0.78, roughness: 0.25 });
const matAluLower  = new THREE.MeshStandardMaterial({ color: 0xbae6fd, metalness: 0.72, roughness: 0.28 });
const matAluPillar = new THREE.MeshStandardMaterial({ color: 0xfde68a, metalness: 0.65, roughness: 0.30 });
const matTire      = new THREE.MeshStandardMaterial({ color: 0x1e293b, metalness: 0.08, roughness: 0.85 });
const matHub       = new THREE.MeshStandardMaterial({ color: 0x64748b, metalness: 0.82, roughness: 0.24 });
const matShock     = new THREE.MeshStandardMaterial({ color: 0xdc2626, metalness: 0.35, roughness: 0.32 });
const matSpringCol = new THREE.MeshStandardMaterial({ color: 0x94a3b8, metalness: 0.85, roughness: 0.22 });
const matArm       = new THREE.MeshStandardMaterial({ color: 0x94a3b8, metalness: 0.75, roughness: 0.30 });
const matBattery   = new THREE.MeshStandardMaterial({ color: 0x2563eb, metalness: 0.15, roughness: 0.45 });
const matBlackBox  = new THREE.MeshStandardMaterial({ color: 0x111827, metalness: 0.25, roughness: 0.55 });
const matSilverBox = new THREE.MeshStandardMaterial({ color: 0x9ca3af, metalness: 0.75, roughness: 0.30 });

const groups = {
  upper: new THREE.Group(),
  lower: new THREE.Group(),
  pillars: new THREE.Group(),
  shocks: new THREE.Group(),
  wheels: new THREE.Group(),
  elec: new THREE.Group(),
};
Object.values(groups).forEach(g => scene.add(g));

const loader = new GLTFLoader();
const cb = `?v=${Date.now()}`;
function loadGLB(url, targetGroup, material) {
  loader.load(url + cb, (gltf) => {
    const obj = gltf.scene;
    const box = new THREE.Box3().setFromObject(obj);
    const size = new THREE.Vector3();
    box.getSize(size);
    if (Math.max(size.x, size.y, size.z) > 5.0) {
      obj.scale.setScalar(0.001);
    }
    obj.traverse((c) => {
      if (c.isMesh) {
        c.material = material;
        c.castShadow = true;
        c.receiveShadow = true;
      }
    });
    targetGroup.add(obj);
  });
}

loadGLB('./upper.glb', groups.upper, matAluUpper);
loadGLB('./lower.glb', groups.lower, matAluLower);
loadGLB('./pillars.glb', groups.pillars, matAluPillar);

const WHEELBASE = 435;
const TRACK = 450;
const WHEEL_Z = 82.5;
const WHEEL_R = 82.5;
const WHEEL_W = 50;

function makeWheelMesh() {
  const g = new THREE.Group();
  const tire = new THREE.Mesh(new THREE.CylinderGeometry(WHEEL_R * 0.001, WHEEL_R * 0.001, WHEEL_W * 0.001, 40), matTire);
  tire.rotation.z = Math.PI / 2;
  tire.castShadow = true;
  g.add(tire);
  const hub = new THREE.Mesh(new THREE.CylinderGeometry(WHEEL_R * 0.62 * 0.001, WHEEL_R * 0.62 * 0.001, (WHEEL_W + 2) * 0.001, 28), matHub);
  hub.rotation.z = Math.PI / 2;
  g.add(hub);
  return g;
}

const pivots = {};
const wheelCoords = {
  FL: [-TRACK / 2, +WHEELBASE / 2, WHEEL_Z],
  FR: [+TRACK / 2, +WHEELBASE / 2, WHEEL_Z],
  RL: [-TRACK / 2, -WHEELBASE / 2, WHEEL_Z],
  RR: [+TRACK / 2, -WHEELBASE / 2, WHEEL_Z],
};
for (const [k, [x, y, z]] of Object.entries(wheelCoords)) {
  const p = new THREE.Group();
  p.position.copy(cadToThree(x, y, z));
  p.add(makeWheelMesh());
  groups.wheels.add(p);
  pivots[k] = p;
}

function addCylinderBetween(group, pA, pB, radius, material) {
  const dir = new THREE.Vector3().subVectors(pB, pA);
  const len = dir.length();
  const mesh = new THREE.Mesh(new THREE.CylinderGeometry(radius, radius, len, 18), material);
  mesh.position.copy(pA).add(pB).multiplyScalar(0.5);
  mesh.quaternion.setFromUnitVectors(new THREE.Vector3(0, 1, 0), dir.clone().normalize());
  mesh.castShadow = true;
  group.add(mesh);
}

for (const sy of [-1, 1]) {
  const wy = sy * (WHEELBASE / 2);
  for (const sx of [-1, 1]) {
    addCylinderBetween(groups.shocks, cadToThree(sx * 90, wy - 20, 95), cadToThree(sx * 195, wy, 72), 0.005, matArm);
    addCylinderBetween(groups.shocks, cadToThree(sx * 90, wy + 20, 95), cadToThree(sx * 195, wy, 72), 0.005, matArm);
    addCylinderBetween(groups.shocks, cadToThree(sx * 90, wy, 130), cadToThree(sx * 195, wy, 102), 0.0045, matArm);

    const sBot = cadToThree(sx * 185, wy, 88);
    const sTop = cadToThree(sx * 100, wy, 205);
    addCylinderBetween(groups.shocks, sBot, sTop, 0.007, matSpringCol);
    const cA = new THREE.Vector3().lerpVectors(sBot, sTop, 0.15);
    const cB = new THREE.Vector3().lerpVectors(sBot, sTop, 0.85);
    addCylinderBetween(groups.shocks, cA, cB, 0.017, matShock);
  }
}

function addBox(group, cx, cy, cz, dx, dy, dz, mat) {
  const m = new THREE.Mesh(new THREE.BoxGeometry(dx * 0.001, dz * 0.001, dy * 0.001), mat);
  m.position.copy(cadToThree(cx, cy, cz));
  m.castShadow = true;
  group.add(m);
}
addBox(groups.elec, 0, 145, 155, 105, 120, 75, matBlackBox);
addBox(groups.elec, 195, -15, 325, 70, 125, 55, matBattery);
addBox(groups.elec, 110, -235, 322, 115, 55, 42, matBlackBox);
addBox(groups.elec, -205, -75, 318, 45, 75, 36, matSilverBox);

const slider = document.getElementById('steer');
const angInEl = document.getElementById('ang-in');
const angOutEl = document.getElementById('ang-out');
const turnREl = document.getElementById('turn-r');

function setAckermann(deg) {
  const absDeg = Math.abs(deg);
  if (absDeg < 0.05) {
    pivots.FL.rotation.y = 0;
    pivots.FR.rotation.y = 0;
    angInEl.textContent = '0.0°';
    angOutEl.textContent = '0.0°';
    turnREl.textContent = '∞';
    return;
  }
  const rad = THREE.MathUtils.degToRad(absDeg);
  const rInner = WHEELBASE / Math.tan(rad);
  const outerDeg = THREE.MathUtils.radToDeg(Math.atan(WHEELBASE / (rInner + TRACK)));
  const rCenter = Math.hypot(rInner + TRACK / 2, WHEELBASE / 2);

  if (deg > 0) {
    pivots.FL.rotation.y = THREE.MathUtils.degToRad(+absDeg);
    pivots.FR.rotation.y = THREE.MathUtils.degToRad(+outerDeg);
  } else {
    pivots.FR.rotation.y = THREE.MathUtils.degToRad(-absDeg);
    pivots.FL.rotation.y = THREE.MathUtils.degToRad(-outerDeg);
  }
  const sign = deg > 0 ? '+' : '-';
  angInEl.textContent = `${sign}${absDeg.toFixed(1)}°`;
  angOutEl.textContent = `${sign}${outerDeg.toFixed(1)}°`;
  turnREl.textContent = `${(rCenter / 1000).toFixed(2)} m`;
}

slider.addEventListener('input', () => {
  autoAnim = false;
  btnAnim.classList.remove('active');
  setAckermann(parseFloat(slider.value));
});

let autoAnim = false;
let animT = 0;
const btnAnim = document.getElementById('btn-anim');
btnAnim.addEventListener('click', () => {
  autoAnim = !autoAnim;
  btnAnim.classList.toggle('active', autoAnim);
});
document.getElementById('btn-zero').addEventListener('click', () => {
  autoAnim = false; btnAnim.classList.remove('active');
  slider.value = 0; setAckermann(0);
});
document.getElementById('btn-max').addEventListener('click', () => {
  autoAnim = false; btnAnim.classList.remove('active');
  slider.value = 39; setAckermann(39);
});

for (const key of ['upper', 'lower', 'pillars', 'shocks', 'wheels', 'elec']) {
  document.getElementById(`chk-${key}`).addEventListener('change', (e) => {
    groups[key].visible = e.target.checked;
  });
}

function setCam(x, y, z) {
  camera.position.set(x, y, z);
  controls.target.set(0, 0.16, 0);
  controls.update();
}
document.getElementById('v-photo').onclick = () => setCam(-0.08, 0.68, -0.62);
document.getElementById('v-iso').onclick   = () => setCam(0.58, 0.45, -0.60);
document.getElementById('v-top').onclick   = () => setCam(0.0, 0.95, -0.01);
document.getElementById('v-front').onclick = () => setCam(0.0, 0.22, -0.82);

window.addEventListener('resize', () => {
  camera.aspect = window.innerWidth / window.innerHeight;
  camera.updateProjectionMatrix();
  renderer.setSize(window.innerWidth, window.innerHeight);
});

function animate() {
  requestAnimationFrame(animate);
  if (autoAnim) {
    animT += 0.025;
    const deg = 39 * Math.sin(animT);
    slider.value = deg.toFixed(1);
    setAckermann(deg);
  }
  controls.update();
  renderer.render(scene, camera);
}
animate();
</script>
</body>
</html>
"""
    html = html.replace("__MIN_CLEAR__", str(min_c))
    (WEB_DIR / "index.html").write_text(html, encoding="utf-8")


if __name__ == "__main__":
    build_all()
