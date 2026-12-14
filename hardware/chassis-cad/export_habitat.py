#!/usr/bin/env python3
"""
Export ready-to-use Habitat-Sim / Habitat-Lab assets for the EU 3030-1.8 Ackermann Rover:
  1. habitat_export/ackermann_rover_habitat.glb  (Native Habitat Y-up, -Z forward, meters)
  2. habitat_export/ackermann_rover.urdf         (Articulated URDF with ±39° steering & sensor links)
  3. habitat_export/meshes/*.stl                 (URDF visual meshes in meters)
  4. habitat_export/habitat_rover_config.py      (Drop-in Habitat-Sim config + Ackermann kinematics)
  5. habitat_export/README.md                    (Usage guide)
"""

import math
from pathlib import Path
from xml.etree import ElementTree as ET

from build123d import (
    Align,
    Axis,
    Box,
    BuildPart,
    Compound,
    Cylinder,
    Sphere,
    export_gltf,
    export_stl,
)
from build_chassis import (
    H_TOTAL,
    L_FRAME,
    P,
    PILLAR_H,
    STEER_MAX_DEG,
    TRACK_W,
    W_FRAME,
    W_SPINE,
    WHEEL_R,
    WHEEL_W,
    WHEELBASE,
    Y_MID,
    Z_LOWER_BOT,
    Z_UPPER_TOP,
    make_eu_profile_beam,
    place_beam,
)

ROOT = Path(__file__).parent
HAB_DIR = ROOT / "habitat_export"
MESH_DIR = HAB_DIR / "meshes"
MESH_DIR.mkdir(parents=True, exist_ok=True)

# Finalized Option 1 + 110° laptop-clearance mast placement (mm)
MAST_H = 260.0          # Top plate at Z = 560 mm
MAST_Y = 90.0           # 160 mm from front frame edge -> allows 16" Legion to open >110° cleanly!
MAST_HALF_X = 45.0      # Center-to-center = 90 mm (inner gap 60 mm, outer width 120 mm)
PLATE_Z = Z_UPPER_TOP + MAST_H  # 560 mm


def make_angled_brace(p1, p2, label):
    dx, dy, dz = p2[0] - p1[0], p2[1] - p1[1], p2[2] - p1[2]
    length = math.sqrt(dx * dx + dy * dy + dz * dz)
    cx, cy, cz = (p1[0] + p2[0]) / 2.0, (p1[1] + p2[1]) / 2.0, (p1[2] + p2[2]) / 2.0
    angle_y = math.degrees(math.atan2(dx, dz))
    return make_eu_profile_beam(length, label=label).rotate(Axis.Y, angle_y).translate((cx, cy, cz))


def build_chassis_and_mast():
    z_up = Z_UPPER_TOP - P / 2.0
    z_lo = Z_LOWER_BOT + P / 2.0
    z_pil = Z_LOWER_BOT + P + PILLAR_H / 2.0
    y_end = L_FRAME / 2.0 - P / 2.0
    x_outer = W_FRAME / 2.0 - P / 2.0
    x_spine = W_SPINE / 2.0 - P / 2.0
    u_cross_len = W_FRAME - 2 * P
    mid_side_len = 2 * Y_MID + P
    spine_mid_len = 2 * Y_MID - P
    spine_end_len = (L_FRAME / 2.0) - (Y_MID + P / 2.0)
    spine_end_cy = (Y_MID + P / 2.0) + spine_end_len / 2.0
    spine_cross_len = W_SPINE - 2 * P

    beams = [
        # Upper frame (500 x 420 mm)
        place_beam(L_FRAME, "Y", (-x_outer, 0.0, z_up), "U01_L"),
        place_beam(L_FRAME, "Y", (+x_outer, 0.0, z_up), "U01_R"),
        place_beam(u_cross_len, "X", (0.0, -y_end, z_up), "U02_Rear"),
        place_beam(u_cross_len, "X", (0.0, +y_end, z_up), "U02_Front"),
        place_beam(u_cross_len, "X", (0.0, -Y_MID, z_up), "U03_Rear"),
        place_beam(u_cross_len, "X", (0.0, +Y_MID, z_up), "U03_Front"),
        # Lower frame (middle 420 mm full width + front/rear 180 mm spine)
        place_beam(mid_side_len, "Y", (-x_outer, 0.0, z_lo), "D01_L"),
        place_beam(mid_side_len, "Y", (+x_outer, 0.0, z_lo), "D01_R"),
        place_beam(u_cross_len, "X", (0.0, -Y_MID, z_lo), "D02_Rear"),
        place_beam(u_cross_len, "X", (0.0, +Y_MID, z_lo), "D02_Front"),
        place_beam(spine_mid_len, "Y", (-x_spine, 0.0, z_lo), "D03_L"),
        place_beam(spine_mid_len, "Y", (+x_spine, 0.0, z_lo), "D03_R"),
        place_beam(spine_end_len, "Y", (-x_spine, +spine_end_cy, z_lo), "D04_FL"),
        place_beam(spine_end_len, "Y", (-x_spine, -spine_end_cy, z_lo), "D04_RL"),
        place_beam(spine_end_len, "Y", (+x_spine, +spine_end_cy, z_lo), "D04_FR"),
        place_beam(spine_end_len, "Y", (+x_spine, -spine_end_cy, z_lo), "D04_RR"),
        place_beam(spine_cross_len, "X", (0.0, +y_end, z_lo), "D05_Front"),
        place_beam(spine_cross_len, "X", (0.0, -y_end, z_lo), "D05_Rear"),
    ]
    for sy in (-1, 1):
        for sx in (-1, 1):
            beams.append(place_beam(PILLAR_H, "Z", (sx * x_spine, sy * y_end, z_pil), "V01"))
            beams.append(place_beam(PILLAR_H, "Z", (sx * x_outer, sy * Y_MID, z_pil), "V02"))

    # Sensor mast (MAST_Y = +90 mm, MAST_H = 260 mm, 90 mm center-to-center + 45° braces)
    mast_cross_len = 2 * MAST_HALF_X - P  # 60 mm
    beams.extend([
        place_beam(u_cross_len, "X", (0.0, MAST_Y, z_up), "M00_BaseCross"),
        place_beam(MAST_H, "Z", (-MAST_HALF_X, MAST_Y, Z_UPPER_TOP + MAST_H / 2.0), "M01_Col_L"),
        place_beam(MAST_H, "Z", (+MAST_HALF_X, MAST_Y, Z_UPPER_TOP + MAST_H / 2.0), "M01_Col_R"),
        place_beam(mast_cross_len, "X", (0.0, MAST_Y, PLATE_Z - P / 2.0), "M02_TopTie"),
        make_angled_brace((-185.0, MAST_Y, 305.0), (-60.0, MAST_Y, 430.0), "M03_Brace_L"),
        make_angled_brace((+185.0, MAST_Y, 305.0), (+60.0, MAST_Y, 430.0), "M03_Brace_R"),
    ])

    # Plates + sensor rig visual shell
    plates = [
        Box(130.0, 110.0, 5.0).translate((0.0, MAST_Y, PLATE_Z + 2.5)),
        Box(410.0, 270.0, 4.0).translate((0.0, -115.0, Z_UPPER_TOP + 2.0)),
        Box(370.0, 150.0, 6.0).translate((0.0, 0.0, Z_LOWER_BOT + P + 3.0)),
        Box(150.0, 150.0, 6.0).translate((0.0, 155.0, Z_LOWER_BOT + P + 3.0)),
        Box(150.0, 150.0, 6.0).translate((0.0, -155.0, Z_LOWER_BOT + P + 3.0)),
        # Orbbec Gemini Pro housing on front lip
        Box(90.0, 25.0, 25.0).translate((0.0, MAST_Y + 52.0, PLATE_Z + 23.0)),
        # Livox Mid-360s tilted 30° forward
        Box(66.0, 66.0, 32.0).rotate(Axis.X, -30.0).translate((0.0, MAST_Y, PLATE_Z + 76.0)),
        Sphere(29.0).translate((0.0, MAST_Y + 12.0, PLATE_Z + 95.0)),
    ]

    # Single wheel solid centered at origin (axle along X)
    with BuildPart() as wp:
        Cylinder(radius=WHEEL_R, height=WHEEL_W, align=(Align.CENTER, Align.CENTER, Align.CENTER))
    wheel_proto = wp.part.rotate(Axis.Y, 90)

    wheels_placed = []
    for sy in (-1, 1):
        for sx in (-1, 1):
            wheels_placed.append(
                wheel_proto.translate((sx * TRACK_W / 2.0, sy * WHEELBASE / 2.0, WHEEL_R))
            )

    # 1. Export full Habitat-Sim GLB (Y-up, -Z forward, meters automatically via build123d.export_gltf!)
    full_glb = Compound(children=beams + plates + wheels_placed, label="AckermannRover_Habitat")
    export_gltf(full_glb, str(HAB_DIR / "ackermann_rover_habitat.glb"), binary=True)

    # 2. Export separate URDF meshes (in mm, scaled by 0.001 in URDF)
    export_stl(Compound(children=beams + plates, label="Body"), str(MESH_DIR / "rover_body.stl"))
    export_stl(wheel_proto, str(MESH_DIR / "wheel.stl"))
    print("Exported GLB and URDF meshes to", HAB_DIR)


def write_urdf():
    wb_half = (WHEELBASE / 2.0) * 0.001
    tr_half = (TRACK_W / 2.0) * 0.001
    w_r = WHEEL_R * 0.001
    steer_lim = math.radians(STEER_MAX_DEG)
    mast_y_m = MAST_Y * 0.001
    gemini_y_m = (MAST_Y + 52.0) * 0.001
    gemini_z_m = (PLATE_Z + 23.0) * 0.001
    lidar_z_m = (PLATE_Z + 95.0) * 0.001

    # Standard URDF convention: +X = Right, +Y = Forward, +Z = Up (matches our STL meshes directly!)
    # Note: When loading in Habitat-Sim ArticulatedObjectManager, set base orientation as needed
    # (or load ackermann_rover_habitat.glb directly for native Habitat Y-up, -Z forward).
    urdf = f"""<?xml version="1.0"?>
<robot name="ackermann_3030_rover">
  <material name="aluminum">
    <color rgba="0.82 0.85 0.89 1.0"/>
  </material>
  <material name="rubber">
    <color rgba="0.14 0.15 0.17 1.0"/>
  </material>

  <link name="base_link">
    <inertial>
      <origin xyz="0 -0.02 0.23" rpy="0 0 0"/>
      <mass value="14.5"/>
      <inertia ixx="0.28" ixy="0" ixz="0" iyy="0.34" iyz="0" izz="0.38"/>
    </inertial>
    <visual>
      <origin xyz="0 0 0" rpy="0 0 0"/>
      <geometry>
        <mesh filename="meshes/rover_body.stl" scale="0.001 0.001 0.001"/>
      </geometry>
      <material name="aluminum"/>
    </visual>
    <collision>
      <origin xyz="0 0 0.36" rpy="0 0 0"/>
      <geometry>
        <box size="0.50 0.60 0.72"/>
      </geometry>
    </collision>
  </link>

  <!-- Orbbec Gemini Pro RGB-D Camera Frame (+Y forward, +Z up) -->
  <link name="gemini_pro_link"/>
  <joint name="gemini_pro_joint" type="fixed">
    <parent link="base_link"/>
    <child link="gemini_pro_link"/>
    <origin xyz="0.0 {gemini_y_m:.4f} {gemini_z_m:.4f}" rpy="0 0 0"/>
  </joint>

  <!-- Livox Mid-360s 3D LiDAR Frame (tilted 30 deg forward around +X) -->
  <link name="livox_mid360s_link"/>
  <joint name="livox_mid360s_joint" type="fixed">
    <parent link="base_link"/>
    <child link="livox_mid360s_link"/>
    <origin xyz="0.0 {mast_y_m:.4f} {lidar_z_m:.4f}" rpy="-0.5236 0 0"/>
  </joint>

  <!-- Front Left Steering + Wheel (±39° physical limit) -->
  <link name="steer_fl_link">
    <inertial><mass value="0.35"/><inertia ixx="0.001" ixy="0" ixz="0" iyy="0.001" iyz="0" izz="0.001"/></inertial>
  </link>
  <joint name="steer_fl_joint" type="revolute">
    <parent link="base_link"/>
    <child link="steer_fl_link"/>
    <origin xyz="{-tr_half:.4f} {wb_half:.4f} {w_r:.4f}" rpy="0 0 0"/>
    <axis xyz="0 0 1"/>
    <limit lower="{-steer_lim:.4f}" upper="{steer_lim:.4f}" effort="30" velocity="3.0"/>
  </joint>
  <link name="wheel_fl_link">
    <inertial><mass value="0.85"/><inertia ixx="0.003" ixy="0" ixz="0" iyy="0.002" iyz="0" izz="0.002"/></inertial>
    <visual>
      <geometry><mesh filename="meshes/wheel.stl" scale="0.001 0.001 0.001"/></geometry>
      <material name="rubber"/>
    </visual>
    <collision>
      <origin rpy="0 1.5708 0"/>
      <geometry><cylinder radius="{w_r:.4f}" length="0.050"/></geometry>
    </collision>
  </link>
  <joint name="wheel_fl_joint" type="continuous">
    <parent link="steer_fl_link"/>
    <child link="wheel_fl_link"/>
    <origin xyz="0 0 0" rpy="0 0 0"/>
    <axis xyz="1 0 0"/>
  </joint>

  <!-- Front Right Steering + Wheel (±39° physical limit) -->
  <link name="steer_fr_link">
    <inertial><mass value="0.35"/><inertia ixx="0.001" ixy="0" ixz="0" iyy="0.001" iyz="0" izz="0.001"/></inertial>
  </link>
  <joint name="steer_fr_joint" type="revolute">
    <parent link="base_link"/>
    <child link="steer_fr_link"/>
    <origin xyz="{tr_half:.4f} {wb_half:.4f} {w_r:.4f}" rpy="0 0 0"/>
    <axis xyz="0 0 1"/>
    <limit lower="{-steer_lim:.4f}" upper="{steer_lim:.4f}" effort="30" velocity="3.0"/>
  </joint>
  <link name="wheel_fr_link">
    <inertial><mass value="0.85"/><inertia ixx="0.003" ixy="0" ixz="0" iyy="0.002" iyz="0" izz="0.002"/></inertial>
    <visual>
      <geometry><mesh filename="meshes/wheel.stl" scale="0.001 0.001 0.001"/></geometry>
      <material name="rubber"/>
    </visual>
    <collision>
      <origin rpy="0 1.5708 0"/>
      <geometry><cylinder radius="{w_r:.4f}" length="0.050"/></geometry>
    </collision>
  </link>
  <joint name="wheel_fr_joint" type="continuous">
    <parent link="steer_fr_link"/>
    <child link="wheel_fr_link"/>
    <origin xyz="0 0 0" rpy="0 0 0"/>
    <axis xyz="1 0 0"/>
  </joint>

  <!-- Rear Left Wheel -->
  <link name="wheel_rl_link">
    <inertial><mass value="0.85"/><inertia ixx="0.003" ixy="0" ixz="0" iyy="0.002" iyz="0" izz="0.002"/></inertial>
    <visual>
      <geometry><mesh filename="meshes/wheel.stl" scale="0.001 0.001 0.001"/></geometry>
      <material name="rubber"/>
    </visual>
    <collision>
      <origin rpy="0 1.5708 0"/>
      <geometry><cylinder radius="{w_r:.4f}" length="0.050"/></geometry>
    </collision>
  </link>
  <joint name="wheel_rl_joint" type="continuous">
    <parent link="base_link"/>
    <child link="wheel_rl_link"/>
    <origin xyz="{-tr_half:.4f} {-wb_half:.4f} {w_r:.4f}" rpy="0 0 0"/>
    <axis xyz="1 0 0"/>
  </joint>

  <!-- Rear Right Wheel -->
  <link name="wheel_rr_link">
    <inertial><mass value="0.85"/><inertia ixx="0.003" ixy="0" ixz="0" iyy="0.002" iyz="0" izz="0.002"/></inertial>
    <visual>
      <geometry><mesh filename="meshes/wheel.stl" scale="0.001 0.001 0.001"/></geometry>
      <material name="rubber"/>
    </visual>
    <collision>
      <origin rpy="0 1.5708 0"/>
      <geometry><cylinder radius="{w_r:.4f}" length="0.050"/></geometry>
    </collision>
  </link>
  <joint name="wheel_rr_joint" type="continuous">
    <parent link="base_link"/>
    <child link="wheel_rr_link"/>
    <origin xyz="{tr_half:.4f} {-wb_half:.4f} {w_r:.4f}" rpy="0 0 0"/>
    <axis xyz="1 0 0"/>
  </joint>
</robot>
"""
    urdf_path = HAB_DIR / "ackermann_rover.urdf"
    urdf_path.write_text(urdf, encoding="utf-8")
    ET.fromstring(urdf)  # Validate XML syntax
    print("Wrote and validated URDF:", urdf_path)


def write_habitat_config_and_readme():
    config_py = r'''"""
Drop-in Habitat-Sim configuration & Ackermann kinematics helper
for the EU 3030-1.8 Ackermann Rover (500x420x300 mm frame, 600x500x720 mm overall).

Habitat-Sim coordinate convention: +X = Right, +Y = Up, -Z = Forward (meters).
"""

import math
from dataclasses import dataclass
from typing import Tuple


@dataclass(frozen=True)
class RoverSpecs:
    # Envelope & NavMesh
    frame_size_m: Tuple[float, float, float] = (0.50, 0.42, 0.30)
    vehicle_footprint_m: Tuple[float, float] = (0.60, 0.50)
    agent_radius_m: float = 0.35
    agent_height_m: float = 0.75
    max_climb_m: float = 0.03

    # Ackermann geometry
    wheelbase_m: float = 0.435
    track_width_m: float = 0.450
    wheel_radius_m: float = 0.0825
    max_inner_steer_deg: float = 39.0

    # Orbbec Gemini Pro RGB-D sensor (Habitat +X right, +Y up, -Z forward)
    gemini_pos: Tuple[float, float, float] = (0.0, 0.583, -0.142)
    gemini_ori: Tuple[float, float, float] = (0.0, 0.0, 0.0)
    gemini_res: Tuple[int, int] = (480, 640)  # (H, W)
    gemini_hfov_deg: float = 70.0

    # Livox Mid-360s 3D LiDAR (tilted 30° forward around +X)
    lidar_pos: Tuple[float, float, float] = (0.0, 0.655, -0.090)
    lidar_ori: Tuple[float, float, float] = (-0.5236, 0.0, 0.0)
    lidar_vfov_deg: Tuple[float, float] = (-7.0, 52.0)


SPECS = RoverSpecs()


def ackermann_step(x: float, z: float, yaw: float, v_mps: float, inner_steer_deg: float, dt: float):
    """
    Propagate 2D rover pose (x, z, yaw) in Habitat's horizontal XZ plane (-Z forward)
    strictly respecting the ±39° physical steering limit (non-holonomic).
    """
    clamped = max(-SPECS.max_inner_steer_deg, min(SPECS.max_inner_steer_deg, inner_steer_deg))
    if abs(clamped) < 1e-3:
        omega = 0.0
    else:
        rad = math.radians(abs(clamped))
        r_inner = SPECS.wheelbase_m / math.tan(rad)
        r_center = r_inner + SPECS.track_width_m / 2.0
        omega = (v_mps / r_center) * (1.0 if clamped > 0 else -1.0)

    yaw_new = yaw + omega * dt
    # In Habitat, yaw=0 faces -Z; positive yaw turns left (CCW around +Y)
    x_new = x - v_mps * math.sin(yaw_new) * dt
    z_new = z - v_mps * math.cos(yaw_new) * dt
    return x_new, z_new, yaw_new


def make_habitat_agent_config(habitat_sim):
    """Build a ready-to-use habitat_sim.AgentConfiguration with Orbbec Gemini Pro RGB+Depth."""
    agent_cfg = habitat_sim.agent.AgentConfiguration()
    agent_cfg.radius = SPECS.agent_radius_m
    agent_cfg.height = SPECS.agent_height_m

    rgb_spec = habitat_sim.CameraSensorSpec()
    rgb_spec.uuid = "gemini_rgb"
    rgb_spec.sensor_type = habitat_sim.SensorType.COLOR
    rgb_spec.resolution = list(SPECS.gemini_res)
    rgb_spec.position = list(SPECS.gemini_pos)
    rgb_spec.orientation = list(SPECS.gemini_ori)
    rgb_spec.hfov = SPECS.gemini_hfov_deg

    depth_spec = habitat_sim.CameraSensorSpec()
    depth_spec.uuid = "gemini_depth"
    depth_spec.sensor_type = habitat_sim.SensorType.DEPTH
    depth_spec.resolution = list(SPECS.gemini_res)
    depth_spec.position = list(SPECS.gemini_pos)
    depth_spec.orientation = list(SPECS.gemini_ori)
    depth_spec.hfov = SPECS.gemini_hfov_deg

    agent_cfg.sensor_specifications = [rgb_spec, depth_spec]
    return agent_cfg
'''
    (HAB_DIR / "habitat_rover_config.py").write_text(config_py, encoding="utf-8")

    readme = """# Habitat-Sim / Habitat-Lab 导出资产包

本目录由 `export_habitat.py` 从欧标 3030-1.8 阿克曼底盘参数化 CAD 工程自动导出，可直接放入 Habitat-Sim / Habitat-Lab 项目使用。

## 文件清单
- `ackermann_rover_habitat.glb`：整车 3D 资产（**已按 Habitat 原生坐标系导出：`+X` 右、`+Y` 上、`-Z` 前、单位米**，含 26 根底盘型材 + 260mm 增高架 + 45° 斜撑 + 隔板/托板 + 四轮 + Mid-360s/Gemini 支架）。
- `ackermann_rover.urdf` + `meshes/`：可动关节 URDF（含前两轮 `±39°` 转向关节、四轮滚动关节、以及 `gemini_pro_link` 与前倾 30° `livox_mid360s_link` 固定 TF）。
- `habitat_rover_config.py`：可直接 import 的 Habitat `AgentConfiguration`（内置 Orbbec Gemini Pro RGB+Depth 传感器外参、NavMesh 碰撞参数与 `±39°` 阿克曼运动学更新函数）。

## 关键外参（Habitat 坐标系：`+X` 右 / `+Y` 上 / `-Z` 前）
- **Agent 碰撞体**：`radius = 0.35 m`，`height = 0.75 m`
- **Orbbec Gemini Pro（RGB-D）**：`position = [0.0, 0.583, -0.142]`，`orientation = [0.0, 0.0, 0.0]`，`hfov = 70°`
- **Livox Mid-360s（3D 雷达）**：`position = [0.0, 0.655, -0.090]`，`orientation = [-0.5236, 0.0, 0.0]`（前倾 `-30°`）
- **阿克曼极限**：内轮 `±39°`，轴距 `0.435 m`，轮距 `0.450 m`，最小中心转弯半径 `0.79 m`
"""
    (HAB_DIR / "README.md").write_text(readme, encoding="utf-8")


if __name__ == "__main__":
    build_chassis_and_mast()
    write_urdf()
    write_habitat_config_and_readme()
