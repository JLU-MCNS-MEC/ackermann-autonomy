#!/usr/bin/env python3
"""
Option 1 — Lower-CG Open-Laptop Architecture (MuJoCo V4):
  - Base EU 3030-1.8 chassis: 500x420x300 mm
  - Rear 16" Lenovo Legion Laptop deck mounted DIRECTLY on upper frame (Z = 300 mm, no 45 mm risers!)
      * Open 16" screen (facing REAR -Y) reaches Z ≈ 552 mm
  - Central narrow twin-column EU 3030-1.8 sensor mast lowered to MAST_H = 260 mm (top plate Z = 560 mm)
    with 45° diagonal side braces
  - Integrated 3D-printed sensor rig on top plate:
      * Livox Mid-360s (30° forward tilt, dome center Z ≈ 660 mm -> >105 mm above open 16" screen, 0% occlusion)
      * Orbbec Gemini Pro on front lip (Z ≈ 586 mm)
  - Raspberry Pi ROS low-level controller on left upper rail
  - Lower acrylic divider plates (6 mm) for low-CG battery & controller mounting
  - Also exports upgrade_parts.step + upgrade_bom.md for direct ordering/fabrication!
"""

import math
from pathlib import Path
from build123d import Axis, Box, Compound, export_step, export_stl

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
    place_beam,
    make_eu_profile_beam,
)

ROOT_DIR = Path(__file__).parent
OUT_DIR = ROOT_DIR / "output"
MJ_DIR = ROOT_DIR / "mujoco"
MESH_DIR = MJ_DIR / "meshes"
OUT_DIR.mkdir(parents=True, exist_ok=True)
MESH_DIR.mkdir(parents=True, exist_ok=True)

# Option 1 geometry (mm)
MAST_H = 260.0          # Lowered from 305 -> 260 mm (top plate Z = 560 mm)
MAST_Y = 55.0           # Just forward of the open 16" Legion hinge
MAST_HALF_X = 45.0      # Narrow twin columns (outer width = 120 mm)
PLATE_Z = Z_UPPER_TOP + MAST_H  # 560 mm


def make_angled_brace(p1: tuple[float, float, float], p2: tuple[float, float, float], label: str):
    dx = p2[0] - p1[0]
    dy = p2[1] - p1[1]
    dz = p2[2] - p1[2]
    length = math.sqrt(dx * dx + dy * dy + dz * dz)
    cx = (p1[0] + p2[0]) / 2.0
    cy = (p1[1] + p2[1]) / 2.0
    cz = (p1[2] + p2[2]) / 2.0
    angle_y = math.degrees(math.atan2(dx, dz))
    return make_eu_profile_beam(length, label=label).rotate(Axis.Y, angle_y).translate((cx, cy, cz)), round(length, 1)


def export_meshes_and_bom():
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

    # 1. Base chassis frame (26 beams, EU 3030-1.8)
    chassis_beams = [
        place_beam(L_FRAME, "Y", (-x_outer, 0.0, z_up), "U01_L"),
        place_beam(L_FRAME, "Y", (+x_outer, 0.0, z_up), "U01_R"),
        place_beam(u_cross_len, "X", (0.0, -y_end, z_up), "U02_Rear"),
        place_beam(u_cross_len, "X", (0.0, +y_end, z_up), "U02_Front"),
        place_beam(u_cross_len, "X", (0.0, -Y_MID, z_up), "U03_Rear"),
        place_beam(u_cross_len, "X", (0.0, +Y_MID, z_up), "U03_Front"),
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
            chassis_beams.append(place_beam(PILLAR_H, "Z", (sx * x_spine, sy * y_end, z_pil), "V01"))
            chassis_beams.append(place_beam(PILLAR_H, "Z", (sx * x_outer, sy * Y_MID, z_pil), "V02"))

    export_stl(Compound(children=chassis_beams), str(MESH_DIR / "chassis_frame.stl"))

    # 2. Sensor Mast (H = 260 mm, flush laptop deck -> NO rear risers!)
    mast_cross_len = 2 * MAST_HALF_X - P  # 60 mm
    brace_l, brace_len = make_angled_brace((-185.0, MAST_Y, 305.0), (-60.0, MAST_Y, 430.0), "M03_Brace_L")
    brace_r, _ = make_angled_brace((+185.0, MAST_Y, 305.0), (+60.0, MAST_Y, 430.0), "M03_Brace_R")
    mast_beams = [
        place_beam(u_cross_len, "X", (0.0, MAST_Y, z_up), "M00_BaseCross"),
        place_beam(MAST_H, "Z", (-MAST_HALF_X, MAST_Y, Z_UPPER_TOP + MAST_H / 2.0), "M01_Col_L"),
        place_beam(MAST_H, "Z", (+MAST_HALF_X, MAST_Y, Z_UPPER_TOP + MAST_H / 2.0), "M01_Col_R"),
        place_beam(mast_cross_len, "X", (0.0, MAST_Y, PLATE_Z - P / 2.0), "M02_TopTie"),
        brace_l,
        brace_r,
    ]
    export_stl(Compound(children=mast_beams), str(MESH_DIR / "sensor_mast.stl"))

    # Export upgrade kit STEP (mast + top plate + flush laptop plate + 3 lower acrylic plates)
    top_plate = Box(130.0, 110.0, 5.0).translate((0.0, MAST_Y, PLATE_Z + 2.5))
    laptop_plate = Box(410.0, 270.0, 4.0).translate((0.0, -115.0, Z_UPPER_TOP + 2.0))
    lower_mid_plate = Box(370.0, 150.0, 6.0).translate((0.0, 0.0, Z_LOWER_BOT + P + 3.0))
    lower_front_plate = Box(150.0, 150.0, 6.0).translate((0.0, 155.0, Z_LOWER_BOT + P + 3.0))
    lower_rear_plate = Box(150.0, 150.0, 6.0).translate((0.0, -155.0, Z_LOWER_BOT + P + 3.0))

    upgrade_compound = Compound(
        children=mast_beams + [top_plate, laptop_plate, lower_mid_plate, lower_front_plate, lower_rear_plate],
        label="UpgradeKit_Option1",
    )
    export_step(upgrade_compound, str(OUT_DIR / "upgrade_kit_option1.step"))

    # Write Upgrade BOM Markdown
    bom_md = f"""# 改装增配下料清单（方案 1：贴顶平放 16 寸拯救者 + 260mm 增高架）

## 1. 新增欧标 3030-1.8 铝型材（增高架）
| 编号 | 构件 | 规格 | 数量 | 单根长度 (mm) | 备注 |
| :--- | :--- | :--- | ---: | ---: | :--- |
| M00 | 增高架底座横梁 | 欧标 3030-1.8 | 1 | **360** | 夹装于上层左右纵梁之间（`Y = +55 mm`） |
| M01 | 增高架双立柱 | 欧标 3030-1.8 | 2 | **260** | `X = ±45 mm`，顶面 `Z = 560 mm` |
| M02 | 顶部短连接横梁 | 欧标 3030-1.8 | 1 | **60** | 锁紧双立柱顶端 |
| M03 | 左右 45° 斜撑杆 | 欧标 3030-1.8 | 2 | **{brace_len:.0f}** | 两端 45° 斜切（或改用 3030 万向活动铰链 + 175mm 直料） |

- **新增铝型材总长**：约 **`1.30 m`**（建议采购 2 根 1 米料余量充足）。

## 2. 新增板件（激光切割 亚克力 / 6061 铝板）
| 编号 | 板件名称 | 推荐材质与厚度 | 尺寸 (mm) | 数量 | 安装位置与用途 |
| :--- | :--- | :--- | :--- | ---: | :--- |
| P01 | 传感器顶板 | 6061 铝板 5mm | **`130 × 110`** | 1 | 增高架顶部，固定 3D 打印一体支架（Mid-360s + Gemini Pro） |
| P02 | 16 寸拯救者托板 | 6061 铝板 4mm（带散热镂空） | **`410 × 270`** | 1 | 直接贴装于上层后半框顶面（`Z = 300 mm`），四周配硅胶防滑垫 + 限位角码 |
| P03 | 下层中部隔板 | 亚克力 / FR4 6mm | **`370 × 150`** | 1 | 铺在下层全宽中部（`Y = -75..+75`），固定配电/拓展模块 |
| P04 | 下层前/后电池隔板 | 亚克力 / FR4 6mm | **`150 × 150`** | 2 | 铺在下层前后中央脊（后板放蓝电池压低重心、前板放底层控制器） |

## 3. 配套紧固件建议
- 欧标 3030 直角角码 ×10、45° 加强角码/连接板 ×4
- 欧标槽 8 M6 T 型螺母 + M6×12/14 沉头/内六角螺栓 ×40 套
- 魔术贴绑带（电池固定用，25mm 宽）×2 条 + 硅胶防滑条（笔记本防滑用）
"""
    (OUT_DIR / "upgrade_bom.md").write_text(bom_md, encoding="utf-8")
    print("Exported Option 1 STLs, STEP, and upgrade_bom.md")


def write_mjcf():
    wb_half = (WHEELBASE / 2.0) * 0.001     # 0.2175 m
    tr_half = (TRACK_W / 2.0) * 0.001       # 0.225 m
    w_r = WHEEL_R * 0.001                   # 0.0825 m
    w_half_w = (WHEEL_W / 2.0) * 0.001      # 0.025 m
    steer_lim = math.radians(STEER_MAX_DEG) # 0.6807 rad
    mast_y_m = MAST_Y * 0.001               # 0.055 m
    plate_z_m = PLATE_Z * 0.001             # 0.560 m
    deck_z_m = Z_UPPER_TOP * 0.001          # 0.300 m (FLUSH on upper frame!)

    xml = f"""<mujoco model="ackermann_3030_rover_v4_opt1">
  <compiler angle="radian" meshdir="meshes" autolimits="true"/>
  <option timestep="0.002" gravity="0 0 -9.81" integrator="implicitfast" cone="elliptic"/>

  <visual>
    <headlight diffuse="0.78 0.78 0.78" ambient="0.35 0.35 0.35" specular="0.35 0.35 0.35"/>
    <rgba haze="0.12 0.16 0.22 1"/>
    <global azimuth="132" elevation="-20" offwidth="1280" offheight="720"/>
    <quality shadowsize="4096"/>
  </visual>

  <asset>
    <texture type="skybox" builtin="gradient" rgb1="0.92 0.94 0.97" rgb2="0.72 0.76 0.82" width="512" height="512"/>
    <texture name="grid_tex" type="2d" builtin="checker" rgb1="0.93 0.94 0.96" rgb2="0.86 0.88 0.91"
             width="512" height="512" mark="edge" markrgb="0.70 0.74 0.80"/>
    <material name="floor_mat" texture="grid_tex" texrepeat="12 12" texuniform="true" reflectance="0.10"/>
    <material name="alu_mat" rgba="0.83 0.86 0.90 1" specular="0.88" shininess="0.68" reflectance="0.22"/>
    <material name="mast_mat" rgba="0.80 0.84 0.89 1" specular="0.88" shininess="0.68" reflectance="0.22"/>
    <material name="plate_alu" rgba="0.74 0.77 0.81 1" specular="0.80" shininess="0.55" reflectance="0.18"/>
    <material name="bracket_3dp" rgba="0.76 0.78 0.80 1" specular="0.30" shininess="0.25"/>
    <material name="acrylic_mat" rgba="0.68 0.86 0.98 0.45" specular="0.9" shininess="0.8"/>
    <material name="laptop_body" rgba="0.14 0.15 0.17 1" specular="0.45" shininess="0.38"/>
    <material name="laptop_kb" rgba="0.09 0.10 0.12 1" specular="0.2" shininess="0.2"/>
    <material name="screen_display" rgba="0.10 0.24 0.42 1" specular="0.85" shininess="0.75"/>
    <material name="lidar_silver" rgba="0.72 0.75 0.79 1" specular="0.88" shininess="0.68"/>
    <material name="lidar_dome_blue" rgba="0.06 0.22 0.48 0.92" specular="0.98" shininess="0.95"/>
    <material name="fov_mat" rgba="0.0 0.80 0.95 0.13"/>
    <material name="gemini_mat" rgba="0.12 0.13 0.15 1" specular="0.5" shininess="0.45"/>
    <material name="gemini_lens" rgba="0.05 0.06 0.08 1" specular="0.95" shininess="0.9"/>
    <material name="rpi_pcb" rgba="0.12 0.56 0.24 1" specular="0.4" shininess="0.4"/>
    <material name="shock_red" rgba="0.88 0.13 0.13 1" specular="0.55" shininess="0.55"/>
    <material name="estop_yellow" rgba="0.96 0.78 0.10 1" specular="0.4" shininess="0.4"/>
    <material name="arm_steel" rgba="0.62 0.65 0.69 1" specular="0.75" shininess="0.55"/>
    <material name="tire_mat" rgba="0.12 0.13 0.15 1" specular="0.1" shininess="0.1"/>
    <material name="hub_mat" rgba="0.26 0.28 0.31 1" specular="0.6" shininess="0.5"/>
    <material name="bat_blue" rgba="0.12 0.44 0.88 1" specular="0.3" shininess="0.3"/>
    <material name="ctrl_black" rgba="0.12 0.13 0.15 1" specular="0.3" shininess="0.3"/>

    <mesh name="chassis_mesh" file="chassis_frame.stl" scale="0.001 0.001 0.001"/>
    <mesh name="mast_mesh" file="sensor_mast.stl" scale="0.001 0.001 0.001"/>
  </asset>

  <worldbody>
    <light pos="1.8 -1.6 3.4" dir="-0.45 0.4 -1" diffuse="0.95 0.95 0.95" specular="0.45 0.45 0.45" castshadow="true"/>
    <light pos="-1.8 1.8 2.6" dir="0.5 -0.5 -0.8" diffuse="0.50 0.55 0.62" castshadow="false"/>

    <geom name="floor" type="plane" size="15 15 0.1" material="floor_mat" friction="1.1 0.01 0.001"/>

    <!-- Scene markers for Gemini Pro & Livox Mid-360s FOV check -->
    <geom name="cone_front_1" type="cylinder" pos="0.35 1.80 0.20" size="0.08 0.20" rgba="0.95 0.45 0.10 1"/>
    <geom name="cone_front_2" type="cylinder" pos="-0.45 2.40 0.25" size="0.09 0.25" rgba="0.15 0.70 0.45 1"/>
    <geom name="box_side" type="box" pos="1.10 0.90 0.30" size="0.18 0.18 0.30" rgba="0.25 0.50 0.85 1"/>

    <body name="base_link" pos="0 0 0.012">
      <freejoint name="root"/>
      <inertial pos="0 -0.02 0.23" mass="7.6" diaginertia="0.22 0.28 0.32"/>

      <camera name="ref_front_34" mode="trackcom" pos="0.76 0.90 0.54" xyaxes="-0.77 0.64 0 -0.20 -0.25 0.95"/>
      <camera name="ref_rear_34" mode="trackcom" pos="-0.74 -0.92 0.58" xyaxes="0.77 -0.64 0 0.20 0.25 0.95"/>

      <!-- 1. EU 3030-1.8 Aluminum Chassis Frame (26 beams) -->
      <geom name="chassis_visual" type="mesh" mesh="chassis_mesh" material="alu_mat" contype="0" conaffinity="0"/>
      <geom name="chassis_upper_col" type="box" pos="0 0 0.285" size="0.21 0.25 0.015" rgba="0 0 0 0" contype="1" conaffinity="1"/>
      <geom name="chassis_lower_col" type="box" pos="0 0 0.100" size="0.09 0.25 0.015" rgba="0 0 0 0" contype="1" conaffinity="1"/>

      <!-- 2. Lower Acrylic Divider Plates + Low-CG Battery & Power/Motor Controller -->
      <geom name="lower_plate_mid" type="box" pos="0 0 0.118" size="0.185 0.075 0.003" material="acrylic_mat" contype="0" conaffinity="0"/>
      <geom name="lower_plate_front" type="box" pos="0 0.155 0.118" size="0.075 0.075 0.003" material="acrylic_mat" contype="0" conaffinity="0"/>
      <geom name="lower_plate_rear" type="box" pos="0 -0.155 0.118" size="0.075 0.075 0.003" material="acrylic_mat" contype="0" conaffinity="0"/>
      <geom name="battery_lower_rear" type="box" pos="0 -0.145 0.152" size="0.068 0.082 0.032" material="bat_blue" mass="1.5" contype="0" conaffinity="0"/>
      <geom name="controller_lower_front" type="box" pos="0 0.150 0.155" size="0.058 0.068 0.034" material="ctrl_black" mass="0.6" contype="0" conaffinity="0"/>

      <!-- 3. Raspberry Pi (ROS Low-Level Controller) on Left Upper Rail -->
      <body name="raspberry_pi_ros" pos="-0.212 -0.075 0.245">
        <geom name="rpi_case" type="box" pos="0 0 0" size="0.016 0.044 0.030" material="alu_mat" mass="0.12" contype="0" conaffinity="0"/>
        <geom name="rpi_board" type="box" pos="-0.017 0 0" size="0.002 0.040 0.026" material="rpi_pcb" contype="0" conaffinity="0"/>
      </body>

      <!-- 4. Narrow Twin-Column Central Sensor Mast (H=260mm) + 45° Side Braces -->
      <geom name="mast_visual" type="mesh" mesh="mast_mesh" material="mast_mat" contype="0" conaffinity="0"/>

      <!-- 5. FLUSH Rear Laptop Deck (Z=300mm directly on upper frame!) + OPEN 16" Lenovo Legion (Facing REAR -Y) -->
      <geom name="laptop_deck_plate" type="box" pos="0 -0.115 {deck_z_m + 0.002:.4f}" size="0.205 0.135 0.002" material="plate_alu" contype="0" conaffinity="0"/>
      <body name="legion_16in" pos="0 -0.115 {deck_z_m + 0.004:.4f}">
        <geom name="legion_base" type="box" pos="0 0 0.011" size="0.180 0.131 0.011" material="laptop_body" mass="1.7" contype="0" conaffinity="0"/>
        <geom name="legion_keyboard" type="box" pos="0 -0.010 0.0225" size="0.165 0.065 0.001" material="laptop_kb" contype="0" conaffinity="0"/>
        <!-- Hinge at FRONT edge (+0.105): screen opens UP and faces REAR (-Y), top reaches Z ≈ 0.552 m (< LiDAR dome 0.660 m!) -->
        <body name="legion_lid" pos="0 0.105 0.022" euler="-0.20 0 0">
          <geom name="legion_lid_back" type="box" pos="0 0 0.116" size="0.178 0.004 0.116" material="laptop_body" mass="0.65" contype="0" conaffinity="0"/>
          <geom name="legion_display_rear" type="box" pos="0 -0.0045 0.116" size="0.170 0.001 0.106" material="screen_display" contype="0" conaffinity="0"/>
        </body>
      </body>

      <!-- Side Emergency-Stop Button -->
      <geom name="estop_box" type="box" pos="-0.214 -0.195 0.285" size="0.014 0.022 0.022" material="estop_yellow" contype="0" conaffinity="0"/>
      <geom name="estop_btn" type="cylinder" quat="0.7071 0 0.7071 0" pos="-0.232 -0.195 0.285" size="0.015 0.008" material="shock_red" contype="0" conaffinity="0"/>

      <!-- 6. Top Adapter Plate (Z=560mm) + Integrated 3D-Printed Bracket (Livox Mid-360s 30° Forward Tilt + Orbbec Gemini Pro) -->
      <geom name="mast_top_plate" type="box" pos="0 {mast_y_m:.4f} {plate_z_m + 0.0025:.4f}" size="0.065 0.055 0.0025" material="plate_alu" contype="0" conaffinity="0"/>

      <body name="integrated_sensor_rig" pos="0 {mast_y_m:.4f} {plate_z_m + 0.005:.4f}">
        <geom name="rig_base" type="box" pos="0 0 0.004" size="0.048 0.046 0.004" material="bracket_3dp" mass="0.10" contype="0" conaffinity="0"/>
        <geom name="rig_rear_leg_l" type="box" pos="-0.036 -0.038 0.038" size="0.005 0.006 0.034" material="bracket_3dp" contype="0" conaffinity="0"/>
        <geom name="rig_rear_leg_r" type="box" pos="0.036 -0.038 0.038" size="0.005 0.006 0.034" material="bracket_3dp" contype="0" conaffinity="0"/>
        <geom name="rig_front_wall" type="box" pos="0 0.034 0.018" size="0.046 0.005 0.016" material="bracket_3dp" contype="0" conaffinity="0"/>

        <body name="orbbec_gemini_pro" pos="0 0.052 0.018">
          <geom name="gemini_body" type="box" pos="0 0 0" size="0.045 0.0125 0.0125" material="gemini_mat" mass="0.12" contype="0" conaffinity="0"/>
          <geom name="gemini_front_glass" type="box" pos="0 0.013 0" size="0.038 0.001 0.008" material="gemini_lens" contype="0" conaffinity="0"/>
          <camera name="gemini_pro_rgbd" pos="0 0.018 0" xyaxes="1 0 0 0 0 1" fovy="58"/>
        </body>

        <body name="livox_mid360s_tilted" pos="0 -0.002 0.058" euler="-0.52 0 0">
          <geom name="rig_slope_plate" type="box" pos="0 0 -0.004" size="0.042 0.044 0.004" material="bracket_3dp" contype="0" conaffinity="0"/>
          <geom name="mid360_heatsink" type="box" pos="0 0 0.016" size="0.033 0.033 0.016" material="lidar_silver" mass="0.265" contype="0" conaffinity="0"/>
          <geom name="mid360_dome" type="sphere" pos="0 0 0.034" size="0.029" material="lidar_dome_blue" contype="0" conaffinity="0"/>
          <geom name="mid360_cage_ring" type="cylinder" pos="0 0 0.034" size="0.032 0.003" material="bracket_3dp" contype="0" conaffinity="0"/>
          <geom name="mid360_cage_arch1" type="capsule" fromto="-0.031 0 0.034 0 0 0.066" size="0.0025" material="bracket_3dp" contype="0" conaffinity="0"/>
          <geom name="mid360_cage_arch2" type="capsule" fromto="0.031 0 0.034 0 0 0.066" size="0.0025" material="bracket_3dp" contype="0" conaffinity="0"/>
          <geom name="mid360_cage_arch3" type="capsule" fromto="0 -0.031 0.034 0 0 0.066" size="0.0025" material="bracket_3dp" contype="0" conaffinity="0"/>
          <geom name="mid360_cage_arch4" type="capsule" fromto="0 0.031 0.034 0 0 0.066" size="0.0025" material="bracket_3dp" contype="0" conaffinity="0"/>
          <geom name="mid360_fov_plane" type="cylinder" pos="0 0 0.044" size="0.46 0.0015" material="fov_mat" contype="0" conaffinity="0"/>
          <camera name="livox_mid360s_pov" pos="0 0.040 0.044" xyaxes="1 0 0 0 0 1" fovy="65"/>
        </body>
      </body>

      <!-- 7. Four Independent Spring-Damper Suspensions + Front ±39° Ackermann Steering -->
      <body name="susp_fl" pos="{-tr_half:.4f} {wb_half:.4f} {w_r:.4f}">
        <joint name="j_susp_fl" type="slide" axis="0 0 1" range="-0.025 0.025" stiffness="2200" damping="110" springref="0.012"/>
        <geom name="arm_fl_lo" type="capsule" fromto="0.135 0 0.01 0.02 0 -0.01" size="0.006" material="arm_steel" contype="0" conaffinity="0"/>
        <geom name="arm_fl_up" type="capsule" fromto="0.135 0 0.045 0.02 0 0.025" size="0.005" material="arm_steel" contype="0" conaffinity="0"/>
        <geom name="shock_fl" type="capsule" fromto="0.12 0 0.125 0.035 0 0.01" size="0.015" material="shock_red" contype="0" conaffinity="0"/>
        <body name="steer_fl" pos="0 0 0">
          <joint name="j_steer_fl" type="hinge" axis="0 0 1" range="{-steer_lim:.4f} {steer_lim:.4f}" damping="2.0"/>
          <inertial pos="0 0 0" mass="0.35" diaginertia="0.001 0.001 0.001"/>
          <body name="wheel_fl" pos="0 0 0">
            <joint name="j_wheel_fl" type="hinge" axis="1 0 0" damping="0.05"/>
            <geom name="tire_fl" type="cylinder" quat="0.7071 0 0.7071 0" size="{w_r:.4f} {w_half_w:.4f}" material="tire_mat" mass="0.85" friction="1.2 0.01 0.001"/>
            <geom name="hub_fl" type="cylinder" quat="0.7071 0 0.7071 0" size="{w_r*0.58:.4f} {w_half_w+0.002:.4f}" material="hub_mat" contype="0" conaffinity="0"/>
          </body>
        </body>
      </body>

      <body name="susp_fr" pos="{tr_half:.4f} {wb_half:.4f} {w_r:.4f}">
        <joint name="j_susp_fr" type="slide" axis="0 0 1" range="-0.025 0.025" stiffness="2200" damping="110" springref="0.012"/>
        <geom name="arm_fr_lo" type="capsule" fromto="-0.135 0 0.01 -0.02 0 -0.01" size="0.006" material="arm_steel" contype="0" conaffinity="0"/>
        <geom name="arm_fr_up" type="capsule" fromto="-0.135 0 0.045 -0.02 0 0.025" size="0.005" material="arm_steel" contype="0" conaffinity="0"/>
        <geom name="shock_fr" type="capsule" fromto="-0.12 0 0.125 -0.035 0 0.01" size="0.015" material="shock_red" contype="0" conaffinity="0"/>
        <body name="steer_fr" pos="0 0 0">
          <joint name="j_steer_fr" type="hinge" axis="0 0 1" range="{-steer_lim:.4f} {steer_lim:.4f}" damping="2.0"/>
          <inertial pos="0 0 0" mass="0.35" diaginertia="0.001 0.001 0.001"/>
          <body name="wheel_fr" pos="0 0 0">
            <joint name="j_wheel_fr" type="hinge" axis="1 0 0" damping="0.05"/>
            <geom name="tire_fr" type="cylinder" quat="0.7071 0 0.7071 0" size="{w_r:.4f} {w_half_w:.4f}" material="tire_mat" mass="0.85" friction="1.2 0.01 0.001"/>
            <geom name="hub_fr" type="cylinder" quat="0.7071 0 0.7071 0" size="{w_r*0.58:.4f} {w_half_w+0.002:.4f}" material="hub_mat" contype="0" conaffinity="0"/>
          </body>
        </body>
      </body>

      <body name="susp_rl" pos="{-tr_half:.4f} {-wb_half:.4f} {w_r:.4f}">
        <joint name="j_susp_rl" type="slide" axis="0 0 1" range="-0.025 0.025" stiffness="2400" damping="120" springref="0.012"/>
        <geom name="arm_rl_lo" type="capsule" fromto="0.135 0 0.01 0.02 0 -0.01" size="0.006" material="arm_steel" contype="0" conaffinity="0"/>
        <geom name="arm_rl_up" type="capsule" fromto="0.135 0 0.045 0.02 0 0.025" size="0.005" material="arm_steel" contype="0" conaffinity="0"/>
        <geom name="shock_rl" type="capsule" fromto="0.12 0 0.125 0.035 0 0.01" size="0.015" material="shock_red" contype="0" conaffinity="0"/>
        <body name="wheel_rl" pos="0 0 0">
          <joint name="j_wheel_rl" type="hinge" axis="1 0 0" damping="0.05"/>
          <geom name="tire_rl" type="cylinder" quat="0.7071 0 0.7071 0" size="{w_r:.4f} {w_half_w:.4f}" material="tire_mat" mass="0.85" friction="1.2 0.01 0.001"/>
          <geom name="hub_rl" type="cylinder" quat="0.7071 0 0.7071 0" size="{w_r*0.58:.4f} {w_half_w+0.002:.4f}" material="hub_mat" contype="0" conaffinity="0"/>
        </body>
      </body>

      <body name="susp_rr" pos="{tr_half:.4f} {-wb_half:.4f} {w_r:.4f}">
        <joint name="j_susp_rr" type="slide" axis="0 0 1" range="-0.025 0.025" stiffness="2400" damping="120" springref="0.012"/>
        <geom name="arm_rr_lo" type="capsule" fromto="-0.135 0 0.01 -0.02 0 -0.01" size="0.006" material="arm_steel" contype="0" conaffinity="0"/>
        <geom name="arm_rr_up" type="capsule" fromto="-0.135 0 0.045 -0.02 0 0.025" size="0.005" material="arm_steel" contype="0" conaffinity="0"/>
        <geom name="shock_rr" type="capsule" fromto="-0.12 0 0.125 -0.035 0 0.01" size="0.015" material="shock_red" contype="0" conaffinity="0"/>
        <body name="wheel_rr" pos="0 0 0">
          <joint name="j_wheel_rr" type="hinge" axis="1 0 0" damping="0.05"/>
          <geom name="tire_rr" type="cylinder" quat="0.7071 0 0.7071 0" size="{w_r:.4f} {w_half_w:.4f}" material="tire_mat" mass="0.85" friction="1.2 0.01 0.001"/>
          <geom name="hub_rr" type="cylinder" quat="0.7071 0 0.7071 0" size="{w_r*0.58:.4f} {w_half_w+0.002:.4f}" material="hub_mat" contype="0" conaffinity="0"/>
        </body>
      </body>
    </body>
  </worldbody>

  <actuator>
    <position name="act_steer_fl" joint="j_steer_fl" kp="60" ctrlrange="{-steer_lim:.4f} {steer_lim:.4f}"/>
    <position name="act_steer_fr" joint="j_steer_fr" kp="60" ctrlrange="{-steer_lim:.4f} {steer_lim:.4f}"/>
    <velocity name="act_drive_fl" joint="j_wheel_fl" kv="4.0" ctrlrange="-20 20"/>
    <velocity name="act_drive_fr" joint="j_wheel_fr" kv="4.0" ctrlrange="-20 20"/>
    <velocity name="act_drive_rl" joint="j_wheel_rl" kv="4.0" ctrlrange="-20 20"/>
    <velocity name="act_drive_rr" joint="j_wheel_rr" kv="4.0" ctrlrange="-20 20"/>
  </actuator>
</mujoco>
"""
    xml_path = MJ_DIR / "ackermann_rover.xml"
    xml_path.write_text(xml, encoding="utf-8")
    print("Wrote V4 (Option 1) MJCF:", xml_path)


if __name__ == "__main__":
    export_meshes_and_bom()
    write_mjcf()
