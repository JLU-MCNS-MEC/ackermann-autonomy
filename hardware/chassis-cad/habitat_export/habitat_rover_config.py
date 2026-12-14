"""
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
