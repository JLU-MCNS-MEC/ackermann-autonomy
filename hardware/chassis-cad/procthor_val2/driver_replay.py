"""Offline only. Replay target curvature through the repository's Python chassis controller."""

import argparse
import json
import sys
from dataclasses import replace
from pathlib import Path

import numpy as np
import yaml

BASE = Path(__file__).resolve().parent
HARDWARE = BASE.parents[2] / "src/ackermann_hardware"
sys.path.insert(0, str(HARDWARE))
sys.path.insert(0, str(BASE.parent))
from ackermann_hardware.chassis_controller import ChassisConfig, ChassisController
from ackermann_hardware.wheel_odometry import WheelOdometry
from mujoco_lightnav import L, R, W


class MemoryActuators:
    """The controller's only output sink. No devices or ROS publishers."""

    def initialize(self, center):
        return self.set_angle(center)

    def set_angle(self, value):
        self.angle = value
        return True

    def enable(self, value):
        self.enabled = value
        return True

    def set_rpm(self, left, right):
        self.rpm = (left, right)
        return True


def load_config():
    cfg = yaml.safe_load((HARDWARE / "config/chassis.yaml").read_text())["chassis_driver"][
        "ros__parameters"
    ]
    return ChassisConfig(
        wheel_diameter_m=cfg["wheel_diameter"],
        track_width_m=cfg["track_width"],
        wheelbase_m=cfg["wheelbase"],
        max_motor_rpm=cfg["max_motor_rpm"],
        left_motor_invert=cfg["left_motor_invert"],
        right_motor_invert=cfg["right_motor_invert"],
        servo_center_deg=cfg["servo_center_deg"],
        servo_scale_deg_per_rad=cfg["servo_scale_deg_per_rad"],
        max_steering_rad=cfg["max_steering"],
        steering_rate_limit_rad_s=cfg["steering_rate_limit"],
        watchdog_s=cfg["command_timeout"],
    )


def evaluate(samples, cfg):
    if (
        samples.ndim != 2
        or samples.shape[1] != 3
        or len(samples) < 2
        or not np.isfinite(samples).all()
        or np.any(np.diff(samples[:, 0]) <= 0)
    ):
        raise ValueError("Expected increasing times, finite speed and curvature")
    sink = MemoryActuators()
    now = 0.0
    driver = ChassisController(sink, sink, cfg, lambda: now)
    odom = WheelOdometry(
        cfg.wheel_diameter_m, cfg.track_width_m, cfg.left_motor_invert, cfg.right_motor_invert
    )
    if not driver.initialize() or sink.enabled or not driver.set_enabled(True):
        raise RuntimeError("Unexpected memory driver state")
    errors = []
    for now, speed, k in samples:
        target = np.arctan(cfg.wheelbase_m * k)
        if not driver.command(speed, target):
            raise RuntimeError("Memory command failed")
        feedback = odom.wheel_state(*sink.rpm)
        errors.append(
            (
                abs(target) > cfg.max_steering_rad,
                abs(np.tan(driver.steering_rad) / cfg.wheelbase_m - k),
                abs(feedback.linear_speed_mps - speed),
                abs(feedback.yaw_rate_rad_s - speed * k),
                max(map(abs, sink.rpm)),
            )
        )
    now += 0.02
    driver.command(0.20, 0.0)
    if sink.rpm == (0, 0):
        raise RuntimeError("Watchdog stimulus failed")
    now += cfg.watchdog_s + 0.01
    stopped = driver.watchdog() and sink.rpm == (0, 0)
    driver.stop()
    if not stopped or sink.enabled:
        raise RuntimeError("Driver stop failed")
    clipped, curve, speed, yaw, rpm = np.array(errors).T
    return {
        "samples": len(samples),
        "steer_clipped": int(clipped.sum()),
        "peak_curvature_error": curve.max(),
        "peak_rpm": int(rpm.max()),
        "peak_speed_error_mps": speed.max(),
        "peak_yaw_rate_error_radps": yaw.max(),
        "watchdog_stopped": stopped,
    }


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("runs", type=Path, nargs="+")
    args = parser.parse_args()
    default = load_config()
    matched = replace(default, wheel_diameter_m=2 * R, wheelbase_m=L, track_width_m=W)
    results = {}
    for folder in args.runs:
        samples = np.load(folder / "physics.npy")[::10, :3]
        results[folder.name] = {
            "yaml": evaluate(samples, default),
            "mjcf_geometry": evaluate(samples, matched),
        }
    print(json.dumps(results, indent=2))
