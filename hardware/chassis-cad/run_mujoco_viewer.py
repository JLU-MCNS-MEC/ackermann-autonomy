#!/usr/bin/env python3
"""
Interactive macOS MuJoCo viewer for the Ackermann 3030-1.8 Rover.
Run via: .venv/bin/mjpython run_mujoco_viewer.py
  - Camera automatically tracks `base_link` (you can still freely orbit/zoom 360°!)
  - Default mode: stationary steering-bench (±39° smooth Ackermann sweep at origin, never runs off-screen)
  - Press '[' / ']' to cycle cameras: Tracking Free -> Front 3/4 -> Rear 3/4 -> Livox LiDAR POV -> Gemini RGB-D POV
  - Press Space to pause/resume; drag `act_drive_*` sliders in Control panel to drive around!
"""

import math
import time
from pathlib import Path
import mujoco
import mujoco.viewer

XML_PATH = Path(__file__).parent / "mujoco" / "ackermann_rover.xml"
WHEELBASE = 0.435
TRACK = 0.450
MAX_STEER_DEG = 39.0


def ackermann_pair(inner_deg: float):
    if abs(inner_deg) < 0.05:
        return 0.0, 0.0
    rad = math.radians(abs(inner_deg))
    r_in = WHEELBASE / math.tan(rad)
    out_rad = math.atan(WHEELBASE / (r_in + TRACK))
    if inner_deg > 0:
        return +rad, +out_rad
    return -out_rad, -rad


def main():
    model = mujoco.MjModel.from_xml_path(str(XML_PATH))
    data = mujoco.MjData(model)
    base_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "base_link")

    with mujoco.viewer.launch_passive(model, data) as viewer:
        # Track the rover automatically so it NEVER leaves the viewport
        viewer.cam.type = mujoco.mjtCamera.mjCAMERA_TRACKING
        viewer.cam.trackbodyid = base_id
        viewer.cam.distance = 1.25
        viewer.cam.azimuth = 132.0
        viewer.cam.elevation = -20.0

        t0 = time.time()
        while viewer.is_running():
            step_start = time.time()
            t = step_start - t0

            # Stationary steering-bench demo: gently sweep front wheels ±39° Ackermann at origin
            steer_deg = MAX_STEER_DEG * math.sin(0.65 * t)
            fl_rad, fr_rad = ackermann_pair(steer_deg)
            data.ctrl[0] = fl_rad
            data.ctrl[1] = fr_rad
            # Keep wheels stationary (set to 0) so rover stays centered for inspection;
            # user can drag act_drive_* sliders in the right panel whenever they want to drive!

            mujoco.mj_step(model, data)
            viewer.sync()

            dt = model.opt.timestep - (time.time() - step_start)
            if dt > 0:
                time.sleep(dt)


if __name__ == "__main__":
    main()
