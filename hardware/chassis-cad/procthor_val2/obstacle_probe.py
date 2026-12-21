"""Exercise the simulated MID-360 guard with boxes at known initial distances."""

import argparse
import json
import sys
from pathlib import Path

import mujoco as mj
import numpy as np

from lidar_guard import LidarGuard
from lidar_view import LidarView
from tracking import ramp

BASE = Path(__file__).resolve().parent
sys.path.insert(0, str(BASE.parent))
from mujoco_lightnav import L, basis, drive


def probe(model, height, distance, crossing=False, tilt=23):
    d = mj.MjData(model)
    mj.mj_step(model, d, nstep=250)
    origin = d.qpos[:2].copy()
    forward, left = basis(d)
    sensor = LidarView(model)
    # Sensitivity experiment only. Rotate beams around the existing optical centre.
    a = np.deg2rad(tilt - 23)
    sensor.rays = sensor.rays @ np.array(
        [[1.0, 0, 0], [0, np.cos(a), -np.sin(a)], [0, np.sin(a), np.cos(a)]]
    )
    guard = LidarGuard(L)
    obstacle = model.geom(f"box_{height}").id
    body = model.body(f"fixture_{height}").mocapid[0]
    first = None
    for i in range(4300):
        t = i * 0.002
        offset = max(0.0, 0.9 - 0.4 * t) if crossing else 0.0
        d.mocap_pos[body, :2] = origin + distance * forward + offset * left
        if i % 50 == 0:
            mj.mj_forward(model, d)
            guard.ingest(t, d.qpos[:2].copy(), basis(d), sensor.scan(d))
        if i % 10 == 0:
            guard.update(t, d.qpos[:2], basis(d), 0.0, 0.0)
            if first is None and guard.limit < 0.25:
                first = t
        drive(d, 0.0, guard.apply(0.25 * ramp(t / 2), 0.002))
        mj.mj_step(model, d)
        contact = any(obstacle in (c.geom1, c.geom2) for c in d.contact)
        if contact or (guard.reason and np.linalg.norm(d.qvel[:2]) < 0.001):
            break
    return {
        "tilt_deg": tilt,
        "height_m": height,
        "initial_forward_m": distance,
        "crossing": crossing,
        "first_limit_s": first,
        "end_s": t,
        "reason": guard.reason,
        "contact": contact,
        "final_speed_mps": np.linalg.norm(d.qvel[:2]),
        "estimated_gap_m": guard.gap,
    }


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--tilt", type=int, choices=[23, 33, 40], default=23)
    args = parser.parse_args()
    heights = [0.05, 0.1, 0.16, 0.25, 0.4, 0.8]
    fixtures = "".join(
        f'<body name="fixture_{h}" mocap="true" pos="{-10 - i} -10 {h / 2}"><geom name="box_{h}" type="box" size="0.18 0.06 {h / 2}" group="0"/></body>'
        for i, h in enumerate(heights)
    )
    xml = (BASE / "apartment_rover.xml").read_text()
    model = mj.MjModel.from_xml_string(xml.replace("<worldbody>", "<worldbody>" + fixtures, 1))
    for case in [(h, 0.9) for h in heights] + [(0.05, 1.6), (0.1, 1.6), (0.8, 1.6, True)]:
        print(json.dumps(probe(model, *case, tilt=args.tilt)), flush=True)
