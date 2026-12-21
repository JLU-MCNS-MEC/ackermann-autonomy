import argparse
import csv
import json
import math
import os
import sys
import time
from pathlib import Path

import mujoco as mj
import numpy as np

import drive_dashboard as dashboard
from horizon import route_limit
from tracking import Tracker, choose_prediction

base = Path(__file__).resolve().parent
sys.path.insert(0, str(base.parent))
from mujoco_lightnav import GEMINI, KMAX, L, basis, drive

parser = argparse.ArgumentParser(description="Run the ProcTHOR Ackermann closed loop.")
parser.add_argument("output", type=Path)
parser.add_argument(
    "--realtime", action="store_true", help="Asynchronous sensors and paced physics on Linux"
)
parser.add_argument("--headless", action="store_true", help="Skip dashboard rendering")
parser.add_argument(
    "--route-supervised",
    action="store_true",
    help="In this static simulation only, let a clear route take over on model STOP",
)
parser.add_argument(
    "--request-interval-ms",
    type=int,
    choices=range(100, 1001, 100),
    default=600,
    help="Minimum time between inference requests at 10 Hz camera sampling",
)
parser.add_argument(
    "--lidar-guard",
    action="store_true",
    help="Use point cloud speed and stop decisions instead of scene arc queries",
)
parser.add_argument(
    "--vehicle-hint",
    action="store_true",
    help="Add physical steering constraints to the navigation instruction",
)
parser.add_argument(
    "--horizon", action="store_true", help="Fit the remaining timed trajectory to an Ackermann arc"
)
parser.add_argument(
    "--scan-map", type=Path, help="Localize using encoder deltas and XYZ map matching"
)
parser.add_argument("--route", type=Path, help="Alternate preplanned route from the same start")
parser.add_argument(
    "--stress-seed",
    type=int,
    help="Inject scan noise, dropout, encoder scale bias and 60 ms actuation delay",
)
parser.add_argument(
    "--curvature-cap", type=float, help="Additional rear-axle curvature cap in inverse metres"
)
parser.add_argument(
    "--guard-delay-ms",
    type=int,
    default=0,
    help="Additional actuation latency in the guard braking envelope",
)
args = parser.parse_args()
if args.guard_delay_ms < 0 or args.guard_delay_ms and not args.lidar_guard:
    parser.error("Use --lidar-guard and nonnegative guard delay")
if args.curvature_cap is not None and (not args.realtime or not 0 < args.curvature_cap <= KMAX):
    parser.error("Use a positive curvature within the MJCF steering limit and --realtime")
if (args.route or args.horizon or args.scan_map) and not args.realtime:
    parser.error("Route, horizon and map options require --realtime")
if args.scan_map and not args.lidar_guard:
    parser.error("--scan-map requires --lidar-guard")
if args.stress_seed is not None and (args.stress_seed < 0 or not args.scan_map):
    parser.error("Use a nonnegative seed and --scan-map")
if args.route and not args.headless:
    parser.error("Alternate routes require --headless because the dashboard has a fixed map")
if (args.lidar_guard or args.vehicle_hint) and not args.realtime:
    parser.error("Lidar guard and vehicle hints require --realtime")
if not args.realtime and args.request_interval_ms != 600:
    parser.error("--request-interval-ms requires --realtime")
out = args.output
ipc = out / "ipc"
reference = json.loads((args.route or base / "reference_route.json").read_text())
try:
    curvature_limit = route_limit(reference, args.curvature_cap, KMAX)
except ValueError as exc:
    parser.error(str(exc))
route = np.asarray(reference["waypoints_xy"])
model = mj.MjModel.from_xml_path(str(base / "apartment_rover.xml"))
model.geom("mid360_fov_plane").rgba[3] = 0
model.vis.global_.offheight = 360
data = mj.MjData(model)
probe = mj.MjData(model)
mj.mj_step(model, data, nstep=250)
robot = np.zeros(model.nbody, bool)
robot[model.body("base_link").id] = True
for i in range(1, model.nbody):
    robot[i] |= robot[model.body_parentid[i]]
robot = robot[model.geom_bodyid]
floor = model.geom("floor").id


def contact(d):
    return any(
        robot[c.geom1] != robot[c.geom2] and floor not in (c.geom1, c.geom2) for c in d.contact
    )


def clear_arc(xy, frame, k, distance):
    """Sweep the body center about the rear axle over the next control horizon."""
    heading = math.atan2(frame[0, 1], frame[0, 0])
    probe.qpos[:] = data.qpos
    for dist in np.linspace(0, distance, 1 + math.ceil(distance / 0.025))[1:]:
        a = k * dist
        dx, dy = (dist, 0.0) if abs(k) < 1e-6 else (math.sin(a) / k, (1 - math.cos(a)) / k)
        offset = np.array([dx + L / 2 * (math.cos(a) - 1), dy + L / 2 * math.sin(a)])
        probe.qpos[:2] = xy + offset @ frame
        h = (heading + a - math.pi / 2) / 2
        probe.qpos[3:7] = [math.cos(h), 0, 0, math.sin(h)]
        mj.mj_forward(model, probe)
        if contact(probe):
            return False
    return True


if args.realtime:
    from realtime_drive import run

    def contact_pair(g, h):
        return robot[g] != robot[h] and floor not in (g, h)

    run(
        args,
        model,
        data,
        reference,
        contact,
        contact_pair,
        clear_arc,
        drive,
        basis,
        L,
        curvature_limit,
    )
    sys.exit(0)


def request(renderer, history, hint):
    renderer.update_scene(data, camera=GEMINI)
    history.append(renderer.render().copy())
    np.savez(ipc / "new.npz", instruction=hint, frames=history)
    os.replace(ipc / "new.npz", ipc / "request.npz")
    history.clear()
    deadline = time.monotonic() + 600
    response = ipc / "response.json"
    while not response.exists():
        if (out / "close").exists():
            return None
        if time.monotonic() > deadline:
            raise TimeoutError("LightNav inference timeout")
        time.sleep(0.02)
    record = json.loads(response.read_text())
    response.unlink()
    return record


tracker = Tracker(route, reference["yaw_rad"], L, KMAX)
dashboard.attach_live(out, model)
dt = model.opt.timestep
start_time = data.time
history = []
physics = []
writer = None
state = "tracking"
headless = args.headless
supervised = args.route_supervised
cfg = {}
last_render = 0.0
with (
    mj.Renderer(model, 360, 480, max_geom=10000) as renderer,
    (out / "rounds.jsonl").open("w", buffering=1) as log,
    (out / "drive_telemetry.csv").open("w", buffering=1) as telemetry,
    (out / "contacts.jsonl").open("w") as collisions,
):
    for tick in range(3000):
        while True:
            if (out / "camera.json").exists():
                cfg = json.loads((out / "camera.json").read_text())
            if (out / "close").exists() or not cfg.get("paused"):
                break
            time.sleep(0.05)
        if (out / "close").exists():
            state = "closed"
            break
        xy = data.qpos[:2].copy()
        frame = basis(data)
        now = data.time - start_time
        desired, target = tracker.aim(xy, frame, now)
        if tick % 12 == 0 and tracker.stop_time is None:
            n = tick // 12 + 1
            goal = route[min(len(route) - 1, tracker.progress + 18)]
            f, l = frame @ (goal - xy)
            hint = f"Roll forward along the open floor. Follow the path using a gradual steering arc. The next route point is {f:.2f} m ahead and {abs(l):.2f} m to the {'left' if l > 0 else 'right'}. Steer toward it."
            record = request(renderer, history, hint)
            if record is None:
                state = "closed"
                break
            pred = np.asarray(record["waypoints"])
            index, model_k = choose_prediction(pred, desired, KMAX, L)
            points = xy + pred[:, :2] @ frame
            if record["stop"]:
                if not supervised:
                    state = "model STOP"
                index = None
            if index is not None and not clear_arc(xy, frame, model_k, 0.20):
                index = None
            source = "model + route" if index is not None else "route recovery"
            if record["stop"]:
                source = "route after STOP" if supervised else "model STOP"
            if state == "tracking" and not clear_arc(xy, frame, desired, 0.20):
                state = "blocked"
            if index is not None:
                target = points[index]
            record.update(
                round=n,
                start_xy=xy.tolist(),
                hint=hint,
                progress=tracker.progress,
                selected=None if index is None else index + 1,
                world_xy=points.tolist(),
                target_source=source,
                target_xy=target.tolist(),
                state=state,
            )
            log.write(json.dumps(record) + "\n")
            if state != "tracking":
                break
        elif tick % 2 == 0 and tracker.stop_time is None:
            renderer.update_scene(data, camera=GEMINI)
            history.append(renderer.render().copy())
        if index is not None and tracker.stop_time is None:
            desired += 0.4 * np.clip(model_k - desired, -0.2, 0.2)
            target = points[index]
        if writer is None:
            row = dashboard.sample_live(data, n, state, source, index, target, points, 0.0, 0.0)
            writer = csv.DictWriter(telemetry, fieldnames=row)
            writer.writeheader()
            writer.writerow(row)
        for j in range(25):
            k, speed = tracker.command(now + j * dt, dt, desired)
            drive(data, k, speed)
            mj.mj_step(model, data)
            physics.append((data.time - start_time, speed, k, *data.qvel[:2]))
            if contact(data):
                for c in data.contact:
                    g, h = c.geom1, c.geom2
                    if robot[g] == robot[h] or floor in (g, h):
                        continue
                    if not robot[g]:
                        g, h = h, g
                    event = {
                        "t": data.time - start_time,
                        "round": n,
                        "robot_geom": model.geom(g).name,
                        "scene_geom": model.geom(h).name,
                        "xyz": c.pos.tolist(),
                        "dist_m": float(c.dist),
                    }
                    dashboard.hits.append(event)
                    collisions.write(json.dumps(event) + "\n")
                state = "obstacle contact"
                break
        if state == "tracking" and tracker.stop_time is not None and now - tracker.stop_time >= 2.4:
            state = (
                "goal reached"
                if np.linalg.norm(data.qpos[:2] - route[-1]) < 0.18
                and np.linalg.norm(data.qvel[:2]) < 0.01
                else "goal missed"
            )
        row = dashboard.sample_live(
            data, n, state, source, index, target, points, speed, (j + 1) * dt
        )
        writer.writerow(row)
        if not headless and time.monotonic() - last_render >= 0.12:
            canvas = dashboard.draw(renderer, len(dashboard.rows) - 1, cfg)
            canvas.save(out / "frame.tmp", format="JPEG", quality=88)
            os.replace(out / "frame.tmp", out / "frame.jpg")
            last_render = time.monotonic()
        if state != "tracking":
            break
    else:
        state = "timeout"
    drive(data, tracker.k, 0.0)
    summary = {
        "route_supervised": supervised,
        "state": state,
        "progress": tracker.progress,
        "time_s": data.time - start_time,
        "error_m": float(np.linalg.norm(data.qpos[:2] - route[-1])),
        "contacts": dashboard.hits,
    }
    np.save(out / "physics.npy", np.asarray(physics))
    np.save(out / "drive_poses.npy", np.asarray(dashboard.poses))
    (out / "scene_contacts.json").write_text(json.dumps(summary, indent=2))
    print(summary)
