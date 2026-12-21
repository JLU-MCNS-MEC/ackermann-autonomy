"""Paced 500 Hz simulation. Inference has at most one outstanding request."""

import csv
import json
import time
from collections import deque

import numpy as np

import drive_dashboard as dashboard
from horizon import CornerSpeed, fit_arc
from lidar_guard import LidarGuard
from realtime_views import Views, latest, offer
from scan_localization import Localizer
from scan_localization import axes as pose_axes
from tracking import Tracker, choose_prediction, ramp

MAX_AGE = 1.6
WATCHDOG = 2.5


def preview_distance(now, stop_time):
    """Integrate the remaining two-second quintic stop, with 2 cm of clearance."""
    if stop_time is None:
        return 0.20
    x = min(1.0, max(0.0, (now - stop_time) / 2))
    remaining = 0.5 * (0.5 - x + 2.5 * x**4 - 3 * x**5 + x**6)
    return min(0.20, remaining + 0.02)


def vehicle_hint(length, limit):
    if not all(np.isfinite(v) and v > 0 for v in (length, limit)):
        raise ValueError("Expected positive finite wheelbase and curvature limit")
    return (
        f" Wheelbase {length:.3f} m. Minimum rear-axle turning radius {1 / limit:.3f} m. "
        "Drive forward only. Cannot rotate in place. Use a gradual arc to change heading."
    )


def project(pred, origin, axes, xy, frame, age, desired, limit, length):
    """Re-express delayed camera predictions in the current vehicle frame."""
    if pred.shape != (10, 3) or not np.isfinite(pred).all():
        raise ValueError("Expected ten finite SE(2) predictions")
    world = origin + pred[:, :2] @ axes
    if not 0 <= age <= MAX_AGE:
        return world, None, None
    current = pred.astype(float, copy=True)
    current[:, :2] = (world - xy) @ frame.T
    index, k = choose_prediction(current, desired, limit, length)
    return world, index, k


def run(
    args, model, data, reference, contact, contact_pair, clear_arc, drive, basis, length, limit
):
    import mujoco as mj

    out = args.output
    reply = out / "ipc/response.json"
    if reply.exists() or (out / "ipc/request.npz").exists() or (out / "rounds.jsonl").exists():
        raise ValueError("Use a fresh output directory for each simulation")
    route = np.asarray(reference["waypoints_xy"])
    # Longer detours can exceed the original 150 s scenario timeout.
    timeout = max(150.0, 15.0 + np.linalg.norm(np.diff(route, axis=0), axis=1).sum() / 0.18)
    tracker = Tracker(route, reference["yaw_rad"], length, limit)
    dt = model.opt.timestep
    if not np.isclose(dt, 0.002):
        raise ValueError("Real-time controller requires a 2 ms model")
    dashboard.attach_live(out, model)
    start = data.time
    state = "tracking"
    n = step = 0
    pending = None
    last_request = -args.request_interval_ms
    last_valid = 0.0
    prediction_time = -10.0
    index = model_k = None
    target = None
    points = []
    source = "route recovery"
    speed = 0.0
    physics = []
    braking = None
    cfg = {}
    writer = None
    epoch = None
    row = None
    stop = False
    guard = LidarGuard(length, args.guard_delay_ms / 1000) if args.lidar_guard else None
    halted = None
    loc = None
    estimates = []
    stress = args.stress_seed is not None
    rng = np.random.default_rng(args.stress_seed)
    delay = deque([(0.0, 0.0)] * 30) if stress else deque()
    if args.scan_map:
        from mujoco_lightnav import R, W

        def encoders():
            return (
                -R
                * np.array([data.joint("j_wheel_r" + side).qpos[0] for side in "lr"])
                * (1.02 if stress else 1.0)
            )

        loc = Localizer(
            np.load(args.scan_map),
            route[0] + ([0.025, -0.02] if stress else [0, 0]),
            reference["yaw_rad"][0] + (0.015 if stress else 0.0),
            encoders(),
            length,
            W,
        )
    fit = None
    corner = CornerSpeed()

    with (
        Views(model, out, args.headless, args.lidar_guard) as views,
        (out / "guard.csv").open("w", buffering=1) as audit,
        (out / "rounds.jsonl").open("w", buffering=1) as log,
        (out / "drive_telemetry.csv").open("w", buffering=1) as telemetry,
        (out / "contacts.jsonl").open("w") as collisions,
    ):

        def display(terminal=False):
            if args.headless or row is None:
                return
            payload = (
                dict(row, action=state),
                data.qpos.copy(),
                dashboard.records[row["round"]],
                cfg,
                dashboard.hits,
                terminal,
            )
            if terminal and views.jobs[-1].is_alive():
                views.screen.put(payload, timeout=2.0)
                views.finished.wait(3.0)
            else:
                offer(views.screen, payload)

        if guard:
            audit.write("time_s,scan_s,gap_m,limit_mps,command_mps,reason\n")
            offer(views.rays, (0.0, data.qpos.copy()))
        warmup = time.monotonic()
        while True:
            now = step * dt
            if step % 10 == 0:
                if (out / "close").exists():
                    state = "closed"
                    break
                if (out / "camera.json").exists():
                    cfg = json.loads((out / "camera.json").read_text())
                if cfg.get("paused"):
                    before = time.monotonic()
                    display()
                    time.sleep(0.04)
                    if epoch is not None:
                        epoch += time.monotonic() - before
                    continue
                if any(not job.is_alive() for job in views.jobs):
                    state = "worker failure"
                    break
                sample = latest(views.returns, None) if guard and epoch is not None else None
                if loc:
                    loc.predict(now, encoders())
                    if sample is not None:
                        stamp, _, _, cloud = sample
                        if stress:
                            cloud = cloud[rng.random(len(cloud)) > 0.2]
                            cloud = cloud + rng.normal(0, 0.005, cloud.shape)
                        fix = loc.correct(stamp, cloud) if np.isfinite(cloud).all() else None
                        if fix is not None:
                            guard.ingest(stamp, *fix, cloud)
                        elif not len(cloud) or not np.isfinite(cloud).all():
                            guard.reason = "invalid scan"
                    xy, frame = loc.xy, pose_axes(loc.yaw)
                else:
                    xy = data.qpos[:2].copy()
                    frame = basis(data)
                    if sample is not None:
                        guard.ingest(*sample)
                desired, target = tracker.aim(xy, frame, now)
                if pending is not None and reply.exists():
                    record = json.loads(reply.read_text())
                    reply.unlink()
                    sent, origin, axes, hint, dispatched = pending
                    received = time.monotonic()
                    if "worker_received" in record and "worker_done" in record:
                        record["timing_ms"].update(
                            camera_and_send=(record.pop("worker_received") - dispatched) * 1000,
                            return_and_poll=(received - record.pop("worker_done")) * 1000,
                            end_to_end=(received - dispatched) * 1000,
                        )
                    pending = None
                    age = now - sent
                    n += 1
                    points, index, model_k = project(
                        np.asarray(record["waypoints"]),
                        origin,
                        axes,
                        xy,
                        frame,
                        age,
                        desired,
                        limit,
                        length,
                    )
                    if args.horizon:
                        fit = (np.asarray(record["waypoints"]), origin, axes)
                        index, model_k, record["fit_error_m"] = fit_arc(
                            *fit, xy, frame, age, desired, limit, length
                        )
                    prediction_time = sent
                    if age <= MAX_AGE:
                        last_valid = now
                    stop = record["stop"]
                    if stop:
                        index = None
                        if not args.route_supervised:
                            state = "model STOP"
                    if (
                        guard is None
                        and index is not None
                        and not clear_arc(xy, frame, model_k, 0.20)
                    ):
                        index = None
                    source = "model + route" if index is not None else "route recovery"
                    if stop:
                        source = "route after STOP" if args.route_supervised else "model STOP"
                    record.update(
                        round=n,
                        start_xy=origin.tolist(),
                        hint=hint,
                        progress=tracker.progress,
                        capture_s=sent,
                        age_s=age,
                        world_xy=points.tolist(),
                        selected=None if index is None else index + 1,
                        target_source=source,
                        target_xy=(target if index is None else points[index]).tolist(),
                        state=state,
                    )
                    log.write(json.dumps(record) + "\n")
                    if epoch is None:
                        epoch = time.monotonic()
                if state != "tracking":
                    break
                if now - last_valid >= WATCHDOG and braking is None and tracker.stop_time is None:
                    braking = now
                if (
                    (step or last_request < 0)
                    and step % 50 == 0
                    and tracker.stop_time is None
                    and braking is None
                ):
                    hint = None
                    if pending is None and step * 2 - last_request >= args.request_interval_ms:
                        goal = route[min(len(route) - 1, tracker.progress + 18)]
                        f, l = frame @ (goal - xy)
                        hint = f"Roll forward along the open floor. Follow the path using a gradual steering arc. The next route point is {f:.2f} m ahead and {abs(l):.2f} m to the {'left' if l > 0 else 'right'}. Steer toward it."
                    if hint is not None and args.vehicle_hint:
                        hint += vehicle_hint(length, limit)
                    dispatched = time.monotonic()
                    if offer(views.frames, (data.qpos.copy(), hint)) and hint is not None:
                        pending = (now, xy, frame, hint, dispatched)
                        last_request = step * 2
                if epoch is None:
                    if time.monotonic() - warmup > 600:
                        state = "startup timeout"
                        break
                    time.sleep(0.01)
                    continue
                # Expire predictions measured from capture, not from receipt.
                if args.horizon and index is not None:
                    index, model_k, _ = fit_arc(
                        *fit, xy, frame, now - prediction_time, desired, limit, length
                    )
                    if index is None:
                        source = "route recovery"
                if index is not None and (
                    now - prediction_time > MAX_AGE
                    or tracker.stop_time is not None
                    or frame[0] @ (points[index] - xy) < 0.06
                    or abs(model_k - desired) > 0.2
                ):
                    index = None
                    source = "route recovery"
                if index is not None:
                    desired += 0.4 * (model_k - desired)
                    target = points[index]
                if step % 50 == 0:
                    if guard is None and not clear_arc(
                        xy, frame, desired, preview_distance(now, tracker.stop_time)
                    ):
                        state = "blocked"
                        break
                    if (not args.headless or guard) and (step or not guard):
                        offer(views.rays, (now, data.qpos.copy()))
                if guard:
                    if loc:
                        if not step:
                            sample = latest(views.returns, None)
                            if sample is not None:
                                stamp, _, _, cloud = sample
                                fix = loc.correct(stamp, cloud)
                                if fix is not None:
                                    guard.ingest(stamp, *fix, cloud)
                        estimates.append(
                            [
                                now,
                                *xy,
                                loc.yaw,
                                loc.ratio,
                                np.linalg.norm(xy - data.qpos[:2]),
                                float(index is not None),
                            ]
                        )
                    elif not step:
                        sample = latest(views.returns, None)
                        if sample is not None:
                            guard.ingest(*sample)
                    guard.update(now, xy, frame, tracker.k, desired)
                    if guard.reason and halted is None:
                        halted = now
                    audit.write(
                        f"{now},{guard.stamp},{guard.gap},{guard.limit},{speed},{guard.reason or ''}\n"
                    )
            if step % 25 == 0:
                if halted is not None and now - halted >= 0.4:
                    state = guard.reason
                    if (
                        state == "lidar stop"
                        and tracker.stop_time is not None
                        and np.linalg.norm(data.qpos[:2] - route[-1]) < 0.18
                        and np.linalg.norm(data.qvel[:2]) < 0.01
                    ):
                        state = "goal reached"
                elif braking is not None and now - braking >= 1.0:
                    state = "inference timeout"
                elif tracker.stop_time is not None and now - tracker.stop_time >= 2.4:
                    state = (
                        "goal reached"
                        if np.linalg.norm(data.qpos[:2] - route[-1]) < 0.18
                        and np.linalg.norm(data.qvel[:2]) < 0.01
                        else "goal missed"
                    )
                elif now >= timeout:
                    state = "timeout"
                row = dashboard.sample_live(
                    data, n, state, source, index, target, points, speed, 0.05 if step else 0.0
                )
                if writer is None:
                    writer = csv.DictWriter(telemetry, fieldnames=row)
                    writer.writeheader()
                writer.writerow(row)
                if state != "tracking":
                    break
            if step % 5 == 0:
                display()
            for j in range(5):
                k, speed = tracker.command(step * dt, dt, desired)
                if args.horizon:
                    speed = min(speed, corner.update(k, dt))
                if braking is not None:
                    speed *= 1 - ramp((step * dt - braking) / 0.6)
                if guard:
                    speed = guard.apply(speed, dt)
                # Stress profile holds the actuator setpoint between 50 Hz updates.
                if not stress or step % 10 == 0:
                    held = (k, speed)
                delay.append(held)
                applied_k, applied_v = delay.popleft()
                drive(data, applied_k, applied_v)
                mj.mj_step(model, data)
                step += 1
                physics.append((data.time - start, applied_v, applied_k, *data.qvel[:2]))
                if contact(data):
                    state = "obstacle contact"
                    for c in data.contact:
                        g, h = c.geom1, c.geom2
                        if not contact_pair(g, h):
                            continue
                        event = {
                            "t": data.time - start,
                            "round": n,
                            "geoms": [model.geom(g).name, model.geom(h).name],
                            "xyz": c.pos.tolist(),
                            "dist_m": float(c.dist),
                        }
                        dashboard.hits.append(event)
                        collisions.write(json.dumps(event) + "\n")
                    break
            if state != "tracking":
                break
            time.sleep(max(0.0, epoch + step * dt - time.monotonic()))
        elapsed = time.monotonic() - epoch if epoch is not None else 0.0
        if step and len(dashboard.poses) < 1 + (step + 24) // 25:
            row = dashboard.sample_live(
                data, n, state, source, index, target, points, speed, (step % 25 or 25) * dt
            )
            writer.writerow(row)
        drive(data, tracker.k, 0.0)
        if loc:
            np.savetxt(
                out / "localization.csv",
                estimates,
                delimiter=",",
                header="t,x,y,yaw,inlier_ratio,error_m,model_active",
                comments="",
            )
        summary = {
            "horizon": args.horizon,
            "curvature_limit": limit,
            "guard_delay_ms": args.guard_delay_ms,
            "localization": "icp" if loc else "truth",
            "stress_seed": args.stress_seed,
            "route": args.route.name if args.route else "reference_route.json",
            "state": state,
            "route_supervised": args.route_supervised,
            "vehicle_hint": args.vehicle_hint,
            "lidar_guard": args.lidar_guard,
            "guard_reason": guard.reason if guard else None,
            "progress": tracker.progress,
            "time_s": step * dt,
            "wall_s": elapsed,
            "rounds": n,
            "error_m": float(np.linalg.norm(data.qpos[:2] - route[-1])),
            "contacts": dashboard.hits,
        }
        np.save(out / "physics.npy", np.asarray(physics))
        np.save(out / "drive_poses.npy", np.asarray(dashboard.poses))
        (out / "scene_contacts.json").write_text(json.dumps(summary, indent=2))
        print(summary, flush=True)
        if state != "closed":
            display(True)
