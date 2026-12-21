"""Independent camera, range scan and dashboard workers for the Linux simulator."""

import os
import time
from collections import deque
from queue import Empty, Full

import mujoco as mj
import numpy as np
from PIL import Image

import drive_dashboard as dashboard
from lidar_view import LidarView


def offer(channel, message):
    try:
        channel.put_nowait(message)
        return True
    except Full:
        return False


def latest(channel, previous):
    while True:
        try:
            previous = channel.get_nowait()
        except Empty:
            return previous


def camera(model, channel, ipc):
    data = mj.MjData(model)
    history = deque(maxlen=16)
    with mj.Renderer(model, 360, 480, max_geom=10000) as renderer:
        while True:
            pose, hint = channel.get()
            data.qpos[:] = pose
            mj.mj_forward(model, data)
            renderer.update_scene(data, camera="gemini_pro_rgbd")
            history.append(renderer.render().copy())
            if hint is not None:
                np.savez(ipc / "new.npz", instruction=hint, frames=np.asarray(history))
                os.replace(ipc / "new.npz", ipc / "request.npz")
                history.clear()


def scan(model, channel, panels, out, returns):
    data = mj.MjData(model)
    lidar = LidarView(model)
    with (out / "scans.csv").open("w", buffering=1) as log:
        while True:
            stamp, pose = latest(channel, channel.get())
            data.qpos[:] = pose
            mj.mj_forward(model, data)
            points = lidar.scan(data)
            if returns is not None:
                rotation = data.xmat[lidar.base].reshape(3, 3)
                axes = np.array([rotation[:2, 1], -rotation[:2, 0]])
                offer(returns, (stamp, data.xpos[lidar.base, :2].copy(), axes, points))
            if panels is not None:
                offer(panels, lidar.panel(data, points))
            log.write(f"{time.monotonic()},{stamp},{len(points)}\n")


def render(model, channel, panels, out, finished):
    dashboard.attach_live(out, model)
    model.vis.quality.offsamples = 0
    cloud = (Image.new("RGB", (376, 167), "#101d26"), 0)
    deadline = time.monotonic()
    previous = None
    with (
        mj.Renderer(model, 315, 420, max_geom=10000) as renderer,
        (out / "render.csv").open("w", buffering=1) as log,
    ):
        renderer.scene.flags[mj.mjtRndFlag.mjRND_SHADOW] = False
        while True:
            time.sleep(max(0, deadline - time.monotonic()))
            row, pose, record, cfg, hits, terminal = latest(channel, channel.get())
            cloud = latest(panels, cloud)
            # Keep one graph sample per 50 ms, updating the latest camera pose at display rate.
            sample = round(row["t_s"] * 20)
            dashboard.records[row["round"]] = record
            dashboard.hits = hits
            for seq, value in (
                (dashboard.rows, row),
                (dashboard.poses, pose),
                (dashboard.trail, np.asarray(pose[:2])),
                (dashboard.times, row["t_s"]),
                (dashboard.vel, row["speed_mps"]),
                (dashboard.cmdv, row["cmd_mps"]),
                (dashboard.acc, row["tangential_accel_mps2"]),
            ):
                if sample == previous:
                    seq[-1] = value
                else:
                    seq.append(value)
            previous = sample
            image = dashboard.draw(renderer, len(dashboard.rows) - 1, cfg, cloud)
            image.save(out / "frame.tmp", format="JPEG", quality=90)
            os.replace(out / "frame.tmp", out / "frame.jpg")
            log.write(f"{time.monotonic()},{row['t_s']}\n")
            deadline = max(deadline + 1 / 30, time.monotonic())
            if terminal:
                finished.set()
                return


class Views:
    def __init__(self, model, out, headless, guarded=False):
        import multiprocessing as mp

        # Fork only before creating an EGL context. Each child owns its model and data.
        ctx = mp.get_context("fork")
        self.frames = ctx.Queue(8)
        self.screen = ctx.Queue(6)
        self.rays = ctx.Queue(2)
        self.panels = ctx.Queue(3)
        self.finished = ctx.Event()
        self.headless = headless
        self.jobs = [
            ctx.Process(target=camera, args=(model, self.frames, out / "ipc"), daemon=True)
        ]
        self.returns = ctx.Queue(3)
        if not headless or guarded:
            self.jobs.append(
                ctx.Process(
                    target=scan,
                    args=(
                        model,
                        self.rays,
                        None if headless else self.panels,
                        out,
                        self.returns if guarded else None,
                    ),
                    daemon=True,
                )
            )
        if not headless:
            self.jobs.append(
                ctx.Process(
                    target=render,
                    args=(model, self.screen, self.panels, out, self.finished),
                    daemon=True,
                )
            )

    def __enter__(self):
        for job in self.jobs:
            job.start()
        return self

    def __exit__(self, *exc):
        for channel in (self.frames, self.screen, self.rays, self.panels, self.returns):
            channel.cancel_join_thread()
        for job in self.jobs:
            if job.is_alive():
                job.terminate()
            job.join(2)
            if job.is_alive():
                job.kill()
                job.join()
