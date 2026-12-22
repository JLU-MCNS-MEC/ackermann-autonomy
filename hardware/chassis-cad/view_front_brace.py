"""Inspect the optional front stay on the actual MuJoCo chassis model."""

import argparse
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw, ImageFont

import mujoco as mj

BASE = Path(__file__).resolve().parent
W, H = 600, 536
VIEWS = {
    "前侧视图": (209, -12, 1.30, (0, 0, 0.288)),
    "正侧视图": (180, -4, 1.15, (0, 0, 0.30)),
    "正前视图": (270, -7, 1.20, (0, 0, 0.30)),
    "连接细节": (213, -10, 0.57, (0, 0.155, 0.417)),
}


class Comparison:
    def __init__(self, single=False):
        self.single = single
        self.model = m = mj.MjModel.from_xml_path(
            str(
                BASE
                / ("mujoco/ackermann_single.xml" if single else "mujoco/ackermann_front_brace.xml")
            )
        )
        m.vis.headlight.diffuse[:] = 0.48
        m.vis.headlight.ambient[:] = 0.28
        m.light_diffuse[:] *= 0.46
        m.light_specular[:] *= 0.3
        m.mat("floor_mat").rgba[:3] = 0.78
        m.vis.global_.offwidth = 2 * W
        m.vis.global_.offheight = 2 * H
        m.vis.quality.shadowsize = 2048
        m.vis.map.znear = 0.002
        for name in ["cone_front_1", "cone_front_2", "box_side", "mid360_fov_plane"]:
            m.geom(name).rgba[3] = 0
        self.data = mj.MjData(m)
        mj.mj_forward(m, self.data)
        self.renderer = mj.Renderer(m, 2 * H, 2 * W)
        self.camera = mj.MjvCamera()
        mj.mjv_defaultCamera(self.camera)
        self.select("前侧视图")

    def select(self, label):
        c = self.camera
        c.azimuth, c.elevation, c.distance, c.lookat[:] = VIEWS[label]

    def image(self, braced, fast=False):
        if self.single:
            for key in ["mast_visual", "mast_top_plate"]:
                self.model.geom(key).rgba[3] = int(not braced)
        for key in (
            ["s1_post", "s1_sides", "s1_front", "s1_mount"]
            if self.single
            else ["front_stay", "front_clevis", "front_pins"]
        ):
            self.model.geom(key).rgba[3] = int(braced)
        self.renderer.update_scene(self.data, camera=self.camera)
        self.renderer.scene.flags[mj.mjtRndFlag.mjRND_REFLECTION] = False
        self.renderer.scene.flags[mj.mjtRndFlag.mjRND_SHADOW] = not fast
        return Image.fromarray(self.renderer.render())

    def save(self):
        result = Image.new("RGB", (2 * W + 60, H + 108), "#f3f6f9")
        draw = ImageDraw.Draw(result)
        font = "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc"
        for i, (label, color) in enumerate(
            [
                ("原车  /  左右斜撑", "#284059"),
                (
                    ("单立柱  /  左右及前方三斜撑" if self.single else "改装  /  增加中央前斜撑"),
                    "#ad4509",
                ),
            ]
        ):
            x = 20 + i * (W + 20)
            draw.text((x, 10), label, fill=color, font=ImageFont.truetype(font, 23))
            result.paste(self.image(i).resize((W, H), Image.Resampling.LANCZOS), (x, 58))
        draw.text(
            (20, H + 68),
            (
                "S1   /   蓝色为中央立柱，橙色为三根斜撑   ·   传感器位置与朝向不变"
                if self.single
                else "橙色为新增矩形管　·　双立柱前连接板 → 上层前横梁　·　传感器位置与朝向不变"
            ),
            font=ImageFont.truetype(font, 17),
            fill="#34495b",
        )
        result.save(BASE / ("output/S1_view.png" if self.single else "output/front_brace.png"))


def show(view):
    import tkinter as tk
    from tkinter import ttk

    from PIL import ImageTk

    root = tk.Tk()
    root.title(
        "3030 传感器架  ·  双立柱与单立柱 S1 对比"
        if view.single
        else "3030 底盘  ·  传感器立柱前斜撑对比"
    )
    root.configure(bg="#f3f6f9")
    root.geometry("+70+62")
    labels = []
    for col, (text, color) in enumerate(
        [
            ("原车   /   左右斜撑", "#263f56"),
            (("单立柱   /   三斜撑" if view.single else "改装   /   增加中央前斜撑"), "#ae460d"),
        ]
    ):
        tk.Label(
            root, text=text, bg="#f3f6f9", fg=color, font=("Noto Sans CJK SC", 15, "bold")
        ).grid(row=0, column=col, padx=15, pady=10, sticky="w")
        pane = tk.Label(root, borderwidth=0, cursor="fleur", bg="#f3f6f9")
        pane.grid(row=1, column=col, padx=10)
        labels.append(pane)

    def redraw(fast=False):
        for i, pane in enumerate(labels):
            img = view.image(i, fast).resize(
                (W, H), Image.Resampling.BILINEAR if fast else Image.Resampling.LANCZOS
            )
            pane.image = ImageTk.PhotoImage(img)
            pane.configure(image=pane.image)

    def choose(label):
        view.select(label)
        redraw()

    bar = tk.Frame(root, bg="#f3f6f9")
    bar.grid(row=2, columnspan=2, sticky="we", padx=12, pady=14)
    for label in VIEWS:
        ttk.Button(bar, text=label, command=lambda s=label: choose(s)).pack(side="left", padx=4)
    ttk.Button(bar, text="关闭", command=root.destroy).pack(side="right")
    tk.Label(
        bar,
        text=(
            "同步拖动旋转  ·  滚轮缩放  |  蓝色单立柱，橙色三斜撑"
            if view.single
            else "同步拖动旋转  ·  滚轮缩放  |  橙色为前斜撑，深灰为耳座"
        ),
        bg="#f3f6f9",
        fg="#42596e",
        font=("Noto Sans CJK SC", 11),
    ).pack(side="left", padx=18)
    prev = [0, 0]

    def start(e):
        prev[:] = e.x_root, e.y_root

    def drag(e):
        c = view.camera
        c.azimuth -= 0.45 * (e.x_root - prev[0])
        c.elevation = np.clip(c.elevation + 0.35 * (e.y_root - prev[1]), -85, 25)
        start(e)
        redraw(True)

    def zoom(e):
        view.camera.distance = np.clip(
            view.camera.distance * (0.9 if e.num == 4 else 1.1), 0.4, 2.5
        )
        redraw()

    for pane in labels:
        pane.bind("<ButtonPress-1>", start)
        pane.bind("<B1-Motion>", drag)
        pane.bind("<ButtonRelease-1>", lambda _: redraw())
        pane.bind("<Button-4>", zoom)
        pane.bind("<Button-5>", zoom)
    root.bind("<Escape>", lambda _: root.destroy())
    redraw()
    root.mainloop()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--save", action="store_true")
    parser.add_argument("--single", action="store_true")
    args = parser.parse_args()
    view = Comparison(args.single)
    try:
        view.save() if args.save else show(view)
    finally:
        view.renderer.close()
