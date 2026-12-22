"""S3 assembly detail views, using the physical CAD meshes."""

import sys
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw, ImageFont

import mujoco as mj

BASE = Path(__file__).resolve().parent
OUT = BASE / "output"

views = {
    "整体": (224, -16, 0.79, (0, 0.115, 0.451)),
    "立柱底脚": (252, -22, 0.19, (0, 0.075, 0.323)),
    "侧撑两端": (90, -5, 0.36, (0.085, 0.075, 0.376)),
    "前撑上端": (209, -8, 0.183, (0, 0.105, 0.427)),
    "前撑下端": (208, -18, 0.174, (0, 0.23, 0.325)),
    "顶板角码": (230, 22, 0.232, (0, 0.075, 0.55)),
}


class Viewer:
    def __init__(self):
        self.m = m = mj.MjModel.from_xml_path(str(BASE / "mujoco/ackermann_s3.xml"))
        m.vis.global_.offwidth = 1680
        m.vis.global_.offheight = 1140
        m.vis.map.znear = 0.0006
        m.vis.headlight.diffuse[:] = 0.46
        m.vis.headlight.ambient[:] = 0.38
        m.light_diffuse[:] *= 0.37
        m.light_specular[:] *= 0.18
        m.mat("floor_mat").rgba[:3] = 0.8
        for i in range(m.ngeom):
            g = m.geom(i)
            if g.name.startswith(("legion", "laptop", "cone", "box_side", "mid360_fov")):
                g.rgba[3] = 0
        self.d = mj.MjData(m)
        mj.mj_forward(m, self.d)
        self.r = mj.Renderer(m, 1140, 1680)
        self.c = mj.MjvCamera()
        mj.mjv_defaultCamera(self.c)
        self.choose("整体")

    def choose(self, k):
        self.c.azimuth, self.c.elevation, self.c.distance, self.c.lookat[:] = views[k]

    def render(self, transparent=False, fast=False):
        for name in ["s3_post", "s3_brace", "chassis_visual", "s3_plate"]:
            self.m.geom(name).rgba[3] = 0.16 if transparent else 1
        self.r.update_scene(self.d, camera=self.c)
        self.r.scene.flags[mj.mjtRndFlag.mjRND_REFLECTION] = False
        self.r.scene.flags[mj.mjtRndFlag.mjRND_SHADOW] = not fast
        return Image.fromarray(self.r.render())

    def save(self):
        result = Image.new("RGB", (1500, 844), "#eef3f6")
        draw = ImageDraw.Draw(result)
        font = "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc"
        for i, label in enumerate(views):
            self.choose(label)
            x = 15 + i % 3 * 495
            y = 14 + i // 3 * 381
            draw.text(
                (x, y), f"0{i + 1}   {label}", font=ImageFont.truetype(font, 22), fill="#153751"
            )
            result.paste(self.render().resize((480, 326), Image.Resampling.LANCZOS), (x, y + 40))
        draw.text(
            (16, 781),
            "S3    /    3030 单立柱     ·     橙色  斜撑        蓝色  立柱        绿色  市售连接件        深灰  内六角螺钉        金色  螺母",
            font=ImageFont.truetype(font, 22),
            fill="#153751",
        )
        result.save(OUT / "S3_details.png")


def show(v):
    import tkinter as tk
    from tkinter import ttk

    from PIL import ImageTk

    root = tk.Tk()
    root.title("S3   /   3030 平切斜撑与 45° 斜边连接块")
    root.geometry("+130+55")
    bar = ttk.Frame(root, padding=8)
    bar.pack(fill="x")
    pane = tk.Label(root, cursor="fleur")
    pane.pack()
    transparent = tk.BooleanVar()

    def redraw(k=None, fast=False):
        if k:
            v.choose(k)
        pic = v.render(transparent.get(), fast).resize(
            (960, 651), Image.Resampling.BILINEAR if fast else Image.Resampling.LANCZOS
        )
        pane.image = ImageTk.PhotoImage(pic)
        pane.configure(image=pane.image)

    for k in views:
        ttk.Button(bar, text=k, command=lambda label=k: redraw(label)).pack(side="left", padx=2)
    ttk.Checkbutton(bar, text="透视槽内螺母", variable=transparent, command=redraw).pack(
        side="left", padx=8
    )
    ttk.Button(bar, text="关闭", command=root.destroy).pack(side="right")
    ttk.Label(
        root,
        text="拖动旋转   ·   滚轮缩放   |   绿色角码    深灰螺丝    金色螺母    ·    电脑已隐藏",
        padding=6,
    ).pack()
    prev = [0, 0]

    def start(e):
        prev[:] = [e.x, e.y]

    def drag(e):
        v.c.azimuth -= (e.x - prev[0]) * 0.4
        v.c.elevation = np.clip(v.c.elevation + (e.y - prev[1]) * 0.3, -88, 85)
        start(e)
        redraw(fast=True)

    def zoom(e):
        v.c.distance = np.clip(v.c.distance * (0.9 if e.num == 4 else 1.1), 0.075, 2)
        redraw()

    for key, cb in [
        ("<ButtonPress-1>", start),
        ("<B1-Motion>", drag),
        ("<ButtonRelease-1>", lambda _: redraw()),
        ("<Button-4>", zoom),
        ("<Button-5>", zoom),
    ]:
        pane.bind(key, cb)
    redraw()
    root.mainloop()


if __name__ == "__main__":
    v = Viewer()
    try:
        v.save() if "--save" in sys.argv else show(v)
    finally:
        v.r.close()
