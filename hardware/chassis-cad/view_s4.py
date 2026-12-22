"""S4 assembly detail views, using the physical CAD meshes."""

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
    "侧撑 150 mm": (90, -5, 0.36, (0.085, 0.075, 0.376)),
    "前撑上端": (209, -8, 0.183, (0, 0.105, 0.425)),
    "前撑下端": (208, -18, 0.174, (0, 0.23, 0.325)),
    "顶板角码": (230, 22, 0.232, (0, 0.075, 0.55)),
}


s5_views = {
    "整体": (222, -19, 0.81, (0, 0.11, 0.44)),
    "纵梁 130 mm": (192, -57, 0.382, (0, 0.155, 0.298)),
    "前撑 100 mm": (180, -3, 0.35, (0, 0.15, 0.36)),
    "前撑下端": (210, -18, 0.196, (0, 0.2, 0.313)),
    "纵梁侧面角码": (212, -19, 0.22, (0.025, 0.112, 0.29)),
    "铝板与柱顶角码": (226, 20, 0.275, (0, 0.085, 0.552)),
}


s6_views = {
    "整体": s5_views["整体"],
    "纵梁 130 mm": s5_views["纵梁 130 mm"],
    "前撑 100 mm": s5_views["前撑 100 mm"],
    "顶部前侧": (226, -12, 0.353, (0, 0.086, 0.564)),
    "托条底部": (224, 24, 0.298, (0, 0.081, 0.542)),
    "托条侧面": (177, -9, 0.244, (0.034, 0.085, 0.555)),
}


s7_views = {
    "整体": (220, -14, 1.1, (0, 0.02, 0.34)),
    "角码与屏幕": (180, 1, 0.216, (0, 0.062, 0.543)),
    "板下螺丝": (210, 42, 0.203, (0, 0.082, 0.56)),
    "板底正视": (270, 88, 0.147, (0, 0.09, 0.56)),
    "螺母位置": (270, -85, 0.170, (0, 0.081, 0.569)),
    "螺母特写": (212, -25, 0.062, (0.035, 0.096, 0.57)),
}


class Viewer:
    def __init__(self, rail=False):
        self.rail = rail
        self.views = s6_views if rail == "s6" else s5_views if rail else views
        self.key = "s6" if rail == "s6" else "s5" if rail else "s4"
        if rail == "s7":
            self.key = "s7"
            self.views = s7_views
            self.rail = False
        self.m = m = mj.MjModel.from_xml_path(str(BASE / f"mujoco/ackermann_{self.key}.xml"))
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
        self.label = k
        self.c.azimuth, self.c.elevation, self.c.distance, self.c.lookat[:] = self.views[k]

    def render(self, transparent=False, fast=False):
        for name in ["chassis_visual"] + [
            self.key + "_" + n
            for n in (
                ["post", "brace", "cap", "rail"]
                if self.key == "s6"
                else ["post", "brace", "plate", "rail"]
                if self.rail
                else ["post", "brace", "plate"]
            )
        ]:
            self.m.geom(name).rgba[3] = 0.16 if transparent else 1
        if self.rail and self.label == "纵梁 130 mm":
            self.m.geom(self.key + "_brace").rgba[3] = 0.14
        if self.key == "s7":
            for i in range(self.m.ngeom):
                g = self.m.geom(i)
                if g.name.startswith(("legion", "laptop")):
                    g.rgba[3] = int(self.label in ("整体", "角码与屏幕"))
                if g.name.startswith(("gemini", "mid360")) and not g.name.startswith("mid360_fov"):
                    g.rgba[3] = int("螺母" not in self.label)
            if self.label == "板底正视":
                for suffix in ("post", "brace", "acute", "rail"):
                    i = mj.mj_name2id(self.m, mj.mjtObj.mjOBJ_GEOM, "s7_" + suffix)
                    if i >= 0:
                        self.m.geom(i).rgba[3] = 0
            else:
                self.m.geom("s7_acute").rgba[3] = 1
            self.m.geom("real_bracket_mesh").rgba[3] = (
                0.14 if transparent or "螺母" in self.label else 1
            )
        self.r.update_scene(self.d, camera=self.c)
        if self.key == "s7" and self.label == "板底正视":
            for cam in self.r.scene.camera:
                factor = (self.c.distance - 0.025) / cam.frustum_near
                for attr in ("frustum_top", "frustum_bottom", "frustum_center", "frustum_near"):
                    setattr(cam, attr, getattr(cam, attr) * factor)
        self.r.scene.flags[mj.mjtRndFlag.mjRND_REFLECTION] = False
        self.r.scene.flags[mj.mjtRndFlag.mjRND_SHADOW] = not fast
        return Image.fromarray(self.r.render())

    def save(self):
        result = Image.new("RGB", (1500, 844), "#eef3f6")
        draw = ImageDraw.Draw(result)
        font = "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc"
        for i, label in enumerate(self.views):
            self.choose(label)
            x = 15 + i % 3 * 495
            y = 14 + i // 3 * 381
            draw.text(
                (x, y), f"0{i + 1}   {label}", font=ImageFont.truetype(font, 22), fill="#153751"
            )
            result.paste(self.render().resize((480, 326), Image.Resampling.LANCZOS), (x, y + 40))
        draw.text(
            (16, 781),
            "S7   /   绿色为前后角码   ·   金色为螺母   ·   04 隐藏立柱，05、06 透明显示打印件   ·   屏幕开合 98°"
            if self.key == "s7"
            else "S6   /   免铝板方案    ·    蓝色  205 mm 立柱和型材托架    ·    紫色  130 mm 纵梁    ·    橙色  前撑 100 mm，侧撑 150 mm"
            if self.key == "s6"
            else "S5   /   紫色  130 mm 纵梁     ·     橙色  100 mm 前撑与 150 mm 侧撑     ·     绿色  连接件简模，孔距待实测"
            if self.rail
            else "S4    /    三根 150 mm 试装    ·    绿色为角件简模    ·    假设 E = 27.53 mm，待商家实测",
            font=ImageFont.truetype(font, 22),
            fill="#153751",
        )
        result.save(OUT / f"{self.key.upper()}_details.png")


def show(v):
    import tkinter as tk
    from tkinter import ttk

    from PIL import ImageTk

    root = tk.Tk()
    root.title(
        "S7   /   前后角码与 M3 反装试配"
        if v.key == "s7"
        else "S6   /   原打印件直接固定到 3030 型材  ·  免顶板方案"
        if v.key == "s6"
        else "S5   /   新增纵梁与前撑安装  ·  3030 单立柱"
        if v.rail
        else "S4   /   建恩 45° 角件推算  ·  150 mm 试装  ·  孔距待测"
    )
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

    for k in v.views:
        ttk.Button(bar, text=k, command=lambda label=k: redraw(label)).pack(side="left", padx=2)
    ttk.Checkbutton(bar, text="透视螺母", variable=transparent, command=redraw).pack(
        side="left", padx=8
    )
    ttk.Button(bar, text="关闭", command=root.destroy).pack(side="right")
    ttk.Label(
        root,
        text="拖动旋转   ·   滚轮缩放   |   角码与屏幕视图保留电脑   ·   开合 98°"
        if v.key == "s7"
        else "拖动旋转   ·   滚轮缩放   |   角件简模   ·   假设 E = 27.53 mm，待商家实测",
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
        v.c.distance = np.clip(v.c.distance * (0.9 if e.num == 4 else 1.1), 0.04, 2)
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
    v = Viewer("s7" if "--s7" in sys.argv else "s6" if "--s6" in sys.argv else "--s5" in sys.argv)
    try:
        v.save() if "--save" in sys.argv else show(v)
    finally:
        v.r.close()
