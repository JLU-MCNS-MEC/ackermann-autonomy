"""Standalone P01 concept, dimensions in mm. Plate coordinates start at the rear left."""

from pathlib import Path

import cadquery as cq
import ezdxf
import matplotlib

matplotlib.use("Agg")
from matplotlib import pyplot as plt
from matplotlib.patches import Circle, FancyBboxPatch, Rectangle

BASE = Path(__file__).resolve().parent
OUT = BASE / "output"
A = [(x, y) for y in [26, 61] for x in [30, 100]]
B = [(51, 55), (79, 55)]
NAVY = "#152F47"
TEAL = "#00776F"
ORANGE = "#B3420A"
GREY = "#50677C"


def cylinder(x, y, z, r, h):
    return cq.Solid.makeCylinder(r, h, (x, y, z))


def build():
    # The original upgrade assembly already contains the aligned STEP and unmachined P01.
    parts = cq.importers.importStep(str(OUT / "upgrade_kit_option1.step")).solids().vals()
    (bracket,) = [p for p in parts if p.BoundingBox().zmax > 600]
    (blank,) = [
        p
        for p in parts
        if abs(p.BoundingBox().zmin - 560) < 0.001 and abs(p.BoundingBox().zmax - 565) < 0.001
    ]
    (tie,) = [
        p
        for p in parts
        if abs(p.BoundingBox().zmin - 530) < 0.001 and abs(p.BoundingBox().zmax - 560) < 0.001
    ]
    floor = max(
        [f for f in bracket.Faces() if f.BoundingBox().zmax < 565.001], key=lambda f: f.Area()
    )
    holes = []
    for w in floor.innerWires():
        box = w.BoundingBox()
        if abs(box.xlen - 3.2) < 0.001 and abs(box.ylen - 3.2) < 0.001:
            holes.append((round(box.center.x + 65, 3), round(box.center.y - 35, 3)))
    if sorted(holes) != sorted((x, y) for x in (30, 100) for y in (26, 36, 51, 61)):
        raise ValueError("Unexpected bracket bottom pattern")
    plate = blank.translate((65, -35, -560))
    for x, y in A:
        # 4 mm of plastic below the head. Leave the bolt tips inside the 5 mm plate.
        for test in (
            cylinder(x - 65, y + 35, 565.001, 1.5, 4),
            cylinder(x - 65, y + 35, 569.001, 3, 2),
            cylinder(x - 65, y + 35, 571, 1.7, 60),
        ):
            if test.intersect(bracket).Volume() > 1e-6:
                raise ValueError("Blocked screw or driver")
        plate = plate.cut(cylinder(x, y, -1, 1.25, 7))
    for x, y in B:
        # Screw axis in the M02 slot, through the lip and into the cavity.
        if tie.intersect(cylinder(x - 65, y + 35, 553, 3, 7)).Volume() > 1e-6:
            raise ValueError("Screw misses rail slot")
        plate = plate.cut(cylinder(x, y, -1, 3.3, 7)).cut(
            cq.Solid.makeCone(3.3, 6.75, 3.45, (x, y, 1.55))
        )
    if not plate.isValid() or len(plate.Solids()) != 1:
        raise ValueError("Plate construction failed")
    plate.exportStep(str(OUT / "P01_plate.step"))
    assembly = cq.Assembly(name="P01_fit")
    for i, part in enumerate(parts):
        if part is blank:
            part = plate.translate((-65, 35, 560))
            color = cq.Color(0.16, 0.55, 0.55)
        else:
            color = (
                cq.Color(0.84, 0.86, 0.89) if part is not bracket else cq.Color(0.95, 0.45, 0.14)
            )
        assembly.add(part, name=f"Part_{i}", color=color)
    assembly.export(str(OUT / "P01_fit.step"))
    doc = ezdxf.new("R2010", units=ezdxf.units.MM)
    m = doc.modelspace()
    doc.layers.add("OUTLINE", color=7)
    m.add_lwpolyline(
        [(0, 0), (130, 0), (130, 110), (0, 110)], close=True, dxfattribs={"layer": "OUTLINE"}
    )
    for layer, points, radius, color in [
        ("TAP_M3x0.5_DRILL_2.5", A, 1.25, 4),
        ("THRU_6.6", B, 3.3, 1),
        ("CSK_TOP_13.5_90deg", B, 6.75, 2),
    ]:
        doc.layers.add(layer, color=color)
        for p in points:
            m.add_circle(p, radius, dxfattribs={"layer": layer})
    doc.saveas(OUT / "P01_plate.dxf")


def drawing(single=False):
    points = [(35, 40), (95, 40)] if single else B
    plt.rcParams.update({"font.family": "Noto Sans CJK SC", "pdf.fonttype": 3})
    fig = plt.figure(figsize=(210 / 25.4, 297 / 25.4))
    ax = fig.add_axes([0, 0, 1, 1], xlim=(0, 210), ylim=(0, 297))
    ax.axis("off")

    def text(x, y, s, size=10, c=NAVY, align="left", bold=False):
        ax.text(
            x,
            y,
            s,
            ha=align,
            va="center",
            color=c,
            fontsize=size,
            weight="bold" if bold else "normal",
        )

    def line(x, y, u, v, c=GREY, w=0.7, ls="-"):
        ax.plot([x, u], [y, v], color=c, lw=w, ls=ls)

    text(15, 281, "P01   /   传感器顶板孔位图", 19, bold=True)
    text(195, 281, "单立柱    S1" if single else "试装方案    R1", 11, ORANGE, "right", True)
    text(
        15,
        270,
        "MID-360 + Gemini 一体支架     |     6061 铝板    130 × 110 × 5 mm     |     俯视，单位 mm",
        10,
        GREY,
    )
    line(15, 263, 195, 263)
    text(105, 256, "↑   车头  /  相机侧   +Y", 11, TEAL, "center", True)
    x0, y0 = 40, 136

    def rect(x, y, w, h, **kw):
        ax.add_patch(Rectangle((x0 + x, y0 + y), w, h, **kw))

    if single:
        rect(20, 25, 90, 30, color="#edf1f5", lw=0)
        rect(50, 25, 30, 30, color="#ccdbe5", lw=0)
        text(105, 176, "3030", 8, GREY, "center")
    else:
        rect(5, 40, 120, 30, color="#edf1f5", lw=0)
        rect(35, 51, 60, 8, color="#d5e0eb", lw=0)
        for x in (35, 95):
            line(40 + x, 176, 40 + x, 206, "#9eb0c0")
    ax.add_patch(
        FancyBboxPatch(
            (54, 152),
            102,
            78,
            boxstyle="round,pad=0,rounding_size=5",
            fill=False,
            edgecolor="#758ba0",
            ls="--",
            lw=0.9,
        )
    )
    rect(0, 0, 130, 110, fill=False, edgecolor=NAVY, lw=1.45)
    text(105, 224, "支架外轮廓   102 × 78", 9, GREY, "center")
    if not single:
        text(105, 179, "M02 横梁顶槽中心线  Y = 55", 8, GREY, "center")
    text(105, 143, "车尾  /  电脑侧", 9, GREY, "center")
    for x, y in [(30, 36), (100, 36), (30, 51), (100, 51), (28.5, 81.133), (101.5, 81.133)]:
        ax.add_patch(Circle((x0 + x, y0 + y), 1.6, fill=False, lw=0.8, ec="#90a2b0", ls=":"))
    for group, label, colour in [(A, "A", TEAL), (points, "B", ORANGE)]:
        for i, (x, y) in enumerate(group):
            xx, yy = x0 + x, y0 + y
            for r in [1.25] if group is A else [3.3, 6.75]:
                ax.add_patch(Circle((xx, yy), r, fill=False, ec=colour, lw=1.1))
            line(xx - 2.7, yy, xx + 2.7, yy, colour, 0.55)
            line(xx, yy - 2.7, xx, yy + 2.7, colour, 0.55)
            text(
                xx
                + ((11 if x < 65 else -11) if single and group is not A else (-6 if x < 65 else 6)),
                yy if group is A else yy + 10,
                label + str(i + 1),
                9,
                colour,
                "center",
                True,
            )
    for y in (0, 26, points[0][1], 61, 110):
        line(34, y0 + y, 40, y0 + y)
        text(32, y0 + y, str(y), 9, GREY, "right")
    for x in (0, 30, points[0][0], points[1][0], 100, 130):
        line(x0 + x, 131, x0 + x, 136)
        text(x0 + x, 124 if single and x in (35, 95) else 128, str(x), 9, GREY, "center")
    text(15, 141, "原点 O", 9, NAVY, "left", True)
    line(28, 140, 40, 136)
    text(178, 136, "+X →", 9)
    text(15, 118, "左后角为 (0, 0)。灰色虚线为支架投影，灰色点圈仅作对照，不钻孔。", 9, GREY)
    line(15, 111, 195, 111)
    text(15, 104, "孔组", 10, bold=True)
    text(43, 104, "孔心坐标  (X, Y)", 10, bold=True)
    text(124, 104, "加工要求", 10, bold=True)
    text(15, 94, "A1 / A2", 10, TEAL, bold=True)
    text(43, 94, "(30, 26)       (100, 26)")
    text(15, 85, "A3 / A4", 10, TEAL, bold=True)
    text(43, 85, "(30, 61)       (100, 61)")
    text(124, 94, "4 × Ø2.5 钻通，攻 M3 × 0.5")
    text(124, 85, "支架侧装入 M3 × 8 螺钉", 9, GREY)
    line(15, 79, 195, 79, "#bfccd6")
    text(15, 72, "B1 / B2", 10, ORANGE, bold=True)
    text(43, 72, f"{points[0]}       {points[1]}")
    text(124, 72, "2 × Ø6.6 通孔，正面 90° 沉头")
    text(124, 64, "示意大径 Ø13.5，按实物试沉", 9, GREY)
    line(15, 57, 195, 57)
    text(
        15,
        50,
        "B 孔固定左右 L 角码，孔心距柱侧面 15。立柱中心 (65, 40)，比板中心靠后 15。"
        if single
        else "先用 M6 沉头螺钉和槽 8 T 形螺母固定顶板，头部不得突出。再装支架，最后装传感器。",
        9,
    )
    text(
        15,
        43,
        "沉头齐平，先装角码再装支架。加工前核对角码孔距、螺母空间及线束，无穿线孔。"
        if single
        else "加工前核实横梁槽内可用长度、底面螺钉突出量和走线位置。未预留穿线开口。",
        9,
    )
    text(15, 32, "A4  /  1:1", 11, TEAL, bold=True)
    text(15, 23, "打印选实际大小，关闭适应页面。先量右侧校验线。", 9, GREY)
    line(140, 25, 190, 25, NAVY, 1)
    for x in (140, 190):
        line(x, 23, x, 27, NAVY, 1)
    text(165, 31, "50 mm", 9, NAVY, "center")
    for ext in ("pdf", "png"):
        fig.savefig(OUT / (("S1_drill." if single else "P01_drill.") + ext), dpi=180)
    plt.close(fig)


if __name__ == "__main__":
    drawing()
    build()
