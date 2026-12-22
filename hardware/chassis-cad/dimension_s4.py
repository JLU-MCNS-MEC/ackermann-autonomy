"""Supplier measurement diagram. E is an unknown, not an observed dimension."""

import matplotlib

matplotlib.use("Agg")
from pathlib import Path

import matplotlib.pyplot as plt
from matplotlib.patches import Polygon

plt.rcParams["font.family"] = "Noto Sans CJK SC"
fig, ax = plt.subplots(figsize=(11, 6))
fig.subplots_adjust(0, 0, 1, 1)
ax.set(xlim=(0, 110), ylim=(0, 60))
ax.axis("off")
blue = "#15324b"
red = "#c33b18"
green = "#007765"


def text(x, y, s, size=13, c=blue, bold=False):
    ax.text(
        x, y, s, fontsize=size, color=c, ha="left", va="center", weight="bold" if bold else "normal"
    )


def line(x, y, a, b, c=blue, dash=False, w=1.4):
    ax.plot([x, a], [y, b], lw=w, color=c, ls="--" if dash else "-")


text(5, 55, "欧标 3030  /  45° 斜边角件扩孔款", 21, blue, True)
text(79, 55, "请确认安装尺寸 E", 16, red, True)
line(5, 51, 105, 51)
ax.add_patch(
    Polygon(
        [(9, 12), (13, 12), (42, 41), (42, 42), (9, 42)], facecolor="#e0f2ef", edgecolor=green, lw=2
    )
)
line(9, 27, 26, 27, blue, True)
text(11, 30, "M8 端面孔", 12)
line(9, 12, 9, 42, green, w=3)
line(9, 12, 9, 4, green, True)
line(36.53, 35.53, 36.53, 4, red, True)
line(31, 41.06, 42.06, 30, blue, True)
ax.scatter(36.53, 35.53, color=red, zorder=4, s=80)
line(36.53, 35.53, 46, 39, red)
text(46.5, 39, "P", 16, red, True)
ax.annotate(
    "", xy=(9, 6), xytext=(36.53, 6), arrowprops={"arrowstyle": "<->", "color": red, "lw": 2}
)
text(20, 8.3, "E = ?", 15, red, True)
text(7, 46, "斜撑端面贴合面", 13, green, True)
line(9, 44, 9, 42, green)
text(54, 44, "测量方法   /   单位 mm", 16, blue, True)
text(54, 37, "将左侧绿色面贴平，作为测量基准。")
text(54, 31, "P 为 M6 孔轴线与型材槽贴合面的交点。")
text(54, 25, "请量 P 到绿色基准面的垂直距离 E。", 14, red, True)
text(54, 17, "也可装上 150 mm 平切斜撑和两只角件，")
text(54, 12, "测立柱前表面至下端 M6 孔心的水平距离，")
text(54, 7, "确认能否达到 145 mm。", 14, green, True)
fig.savefig(Path(__file__).parent / "output/S4_measure.png", dpi=150)
