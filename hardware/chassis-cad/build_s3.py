"""S3. Metric, square-cut 3030 braces using Alux 3030-45 and 3030L CAD."""

import csv
import xml.etree.ElementTree as ET
from collections import defaultdict
from math import sqrt

import cadquery as cq

from build_s2 import (
    BASE,
    OUT,
    A,
    V,
    X,
    Y,
    Z,
    add,
    box,
    items,
    plane,
    prism,
    rod,
    socket,
    spec,
)

K = sqrt(2)
FRONT = 150.0
# Use the end slots to accommodate a nominal 150 mm cut.
LOWER_SHIFT = 0.10
SHIFT = LOWER_SHIFT + (160 - 15 - 27.43 - 11.32) * K - FRONT
H = 5.66 + (15 + SHIFT) / K


def fasten(p, n, u, loc):
    nut = plane(p - n * 1.8, u, -n).rect(16, 13).extrude(4).val().cut(rod(p, -n, 3, 7))
    add("nut", "M6 槽螺母", "槽 8，16×13×4，预装式", nut, loc)
    bolt = rod(p - n * 6, n, 3, 10).fuse(socket(p + n * 4, n, 5.25, 3.3, 4, 2.1))
    add("bolt", "M6×10 圆头", "ISO 7380 内六角", bolt, loc)


def stock(filename):
    return cq.importers.importStep(str(BASE / "assets/s3" / filename)).solids().vals()[0]


def connector(block, c, n, t, loc, cross=False):
    # n points outward from the supporting rail, t is local Z in supplier CAD.
    d = (n + t) / K
    k = (15 + (LOWER_SHIFT if n.z > 0.9 else SHIFT)) / K
    origin = c - n * (5.66 + k) + t * (k - 5.66)
    slot = origin - t * 27.43
    if cross:
        assert abs(slot.y - 235) < 1e-6
        block = block.intersect(box(-20, 0, -50, 40, 40, 70))
    part = block.located(cq.Plane(origin, xDir=n.cross(t), normal=t).location)
    add("acute", "45° 斜边连接块", "Alux 3030-45，槽 8，端面接槽，前横梁侧需可去定位耳", part, loc)
    axis = X if cross else t
    nut = plane(slot - n * 1.8, axis, -n).rect(16, 13).extrude(4).val().cut(rod(slot, -n, 4, 7))
    add("nut", "M8 槽螺母", "槽 8，30 系列，8-4-M8.30，核对实际槽腔", nut, loc)
    for point, normal, length, thickness in [(slot, n, 12, 6), (c, -d, 25, 11.32 / K - 1.004)]:
        head = point + normal * thickness
        shaft = rod(head, -normal, 4, length)
        screw = shaft.fuse(socket(head, normal, 7, 4.4, 5, 2.6))
        add(
            "bolt",
            f"M8×{length} 圆头",
            "ISO 7380 内六角，" + ("横梁或立柱槽侧" if length == 12 else "拧入斜撑端面 M8"),
            screw,
            loc,
        )


def build():
    items.clear()
    spec.clear()
    post, _, _, _, plate, _, _, _, rig, *frame = (
        cq.importers.importStep(str(OUT / "S1_fit.step")).solids().vals()
    )
    block = stock("3030-45.step")
    corner = stock("90.step")
    add("post", "立柱", "欧标 3030 槽 8，260，两端平切", post, "柱身")
    base = V(0, 75, 300)
    for loc, r, length in [("左", -X, FRONT), ("右", X, FRONT), ("前", Y, FRONT)]:
        upper = base + r * (15 + H) + Z * (5.66 + (15 + LOWER_SHIFT + length) / K)
        lower = upper + (r - Z) * (length / K)
        d = (r - Z) / K
        raw = post.translate((0, -75, -300)).intersect(box(-20, -20, 0, 40, 40, length))
        brace = raw.located(cq.Plane(upper, xDir=r.cross(Z), normal=d).location)
        for pt, way in [(upper, d), (lower, -d)]:
            brace = brace.cut(rod(pt - way, way, 4, 23))
        add(
            "brace",
            "斜撑",
            f"3030 槽 8，平切 {length:.2f}，两端中心攻 M8，有效深度 ≥20，选可攻 M8 型材",
            brace,
            loc,
        )
        connector(block, upper, r, -Z, loc + "上端")
        connector(block, lower, Z, -r, loc + "下端", loc == "前")
    for side, s in [("左", -1), ("右", 1)]:
        for z, h, v, loc in [(545.5, 560, -Z, "顶板"), (314.5, 300, Z, "柱脚")]:
            # Remove the plate-side antirotation lugs on the top pair.
            a = corner if h == 300 else corner.intersect(box(-40, 0, -20, 50, 35, 40))
            a = a.located(cq.Plane((s * 15, 75, h), xDir=-X * s, normal=(-X * s).cross(v)).location)
            add("square", "90° 直角码", "Alux 3030L，27×27，宽 28，顶板侧去定位耳", a, loc + side)
            fasten(V(s * 15, 75, z), X * s, Z, loc + side)
        fasten(V(s * 29.5, 75, 300), Z, X, "柱脚" + side)
        c = V(s * 30, 75, 565)
        head = cq.Solid.makeCone(3, 6.75, 3.75, c - Z * 3.75, Z).cut(prism(c - Z * 2.4, Z, 4, 3))
        bolt = head.fuse(rod(c - Z * 16, Z, 3, 12.25))
        add("bolt", "M6×16 沉头", "90° 内六角，含头总长 16，按实物试沉至齐平", bolt, "顶板" + side)
        nut = prism(c - Z * 14, Z, 10, 5).cut(rod(c - Z * 15, Z, 3, 7))
        add("nut", "M6 六角螺母", "对边 10，厚 5", nut, "顶板" + side)
    add("plate", "传感器顶板", "6061，130×110×5，按 S1_drill.pdf 加工，M3 攻丝", plate, "顶板")
    for x, y in A:
        c = V(x - 65, y + 35, 569)
        # Pilot diameter below plate surface stands in for the thread engagement.
        b = (
            socket(c, Z, 2.75, 2, 2, 1.2)
            .fuse(rod(c - Z * 4, Z, 1.5, 4))
            .fuse(rod(c - Z * 8, Z, 1.25, 4))
        )
        add("bolt", "M3×8 低头", "内六角，头径 ≤ 6，头高 ≤ 2，螺距 0.5", b, "传感器支架")

    export(frame, rig)


def export(frame, rig):
    colors = {
        "post": (0.07, 0.4, 0.68),
        "brace": (0.98, 0.37, 0.045),
        "plate": (0.37, 0.49, 0.56),
        "square": (0.02, 0.68, 0.55),
        "acute": (0.02, 0.68, 0.55),
        "bolt": (0.17, 0.18, 0.23),
        "nut": (0.95, 0.62, 0.12),
        "steel": (0.65, 0.68, 0.75),
    }
    groups = defaultdict(list)
    counts = defaultdict(list)
    kit = cq.Assembly(name="S3")
    previous = [("frame", p, p.BoundingBox()) for p in frame + [rig]]
    for i, (kind, label, loc, p) in enumerate(items):
        b = p.BoundingBox()
        for key, q, t in previous:
            if all(
                min(getattr(t, a + "max"), getattr(b, a + "max"))
                - max(getattr(t, a + "min"), getattr(b, a + "min"))
                > 0.0001
                for a in "xyz"
            ):
                vol = p.intersect(q).Volume()
                if vol > 0.0001:
                    raise ValueError((key, loc, label, vol))
        previous.append((loc + label, p, b))
        counts[label].append(loc)
        groups[kind].append(p)
        kit.add(p, name=f"{kind}_{i}", color=cq.Color(*colors[kind]))
    kit.export(str(OUT / "S3_support.step"))
    full = cq.Assembly(name="S3_fit")
    full.add(kit)
    full.add(rig, name="Gemini_MID360")
    full.add(cq.Compound.makeCompound(frame), name="chassis")
    full.export(str(OUT / "S3_fit.step"))

    xml = ET.parse(BASE / "mujoco/ackermann_rover.xml")
    body = xml.find(".//body[@name='base_link']")
    for name in ("mast_visual", "mast_top_plate"):
        body.remove(body.find(f"geom[@name='{name}']"))
    for k, parts in groups.items():
        mesh = "s3_" + k
        cq.Compound.makeCompound(parts).exportStl(
            str(BASE / "mujoco/meshes" / f"{mesh}.stl"), tolerance=0.04
        )
        ET.SubElement(
            xml.find("asset"), "mesh", name=mesh, file=mesh + ".stl", scale="0.001 0.001 0.001"
        )
        ET.SubElement(
            body,
            "geom",
            name=mesh,
            type="mesh",
            mesh=mesh,
            rgba=" ".join(map(str, (*colors[k], 1))),
            contype="0",
            conaffinity="0",
            mass="0",
        )
    ET.indent(xml)
    xml.write(BASE / "mujoco/ackermann_s3.xml")
    with (OUT / "S3_bom.csv").open("w", encoding="utf-8-sig", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(["部件", "数量", "规格及加工要求（mm）", "安装位置"])
        for k in ["post", "brace", "plate", "acute", "square", "bolt", "steel", "nut"]:
            for l in dict.fromkeys(label for kind, label, *_ in items if kind == k):
                writer.writerow([l, len(counts[l]), spec[l], "、".join(dict.fromkeys(counts[l]))])
                print(l, len(counts[l]))


if __name__ == "__main__":
    build()
