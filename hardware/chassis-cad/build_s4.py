"""S4. Jianen 3030 inverse fit, not vendor CAD."""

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
    rod,
    socket,
    spec,
)

K = sqrt(2)
SIDE = 150.0
# Inverse design. E is measured along the brace from its cut end
# to the projection of the M6 hole centre at the rail contact plane.
SPAN = 235 - 75 - 15
TARGET = (SPAN * K - SIDE) / 2
E = TARGET
# The photo does not define heel relief, web or counterbore depths.
TOE = 4.0
H = (15 + TOE) / K


def cut(e):
    return SPAN * K - 2 * e


def delta(e):
    return (SIDE + 2 * e) / K - SPAN


def fasten(p, n, u, loc):
    nut = plane(p - n * 1.8, u, -n).rect(16, 13).extrude(4).val().cut(rod(p, -n, 3, 7))
    add("nut", "M6 槽螺母", "槽 8，16×13×4，预装式", nut, loc)
    bolt = rod(p - n * 6, n, 3, 10).fuse(socket(p + n * 4, n, 5.25, 3.3, 4, 2.1))
    add("bolt", "M6×10 圆头", "ISO 7380 内六角", bolt, loc)


def stock(filename):
    return cq.importers.importStep(str(BASE / "assets/s3" / filename)).solids().vals()[0]


def connector(c, n, t, loc, cross=False):
    d = (n + t) / K
    q = (n - t) / K
    w = (-d).cross(q)
    # Simplified casting with a 30 wide end, 30 deep and 33 high.
    origin = c - q * 15 - w * 15

    def section(points, width, off=0):
        return plane(origin + w * off, -d, w).polyline(points).close().extrude(width).val()

    part = section([(0, 0), (TOE, 0), (33, 33 - TOE), (33, 30), (0, 30)], 30)
    for off in [2, 23]:
        part = part.cut(section([(4, 3), (7, 3), (29, 25), (29, 26), (4, 26)], 5, off))
    slot = c - n * H - t * (K * E - H)
    if cross:
        assert abs(slot.y - 235) < 1e-6
    for pt, axis, r, h, head in [(slot, n, 3.3, 6, 5.5), (c, -d, 4.3, 5, 7)]:
        part = part.cut(rod(pt - axis, axis, r, h + 1)).cut(rod(pt + axis * h, axis, head, 45))
    add("acute", "斜边块示意", "30×30×33，安装面去耳，孔距待实测", part, loc)
    nut = (
        plane(slot - n * 1.8, X if cross else t, -n)
        .rect(16, 13)
        .extrude(4)
        .val()
        .cut(rod(slot, -n, 3, 7))
    )
    add("nut", "M6 T 型螺母", "槽 8，简化", nut, loc)
    for pt, axis, r, length, thick, rh, hh, key in [
        (slot, n, 3, 12, 6, 5, 6, 5),
        (c, -d, 4, 16, 5, 6.5, 8, 6),
    ]:
        head = pt + axis * thick
        bolt = rod(head, -axis, r, length).fuse(socket(head, axis, rh, hh, key, 3))
        add("bolt", f"M{2 * r}×{length}", "套装内六角", bolt, loc)


def _mast(front_length=None):
    items.clear()
    spec.clear()
    post, _, _, _, plate, _, _, _, rig, *frame = (
        cq.importers.importStep(str(OUT / "S1_fit.step")).solids().vals()
    )
    plate = box(-65, 35, 560, 130, 110, 5)
    for x, y in A:
        plate = plate.cut(rod(V(x - 65, y + 35, 560), Z, 1.25, 5))
    for x in [-30, 30]:
        plate = plate.cut(rod(V(x, 75, 560), Z, 3, 5))
    cross = front_length is None
    corner = stock("90.step")
    add("post", "立柱", "欧标 3030 槽 8，260，两端平切", post, "柱身")
    base = V(0, 75, 300)
    for loc, r, length in [
        ("左", -X, SIDE),
        ("右", X, SIDE),
        ("前", Y, cut(E) if cross else front_length),
    ]:
        upper = base + r * (15 + H) + Z * (H + length / K)
        lower = upper + (r - Z) * (length / K)
        d = (r - Z) / K
        raw = post.translate((0, -75, -300)).intersect(box(-20, -20, 0, 40, 40, length))
        brace = raw.located(cq.Plane(upper, xDir=r.cross(Z), normal=d).location)
        for pt, way in [(upper, d), (lower, -d)]:
            brace = brace.cut(rod(pt - way, way, 4, 23))
        add(
            "brace",
            loc + "斜撑",
            f"3030 槽 8，平切 {length:.2f}，两端中心攻 M8，有效深度 ≥20，选可攻 M8 型材",
            brace,
            loc,
        )
        connector(upper, r, -Z, loc + "上端")
        connector(lower, Z, -r, loc + "下端", cross and loc == "前")
    for side, s in [("左", -1), ("右", 1)]:
        for z, h, v, loc in [(545.5, 560, -Z, "顶板"), (314.5, 300, Z, "柱脚")]:
            # Remove the plate-side antirotation lugs on the top pair.
            a = corner if h == 300 else corner.intersect(box(-40, 0, -20, 50, 35, 40))
            a = a.located(cq.Plane((s * 15, 75, h), xDir=-X * s, normal=(-X * s).cross(v)).location)
            add("square", "90° 直角码", "Alux 3030L，27×27，宽 28，顶板侧去定位耳", a, loc + side)
            fasten(V(s * 15, 75, z), X * s, Z, loc + side)
        fasten(V(s * 29.5, 75, 300), Z, X, "柱脚" + side)
        c = V(s * 30, 75, 560)
        washer = rod(c - Z * 6, Z, 6, 2).cut(rod(c - Z * 6, Z, 3.2, 2))
        add("steel", "M6 垫片", "厚 2", washer, "顶板" + side)
        bolt = rod(c - Z * 6, Z, 3, 10).fuse(socket(c - Z * 6, -Z, 5.25, 3.3, 4, 2.1))
        add("bolt", "M6×10 圆头", "ISO 7380 内六角", bolt, "顶板" + side)
    add("plate", "顶板", "S3-T 全攻丝，螺纹简化", plate, "顶板")
    for x, y in A:
        c = V(x - 65, y + 35, 569)
        # Pilot diameter below plate surface stands in for the thread engagement.
        b = (
            socket(c, Z, 2.75, 2, 2, 1.2)
            .fuse(rod(c - Z * 4, Z, 1.5, 4))
            .fuse(rod(c - Z * 8, Z, 1.25, 4))
        )
        add("bolt", "M3×8 低头", "内六角，头径 ≤ 6，头高 ≤ 2，螺距 0.5", b, "传感器支架")

    return frame, rig


def build():
    export(*_mast())


def export(frame, rig, version="S4"):
    if version not in ("S4", "S5", "S6", "S7"):
        raise ValueError(version)
    colors = {
        "cap": (0.19, 0.61, 0.87),
        "rail": (0.56, 0.30, 0.88),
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
    kit = cq.Assembly(name=version)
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
    kit.export(str(OUT / f"{version}_support.step"))
    full = cq.Assembly(name=f"{version}_fit")
    full.add(kit)
    full.add(rig, name="Gemini_MID360")
    full.add(cq.Compound.makeCompound(frame), name="chassis")
    full.export(str(OUT / f"{version}_fit.step"))

    xml = ET.parse(BASE / "mujoco/ackermann_rover.xml")
    body = xml.find(".//body[@name='base_link']")
    for name in ("mast_visual", "mast_top_plate"):
        body.remove(body.find(f"geom[@name='{name}']"))
    for k, parts in groups.items():
        mesh = version.lower() + "_" + k
        cq.Compound.makeCompound(parts).exportStl(
            str(BASE / "mujoco/meshes" / f"{mesh}.stl"),
            tolerance=0.04,
            angularTolerance=0.22 if k == "square" else 0.1,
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
    xml.write(BASE / f"mujoco/ackermann_{version.lower()}.xml")


if __name__ == "__main__":
    build()
