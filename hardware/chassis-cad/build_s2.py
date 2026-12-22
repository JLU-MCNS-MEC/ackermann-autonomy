"""S2 fastener layout on the S1 profile cuts. All dimensions in mm."""

import csv
import xml.etree.ElementTree as ET
from collections import defaultdict
from math import sqrt

import cadquery as cq
import ezdxf

from build_sensor_plate import BASE, OUT, A
from build_single import box

V = cq.Vector
X, Y, Z = V(1, 0, 0), V(0, 1, 0), V(0, 0, 1)
items = []
spec = {}


def add(kind, label, detail, part, loc):
    assert part.isValid() and len(part.Solids()) == 1, label
    if label in spec:
        assert spec[label] == detail
    spec[label] = detail
    items.append((kind, label, loc, part))


def rod(p, n, r, h):
    return cq.Solid.makeCylinder(r, h, p, n)


def plane(p, u, n):
    return cq.Workplane(cq.Plane(origin=p, xDir=u, normal=n))


def prism(p, n, flat, h):
    return plane(p, X if abs(n.x) < 0.95 else Y, n).polygon(6, flat * 2 / sqrt(3)).extrude(h).val()


def socket(p, n, r, h, flat, depth):
    return rod(p, n, r, h).cut(prism(p + n * (h - depth), n, flat, depth + 0.1))


def fasten(p, n, u, loc, foot=False):
    # p is the contact on the profile. n points outward, u along the slot.
    nut = plane(p - n * 1.8, u, -n).rect(16, 13).extrude(4).val().cut(rod(p, -n, 3, 7))
    add("nut", "槽 8 滑块螺母", "M6，16×13×4，预装式，匹配 3030 欧标槽 8", nut, loc)
    if foot:
        washer = rod(p + n * 9, n, 6, 1).cut(rod(p + n * 9, n, 3.2, 1))
        add("steel", "平垫片", "M6，内径 6.4，外径 12，厚 1", washer, loc)
    h = 10 if foot else 4
    screw = rod(p - n * 6, n, 3, h + 6).fuse(socket(p + n * h, n, 5, 6, 5, 3))
    add("bolt", f"M6×{h + 6} 圆柱头", "内六角，头径 10，头高 6，长度不含头", screw, loc)


def acute(p, u, v, loc):
    # External contact planes meet at p. The legs lie on u and d.
    k = sqrt(2)
    d = (u + v) / k
    n = (u - v) / k
    w = u.cross(v)
    pts = [(0, 0), (56, 0), (56, 4), (4 + 4 * k, 4), (60 / k, 52 / k), (56 / k, 56 / k)]
    shape = plane(p - w * 12, u, w).polyline(pts).close().extrude(24).val()
    for t, a in [(u, v), (d, n)]:
        c = p + t * 44
        shape = shape.cut(rod(c - a, a, 3.3, 6))
        fasten(c, a, t, loc)
    add(
        "acute",
        "45° 内角码（定制）",
        "6061，夹角 45°，外腿长 56，宽 24，厚 4，两孔 Ø6.6 居中距理论尖角 44",
        shape,
        loc,
    )


def build():
    items.clear()
    src = cq.importers.importStep(str(OUT / "S1_fit.step")).solids().vals()
    post, left, right, front, plate, _, al, ar, rig, *frame = src
    assert len(frame) == 30 and abs(post.Center().y - 75) < 0.01
    add("post", "立柱", "欧标 3030 槽 8，260，两端平切", post, "柱身")
    for side, s, part, a in [("左", -1, left, al), ("右", 1, right, ar)]:
        add("brace", "侧斜撑", "欧标 3030 槽 8，长边 227.99，短边 167.99，两端反向 45°", part, side)
        acute(V(s * 15, 75, 440 - 15 * sqrt(2)), -Z, X * s, side + "撑上端")
        acute(V(s * (155 - 15 * sqrt(2)), 75, 300), X * (-s), Z, side + "撑下端")
        for z, b, loc in [(545, a, "顶板"), (315, a.mirror("XY", (0, 0, 430)), "柱脚")]:
            add(
                "square",
                "90° 等边角码",
                "6061，30×30，宽 30，厚 4，每面 Ø6.6 居中距外角 15",
                b,
                loc + side,
            )
            fasten(V(s * 15, 75, z), X * s, Z, loc + side)
        fasten(V(s * 30, 75, 300), Z, X, "柱脚" + side)
        c = V(s * 30, 75, 565)
        head = cq.Solid.makeCone(3, 6.75, 3.75, c - Z * 3.75, Z).cut(prism(c - Z * 2.4, Z, 4, 3))
        bolt = head.fuse(rod(c - Z * 16, Z, 3, 12.25))
        add("bolt", "M6×16 沉头", "90° 内六角，含头总长 16，按实物试沉至齐平", bolt, "顶板" + side)
        nut = prism(c - Z * 14, Z, 10, 5).cut(rod(c - Z * 15, Z, 3, 7))
        add("nut", "M6 六角螺母", "对边 10，厚 5", nut, "顶板" + side)
    add("brace", "前斜撑", "欧标 3030 槽 8，长边 235.06，短边 175.06，两端反向 45°", front, "前")
    acute(V(0, 90, 450 - 15 * sqrt(2)), -Z, Y, "前撑上端")
    pad = box(-45, 210, 300, 90, 50, 5)
    for s, side in [(-1, "左"), (1, "右")]:
        p = V(s * 30, 235, 300)
        q = V(s * 15, 220, 320)
        pad = pad.cut(rod(p, Z, 3.3, 5))
        b = box(15, 207, 305, 30, 40, 30).cut(box(19, 206, 309, 27, 42, 27))
        if s < 0:
            b = b.mirror("YZ")
        b = b.cut(rod(p, Z, 3.3, 12)).cut(rod(q, X * s, 3.3, 5))
        loc = "前撑下端" + side
        add(
            "square",
            "90° 偏孔角码（左右各一，定制）",
            "6061，30×30，宽 40，厚 4，Ø6.6，立面孔距后沿 13，底面距后沿 28，距外角均 15",
            b,
            loc,
        )
        fasten(q, X * s, (Y - Z).normalized(), loc)
        fasten(p, Z, X, loc, True)
    add(
        "plate",
        "前撑垫板",
        "6061，90×50×5，Ø6.6 通孔 (15,25)、(75,25)，替换 S1 小垫板",
        pad,
        "前撑下端",
    )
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
    export(frame, rig, pad)


def export(frame, rig, pad):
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
    kit = cq.Assembly(name="S2")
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
    for k, part in [
        ("45", groups["acute"][0]),
        ("90", groups["square"][0]),
        ("foot_L", groups["square"][4]),
        ("foot_R", groups["square"][5]),
    ]:
        bound = part.BoundingBox()
        part.translate((-bound.xmin, -bound.ymin, -bound.zmin)).exportStep(
            str(OUT / f"S2_angle_{k}.step")
        )
    kit.export(str(OUT / "S2_support.step"))
    full = cq.Assembly(name="S2_fit")
    full.add(kit)
    full.add(rig, name="Gemini_MID360")
    full.add(cq.Compound.makeCompound(frame), name="chassis")
    full.export(str(OUT / "S2_fit.step"))
    pad.translate((45, -210, -300)).exportStep(str(OUT / "S2_pad.step"))
    xml = ET.parse(BASE / "mujoco/ackermann_rover.xml")
    body = xml.find(".//body[@name='base_link']")
    for name in ("mast_visual", "mast_top_plate"):
        body.remove(body.find(f"geom[@name='{name}']"))
    for k, parts in groups.items():
        mesh = "s2_" + k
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
    xml.write(BASE / "mujoco/ackermann_s2.xml")
    with (OUT / "S2_bom.csv").open("w", encoding="utf-8-sig", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(["部件", "数量", "规格及加工要求（mm）", "安装位置"])
        for k in ["post", "brace", "plate", "acute", "square", "bolt", "steel", "nut"]:
            for l in dict.fromkeys(label for kind, label, *_ in items if kind == k):
                writer.writerow([l, len(counts[l]), spec[l], "、".join(dict.fromkeys(counts[l]))])
                print(l, len(counts[l]))
    d = ezdxf.new("R2010", units=ezdxf.units.MM)
    m = d.modelspace()
    m.add_lwpolyline([(0, 0), (90, 0), (90, 50), (0, 50)], close=True)
    for x in (15, 75):
        m.add_circle((x, 25), 3.3)
    d.saveas(OUT / "S2_pad.dxf")


if __name__ == "__main__":
    build()
