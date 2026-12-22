"""S1 single post trial assembly. All CAD dimensions in mm."""

import xml.etree.ElementTree as ET
from math import sqrt

import cadquery as cq
import ezdxf

from build_sensor_plate import BASE, OUT, A, cylinder, drawing


def box(x, y, z, l, w, h):
    return cq.Solid.makeBox(l, w, h, (x, y, z))


def build():
    orig = cq.importers.importStep(str(OUT / "upgrade_kit_option1.step")).solids().vals()
    post = orig[1].translate((45, -15, 0))
    assert abs(post.Center().x) < 0.01 and abs(post.Center().y - 75) < 0.01

    def stay(run, z, angle):
        # Rotate a full-length 3030 blank, trim to the mast face and the horizontal seat.
        raw = (
            post.translate((0, -75, -430))
            .rotate((0, 0, 0), (0, 1, 0), -45)
            .translate((15 + run / 2, 0, z + run / 2))
        )
        return (
            raw.intersect(box(15, -20, z, 200, 40, 200))
            .rotate((0, 0, 0), (0, 0, 1), angle)
            .translate((0, 75, 0))
        )

    left, right, front = stay(140, 300, 180), stay(140, 300, 0), stay(145, 305, 90)
    foot = box(-30, 210, 300, 60, 50, 5)
    plate = orig[6]
    d = ezdxf.new("R2010", units=ezdxf.units.MM)
    m = d.modelspace()
    d.layers.add("OUTLINE")
    m.add_lwpolyline(
        [(0, 0), (130, 0), (130, 110), (0, 110)], close=True, dxfattribs={"layer": "OUTLINE"}
    )
    for layer, pts, r in [
        ("DRILL_2.5_TAP_M3", A, 1.25),
        ("THRU_6.6", [(35, 40), (95, 40)], 3.3),
        ("TOP_CSK_90_13.5", [(35, 40), (95, 40)], 6.75),
    ]:
        d.layers.add(layer)
        for x, y in pts:
            m.add_circle((x, y), r, dxfattribs={"layer": layer})
            if r < 4:
                plate = plate.cut(cylinder(x - 65, y + 35, 559, r, 7))
            else:
                plate = plate.cut(cq.Solid.makeCone(3.3, r, 3.45, (x - 65, y + 35, 561.55)))
    angles = []
    for sign in [-1, 1]:
        foot = foot.cut(cylinder(sign * 23, 235, 299, 3.3, 7))
        a = box(15, 60, 530, 30, 30, 30).cut(box(19, 59, 529, 27, 32, 27))
        a = a.cut(cylinder(30, 75, 555, 3.3, 6)).cut(
            cq.Solid.makeCylinder(3.3, 6, (14, 75, 545), (1, 0, 0))
        )
        angles.append(a if sign == 1 else a.mirror("YZ"))
    groups = {
        "post": [post],
        "sides": [left, right],
        "front": [front],
        "mount": [plate, foot, *angles],
    }
    colors = {
        "post": (0.08, 0.42, 0.7),
        "sides": (0.99, 0.41, 0.06),
        "front": (0.99, 0.41, 0.06),
        "mount": (0.35, 0.48, 0.58),
    }
    kit = cq.Assembly(name="S1")
    xml = ET.parse(BASE / "mujoco/ackermann_rover.xml")
    body = xml.find(".//body[@name='base_link']")
    for name in ("mast_visual", "mast_top_plate"):
        body.find(f"geom[@name='{name}']").set("rgba", "1 1 1 0")
    parts = []
    for name, arr in groups.items():
        for i, p in enumerate(arr):
            assert p.isValid() and len(p.Solids()) == 1
            for q in parts:
                assert p.intersect(q).Volume() < 1e-4, name
            parts.append(p)
            kit.add(p, name=f"{name}_{i}", color=cq.Color(*colors[name]))
        mesh = "s1_" + name
        cq.Compound.makeCompound(arr).exportStl(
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
            rgba=" ".join(map(str, (*colors[name], 1))),
            contype="0",
            conaffinity="0",
            mass="0",
        )
    ET.indent(xml)
    xml.write(BASE / "mujoco/ackermann_single.xml")
    kit.add(orig[7], name="MID360_Gemini")
    frame = cq.importers.importStep(str(OUT / "ackermann_chassis.step"))
    kit.add(frame.val(), name="chassis")
    kit.export(str(OUT / "S1_fit.step"))
    plate.translate((65, -35, -560)).exportStep(str(OUT / "S1_plate.step"))
    d.saveas(OUT / "S1_plate.dxf")
    drawing(True)
    rows = ["部件,3030 数量,中心线 mm,长边 mm,短边 mm,端面", "立柱,1,260,260,260,两端平切"]
    for name, n, run, part, axis in [
        ("左右侧撑", 2, 140, right, (1, 0, -1)),
        ("前撑", 1, 145, front, (0, 1, -1)),
    ]:
        lengths = [v.Center().dot(cq.Vector(axis).normalized()) for v in part.Vertices()]
        mid = run * sqrt(2)
        assert abs(max(lengths) - min(lengths) - mid - 30) < 0.01
        rows.append(f"{name},{n},{mid:.2f},{mid + 30:.2f},{mid - 30:.2f},两端反向 45° 同一侧为长边")
    rows.extend(
        [
            "前撑垫板 60×50×5 mm（非型材）左后角起 Ø6.6 通孔 (7 25) (53 25)",
            "顶板角码两件 30×30×4 宽30 每面 Ø6.6 居中距外角15",
        ]
    )
    (OUT / "S1_cut.csv").write_text("\n".join(rows), encoding="utf-8-sig")
    print(rows)


if __name__ == "__main__":
    build()
