"""Optional sensor mast reinforcement concept. CAD in mm, simulation in metres."""

import math
import xml.etree.ElementTree as ET
from pathlib import Path

import cadquery as cq

BASE = Path(__file__).resolve().parent
MJ = BASE / "mujoco"
OUT = BASE / "output"
LOW = (0, 235, 326)
HIGH = (0, 131, 491)
SPAN = math.dist(LOW, HIGH)
ANGLE = math.degrees(math.atan2(LOW[1] - HIGH[1], HIGH[2] - LOW[2]))


def box(dim, centre):
    return cq.Workplane("XY").box(*dim).translate(centre)


def pin(origin, direction, radius, length):
    return cq.Workplane(obj=cq.Solid.makeCylinder(radius, length, origin, direction))


def components():
    # Single hollow rectangular stay, 2 mm wall, bored through both sides.
    stay = (
        box((30, 20, SPAN + 26), (0, 0, 0))
        .edges("|X")
        .fillet(4)
        .cut(box((26, 16, SPAN + 28), (0, 0, 0)))
    )
    for z in (-SPAN / 2, SPAN / 2):
        stay = stay.cut(pin((-16, 0, z), (1, 0, 0), 4.25, 32))
    stay = stay.rotate((0, 0, 0), (1, 0, 0), ANGLE).translate((0, 183, 408.5))
    upper = box((120, 6, 68), (0, 108, 491))
    lower = box((106, 30, 6), (0, 235, 303))
    hardware = []
    for sign in (-1, 1):
        for z in (469, 513):
            upper = upper.cut(pin((45 * sign, 104, z), (0, 1, 0), 3.4, 8))
            hardware.append(pin((45 * sign, 111, z), (0, 1, 0), 5.5, 5))
        lower = lower.cut(pin((40 * sign, 235, 299), (0, 0, 1), 3.4, 8))
        hardware.append(pin((40 * sign, 235, 306), (0, 0, 1), 5.5, 5))
        x = sign * 18.5
        upper = upper.union(box((6, 20, 26), (x, 121, 491))).union(
            pin((x - 3, 131, 491), (1, 0, 0), 13, 6)
        )
        lower = lower.union(box((6, 26, 20), (x, 235, 316))).union(
            pin((x - 3, 235, 326), (1, 0, 0), 13, 6)
        )
    for _, y, z in (LOW, HIGH):
        bore = pin((-24, y, z), (1, 0, 0), 4.25, 48)
        if y == LOW[1]:
            lower = lower.cut(bore)
        else:
            upper = upper.cut(bore)
        hardware.extend(
            [
                pin((-22, y, z), (1, 0, 0), 4, 44),
                pin((-27, y, z), (1, 0, 0), 7, 5),
                pin((22, y, z), (1, 0, 0), 7, 5),
            ]
        )
    return {"stay": [stay], "clevis": [upper, lower], "pins": hardware}


def build():
    groups = components()
    kit = cq.Assembly(name="Front_stay_concept")
    colours = {
        "stay": (0.98, 0.37, 0.045),
        "clevis": (0.19, 0.28, 0.38),
        "pins": (0.63, 0.70, 0.78),
    }
    for name, parts in groups.items():
        for i, part in enumerate(parts):
            if not part.val().isValid():
                raise ValueError(name)
            kit.add(part, name=f"{name}_{i}", color=cq.Color(*colours[name]))
        mesh = cq.Compound.makeCompound([part.val() for part in parts])
        mesh.exportStl(
            str(MJ / "meshes" / f"front_{name}.stl"), tolerance=0.08, angularTolerance=0.14
        )
    for mount in groups["clevis"]:
        if groups["stay"][0].val().intersect(mount.val()).Volume() > 1e-5:
            raise ValueError("Stay intersects mounting block")
    kit.export(str(OUT / "front_brace.step"))
    tree = ET.parse(MJ / "ackermann_rover.xml")
    base = tree.find(".//body[@name='base_link']")
    for name, rgb in colours.items():
        key = "front_" + name
        ET.SubElement(
            tree.find("asset"), "mesh", name=key, file=key + ".stl", scale="0.001 0.001 0.001"
        )
        ET.SubElement(
            base,
            "geom",
            type="mesh",
            mesh=key,
            name=key,
            rgba=" ".join(map(str, (*rgb, 1))),
            contype="0",
            conaffinity="0",
            mass="0",
        )
    ET.indent(tree)
    tree.write(MJ / "ackermann_front_brace.xml")
    print(
        f"Pin spacing {SPAN:.2f} mm, blank {SPAN + 26:.2f} mm, inclination from deck {90 - ANGLE:.2f} deg"
    )


if __name__ == "__main__":
    build()
