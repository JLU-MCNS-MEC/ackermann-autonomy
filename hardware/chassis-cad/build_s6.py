"""S6. Use stock 3030 and the original printed part instead of a drilled plate."""

from collections import Counter

import cadquery as cq

from build_s4 import (
    V,
    X,
    Y,
    Z,
    add,
    box,
    export,
    fasten,
    items,
    plane,
    rod,
    socket,
    spec,
    stock,
)
from build_s5 import _support


def build():
    frame, rig = _support()
    items[:] = [i for i in items if not i[2].startswith(("顶板", "传感器支架")) and i[0] != "post"]
    del spec["立柱"]
    # Cut from a long 3030 section, independent of the 130 mm tie.
    from build_s4 import OUT

    billet = (
        cq.importers.importStep(str(OUT / "S1_fit.step"))
        .solids()
        .vals()[0]
        .translate((0, -75, -300))
    )

    def bar(start, direction, length):
        blank = billet.intersect(box(-20, -20, 0, 40, 40, length))
        return blank.located(
            cq.Plane(start, xDir=Y if direction.x else X, normal=direction).location
        )

    add("post", "立柱", "205 mm", bar((0, 75, 300), Z, 205), "柱身")
    add("cap", "上横梁", "160 mm", bar((-80, 75, 520), X, 160), "柱顶")
    corner = stock("90.step")
    for side, u in [("左", -X), ("右", X)]:
        add("cap", "托条", "80 mm", bar((35 * u.x, 50, 550), Y, 80), side)
        for label, c, v in [
            ("柱顶", V(0, 75, 505) + u * 15, -Z),
            ("托条", V(0, 75, 535) + u * 50, Z),
        ]:
            loc = label + side
            blank = corner if label == "柱顶" else corner.intersect(box(-40, -5, -20, 40, 40, 40))
            part = blank.located(cq.Plane(c, xDir=-u, normal=(-u).cross(v)).location)
            add("square", "90° 直角码", spec["90° 直角码"], part, loc)
            fasten(c + v * 14.5, u, Z if label == "柱顶" else Y, loc)
            fasten(c + u * 14.5, v, X, loc)
        for y in (61, 96):
            p = V(35 * u.x, y, 565)
            bolt = socket(p + Z * 4, Z, 2.75, 2, 2, 1.2).fuse(rod(p - Z * 6, Z, 1.5, 10))
            nut = plane(p - Z * 1.8, Y, -Z).rect(16, 13).extrude(4).val().cut(rod(p, -Z, 1.5, 7))
            add("bolt", "M3×10 低头", "头径 5.5，头高 2", bolt, side)
            add("nut", "M3 槽螺母", "槽 8，16×13×4 占位", nut, side)
            assert rig.intersect(rod(p + Z * 6, Z, 1.6, 60)).Volume() < 1e-5
    counts = Counter(k for k, _, _, _ in items)
    print(counts)
    assert counts == {
        "post": 1,
        "brace": 3,
        "rail": 1,
        "cap": 3,
        "square": 10,
        "acute": 6,
        "nut": 30,
        "bolt": 36,
    }
    export(frame, rig, "S6")


if __name__ == "__main__":
    build()
