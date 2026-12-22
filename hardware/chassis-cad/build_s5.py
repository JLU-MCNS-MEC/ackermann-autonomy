"""S5 trial assembly. +Y is forward, dimensions in mm."""

from collections import Counter
from math import isfinite

import cadquery as cq

from build_s4 import (
    TOE,
    E,
    K,
    V,
    X,
    Y,
    _mast,
    add,
    box,
    export,
    fasten,
    items,
    stock,
)

RAIL = 130.0
FRONT = 100.0


def clearance(length, e=E, nut_length=16):
    """Distance from hardware to front end, including the simplified casting toe."""
    if not all(isfinite(v) and v > 0 for v in (length, e, nut_length)) or not TOE < e < 33:
        raise ValueError("Invalid brace, connector or nut dimension")
    center = (length + 2 * e) / K
    return RAIL - center - max(nut_length / 2, ((33 + 30 + TOE) / 2 - e) * K)


def _support():
    frame, rig = _mast(FRONT)
    # Read the actual beam faces. No overlap or floating gap permitted.
    beams = [
        p.BoundingBox()
        for p in frame
        if p.BoundingBox().xlen > 350 and p.BoundingBox().zmax > 299 and p.Center().y > 0
    ]
    rear, front = sorted(beams, key=lambda b: b.ymin)
    assert abs(rear.ymax - 90) < 1e-5 and abs(front.ymin - rear.ymax - RAIL) < 1e-5
    assert clearance(FRONT) > 10
    post = items[0][3]
    blank = post.translate((0, -75, -300)).intersect(box(-20, -20, 0, 40, 40, RAIL))
    rail = blank.located(cq.Plane((0, 90, 285), xDir=X, normal=Y).location)
    add("rail", "纵梁", "3030 槽 8，长 130，平切", rail, "前中部")
    corner = stock("90.step")
    for end, y, v in [("后", 90, Y), ("前", 220, -Y)]:
        for side, u in [("左", -X), ("右", X)]:
            c = V(0, y, 285) + u * 15
            loc = "纵梁" + end + side
            angle = corner.located(cq.Plane(c, xDir=-u, normal=(-u).cross(v)).location)
            add("square", "90° 直角码", "Alux 3030L，27×27，宽 28，顶板侧去定位耳", angle, loc)
            fasten(c + v * 14.5, u, Y, loc)
            fasten(c + u * 14.5, v, X, loc)
    sizes = Counter(k for k, _, _, _ in items)
    assert sizes == {
        "post": 1,
        "brace": 3,
        "rail": 1,
        "square": 8,
        "acute": 6,
        "plate": 1,
        "nut": 20,
        "bolt": 32,
        "steel": 2,
    }, sizes
    for kind, label, loc, part in items:
        if loc == "前下端" and kind in ("nut", "acute"):
            b = part.BoundingBox()
            print(kind, b.ymin, b.ymax, "end clearance", front.ymin - b.ymax)
            assert rear.ymax < b.ymin < b.ymax < front.ymin
    print(sizes)
    return frame, rig

def build():
    export(*_support(), "S5")


if __name__ == "__main__":
    build()
