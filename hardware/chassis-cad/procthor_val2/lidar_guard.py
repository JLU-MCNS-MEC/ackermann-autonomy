"""Forward speed envelope for the simulated 3030 rover, in metres and seconds."""

import math

import numpy as np

# Covers the steered tires and chassis, including a small lateral allowance.
HALF_WIDTH = 0.31
HALF_LENGTH = 0.31
HORIZON = 0.60
STEPS = np.linspace(0.0, HORIZON, 61)
MAX_AGE = 0.30
RESERVE = 0.08
DECEL = 0.30
REACTION = 0.15


def swept_gap(points, curvature, wheelbase=0.435):
    """First rear-axle travel at which the body sweeps a return. Input is forward/left."""
    if not math.isfinite(curvature) or wheelbase <= 0:
        raise ValueError("Invalid steering geometry")
    if not len(points):
        return HORIZON
    first = _first_hit(points, curvature, wheelbase, STEPS)
    if first is None:
        return HORIZON
    if first == 0:
        return 0.0
    # Refine only the first occupied interval to avoid centimetre jumps near rest.
    fine = np.linspace(STEPS[first - 1], STEPS[first], 11)
    return float(fine[_first_hit(points, curvature, wheelbase, fine)])


def _first_hit(points, curvature, wheelbase, steps):
    f, l = points.T
    a = steps[:, None] * curvature
    c, s = np.cos(a), np.sin(a)
    if abs(curvature) < 1e-6:
        x, y = steps[:, None], 0.0
    else:
        x, y = s / curvature, (1 - c) / curvature
    dx = f + wheelbase / 2 - x
    dy = l - y
    blocked = (
        (abs(dx * c + dy * s - wheelbase / 2) <= HALF_LENGTH + 1e-10)
        & (abs(dy * c - dx * s) <= HALF_WIDTH + 1e-10)
    ).any(axis=1)
    return blocked.argmax() if blocked.any() else None


def speed_limit(gap, extra_delay=0.0):
    """Solve v * reaction + v^2 / (2 * decel) <= gap - reserve."""
    if not math.isfinite(extra_delay) or extra_delay < 0:
        raise ValueError("Additional reaction time must be nonnegative and finite")
    if not math.isfinite(gap) or gap <= RESERVE + 0.001:
        return 0.0
    v0 = DECEL * (REACTION + extra_delay)
    return min(0.25, math.sqrt(v0 * v0 + 2 * DECEL * (gap - RESERVE)) - v0)


class LidarGuard:
    """Latch faults and stops until the simulation ends. Only forward motion is supported."""

    def __init__(self, wheelbase, extra_delay=0.0):
        self.extra_delay = extra_delay
        self.wheelbase = wheelbase
        self.stamp = None
        self.world = np.empty((0, 2))
        self.cells = {}
        self.reason = None
        self.gap = None
        self.limit = 0.0
        self.command = 0.0

    def ingest(self, stamp, origin, axes, cloud):
        # base_link uses +Y forward, +X right. Keep observed surfaces at chassis height.
        if (
            not math.isfinite(stamp)
            or cloud.ndim != 2
            or cloud.shape[1] != 3
            or not len(cloud)
            or not np.isfinite(cloud).all()
            or not np.isfinite(origin).all()
            or not np.isfinite(axes).all()
        ):
            self.reason = "invalid scan"
            return
        if self.stamp is not None and stamp <= self.stamp:
            return
        self.stamp = stamp
        x, y, z = cloud.T
        # Keep static returns as they enter the near-field blind zone. A voxel
        # retains its last actual observation, never a synthetic obstacle centre.
        keep = (z > 0.055) & (z < 0.75) & (abs(x) < 1.4) & (abs(y) < 1.8)
        seen = origin + np.column_stack((y[keep], -x[keep])) @ axes
        self.cells = {key: value for key, value in self.cells.items() if stamp - value[0] <= 7.0}
        for key, point in zip(np.floor(seen / 0.015).astype(int), seen, strict=True):
            self.cells[tuple(key)] = (stamp, point)
        self.world = np.array([v[1] for v in self.cells.values()]).reshape(-1, 2)

    def update(self, now, xy, frame, current, desired):
        if self.reason:
            self.limit = 0.0
            return
        if self.stamp is None or not 0 <= now - self.stamp <= MAX_AGE:
            self.reason = "scan timeout"
            self.limit = 0.0
            return
        pts = (self.world - xy) @ frame.T
        pts = pts[(pts[:, 0] >= -0.6) & (pts[:, 0] < 1.15) & (abs(pts[:, 1]) < 0.95)]
        self.gap = min(swept_gap(pts, k, self.wheelbase) for k in (current, desired))
        self.limit = speed_limit(self.gap, self.extra_delay)
        if self.limit == 0.0:
            self.reason = "lidar stop"

    def apply(self, requested, dt):
        # The cap falls before the normal braking envelope. A late obstacle or
        # sensor failure must be allowed to interrupt normal smoothing.
        demand = min(requested, self.limit)
        if self.reason:
            self.command = 0.0
        else:
            self.command = max(self.command - 0.55 * dt, min(self.command + 0.32 * dt, demand))
        return self.command
