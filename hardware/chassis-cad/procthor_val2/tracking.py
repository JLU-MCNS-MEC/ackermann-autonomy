"""Rear-axle tracking and continuous setpoints for the apartment simulation."""

import numpy as np


def ramp(t):
    """Unit smoothstep, clamped before and after the transition."""
    x = min(max(t, 0.0), 1.0)
    return x * x * x * (10 + x * (-15 + 6 * x))


class Tracker:
    def __init__(self, route, yaw, wheelbase, kmax):
        if len(route) < 2 or len(route) != len(yaw) or wheelbase <= 0 or kmax <= 0:
            raise ValueError("Invalid route or vehicle dimensions")
        self.half = wheelbase / 2
        self.kmax = kmax
        self.rear = route - self.half * np.column_stack((np.cos(yaw), np.sin(yaw)))
        self.progress = 0
        self.k = 0.0
        self.stop_time = None

    def aim(self, xy, frame, now):
        rear = xy - self.half * frame[0]
        section = self.rear[self.progress : self.progress + 12]
        self.progress += int(np.linalg.norm(section - rear, axis=1).argmin())
        target = self.rear[min(self.progress + 7, len(self.rear) - 1)]
        f, left = frame @ (target - rear)
        if (
            self.stop_time is None
            and self.progress >= len(self.rear) - 8
            and np.linalg.norm(self.rear[-1] - rear) <= 0.25
        ):
            self.stop_time = now
        if f < 0.06:
            return self.k, target
        return float(np.clip(2 * left / (f * f + left * left), -self.kmax, self.kmax)), target

    def command(self, now, dt, desired):
        # 2 s deceleration at 0.25 m/s covers 0.25 m by symmetry.
        scale = ramp(now / 2) if self.stop_time is None else 1 - ramp((now - self.stop_time) / 2)
        self.k += max(-3 * dt, min(3 * dt, (desired - self.k) * dt / 0.10))
        return self.k, 0.25 * scale


def choose_prediction(pred, desired, kmax, wheelbase):
    """Accept only forward predictions compatible with the local route curvature."""
    if pred.shape != (10, 3) or not np.isfinite(pred).all():
        raise ValueError("Expected ten finite SE(2) predictions")
    best = None
    for i, (f, left, _) in enumerate(pred):
        if not 0.16 <= f <= 1.0:
            continue
        k = 2 * left / (f * f + left * left + wheelbase * f)
        if abs(k) > kmax or abs(k - desired) > 0.2:
            continue
        score = abs(k - desired) + 0.1 * abs(f - 0.35)
        if best is None or score < best[0]:
            best = (score, i, k)
    return (None, None) if best is None else best[1:]
