"""Fit timestamped LightNav poses to a short feasible rear-axle arc."""

import numpy as np


def fit_arc(pred, origin, initial, xy, frame, age, desired, limit, length):
    """Return display index, fitted curvature and diagnostic loss in metres."""
    if pred.shape != (10, 3) or not np.isfinite(pred).all() or min(limit, length) <= 0:
        raise ValueError("Expected ten finite poses and positive geometry")
    if not 0 <= age < 1.0:
        return None, None, None
    pos = (origin + pred[:, :2] @ initial - xy) @ frame.T
    yaw = pred[:, 2] + np.arctan2(initial[0] @ frame[1], initial[0] @ frame[0])
    rear = pos + length / 2 * np.column_stack((1 - np.cos(yaw), -np.sin(yaw)))
    # Discard elapsed samples and reject pivot turns or reversed motion.
    remaining = np.arange(1, 11) * 0.1 - age
    mask = (remaining > 1e-6) & (pos[:, 0] > 0.06) & (rear[:, 0] > 0.06) & (abs(yaw) < 1.35)
    if mask.sum() < 2 or np.max(pos[mask, 0]) < 0.16:
        return None, None, None
    x, y = rear[mask].T
    if np.any(np.diff(x) < -0.025):
        return None, None, None
    # Chord constraint 2*y=k*(x²+y²), and heading change per arc length.
    chord = np.hypot(x, y)
    prior = np.clip(desired, -limit, limit)
    k = np.linspace(max(-limit, prior - 0.19), min(limit, prior + 0.19), 41)[:, None]
    turn = 2 * np.arcsin(np.clip(k * chord / 2, -1, 1))
    error = (y - k * chord**2 / 2) ** 2 + (0.14 * (yaw[mask] - turn)) ** 2
    weights = np.exp(-remaining[mask] / 0.55)
    loss = np.average(error, axis=1, weights=weights) + 0.025 * (k[:, 0] - prior) ** 2
    best = np.argmin(loss)
    rms = float(np.sqrt(loss[best]))
    if rms > 0.115:
        return None, None, rms
    display = int(np.flatnonzero(mask)[np.argmin(abs(chord - 0.35))])
    return display, float(k[best, 0]), rms
