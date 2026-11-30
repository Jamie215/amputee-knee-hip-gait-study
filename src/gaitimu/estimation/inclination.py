"""LEGACY method (DualIMU_Goniometer): knee angle as a difference of gravity inclinations.

Kept only as a cross-check and for re-processing old recordings that have no gyro.
Ported from knee_collector_uart.py (gravity_in_board, estimate_forward,
sagittal_inclination, gravity_knee_angle, average_gravity).

Known limits (why it was replaced): 0 deg = the zeroing pose, not anatomical straight;
it assumes the knee bends in a vertical plane (under-reads in turns and pivots, reads
~0 when bending while side-lying); it cannot measure the hip (pelvic compensation).
"""
from __future__ import annotations

import math
from typing import Optional

import numpy as np

SWEEP_MIN_ANGLE_DEG = 5.0


def _perp(g, d):
    return g - np.dot(g, d) * d


def average_gravity(g_list: np.ndarray) -> Optional[np.ndarray]:
    g = np.asarray(g_list, float)
    if len(g) == 0:
        return None
    m = g.sum(axis=0)
    return m / np.linalg.norm(m)


def estimate_forward(g_list: np.ndarray, d: np.ndarray, min_tilt_deg: float = SWEEP_MIN_ANGLE_DEG):
    """In-plane 'forward' direction learned from how gravity tilts during the sweep.

    Returns a unit vector, or None if the segment barely moved (then it contributes 0).
    """
    ref = None
    acc = np.zeros(3)
    n = 0
    thr = math.sin(math.radians(min_tilt_deg))
    for g in np.asarray(g_list, float):
        r = _perp(g, d)
        rn = np.linalg.norm(r)
        if rn < thr:
            continue
        u = r / rn
        if ref is None:
            ref = u
        s = 1.0 if np.dot(u, ref) >= 0 else -1.0
        acc += s * r
        n += 1
    if n == 0:
        return None
    return acc / np.linalg.norm(acc)


def sagittal_inclination(g: np.ndarray, d: np.ndarray, f: Optional[np.ndarray]) -> np.ndarray:
    """Signed tilt (deg) of gravity g (N,3) from the zero direction d in the (d, f) plane."""
    g = np.atleast_2d(g)
    if f is None:
        return np.zeros(len(g))
    return np.degrees(np.arctan2(g @ f, g @ d))


def legacy_knee_angle(g_thigh: np.ndarray, g_shank: np.ndarray, zero_mask, sweep_mask) -> np.ndarray:
    """Old method end to end: zero directions from the zeroing hold, forward from the sweep.

    g_*: (N, 3) 'up' in each board frame (from a quaternion or a tilt filter).
    """
    zero_mask = np.asarray(zero_mask, bool)
    sweep_mask = np.asarray(sweep_mask, bool)
    out = np.zeros(len(g_thigh))
    for sign, g in ((1.0, g_thigh), (-1.0, g_shank)):
        d = average_gravity(g[zero_mask])
        f = estimate_forward(g[sweep_mask], d)
        out += sign * sagittal_inclination(g, d, f)
    return out
