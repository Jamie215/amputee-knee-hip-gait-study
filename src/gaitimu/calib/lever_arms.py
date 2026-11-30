"""Joint-centre position in each sensor frame ("lever arms") from movement.

Seel, Schauer & Raisch (2012); Seel et al. (2014), Eqs. 7-9.

Idea (the "merry-go-round"): each accelerometer feels the joint centre's acceleration
PLUS the swing of the sensor around it. With the right lever arms o1, o2 (joint centre
-> sensor, in each sensor frame) both corrected readings describe the same point, so
their LENGTHS must match at every instant:

    || a1 - C1 o1 ||  -  || a2 - C2 o2 ||  =  0,     C = [ω×]² + [ω̇×]

We find o1, o2 by least squares over many samples of varied movement. For a hinge,
every point on the axis satisfies this, so a small penalty on |o| keeps the solution
near the sensors; `shift_to_axis` then applies Seel's Eq. 9 once the axis is known.
"""
from __future__ import annotations

from dataclasses import dataclass

import numpy as np
from scipy.optimize import least_squares

from ..estimation.kinematics import angular_acceleration, rotational_accel_matrix


@dataclass
class LeverArmResult:
    o1: np.ndarray            # joint centre -> sensor 1, sensor-1 frame (m)
    o2: np.ndarray            # joint centre -> sensor 2, sensor-2 frame (m)
    residual_rms: float       # m/s^2, RMS of the length mismatch
    n_samples: int


def _select(mask, max_samples, rng):
    idx = np.flatnonzero(mask)
    if len(idx) > max_samples:
        idx = np.sort(rng.choice(idx, max_samples, replace=False))
    return idx


def estimate_lever_arms(acc1, gyr1, acc2, gyr2, fs: float, mask=None,
                        max_samples: int = 1500, reg: float = 0.05, seed: int = 0) -> LeverArmResult:
    """acc in m/s^2, gyr in rad/s, both (N, 3); mask selects usable (moving, valid) samples."""
    acc1, gyr1, acc2, gyr2 = (np.asarray(x, float) for x in (acc1, gyr1, acc2, gyr2))
    wd1 = angular_acceleration(gyr1, fs)
    wd2 = angular_acceleration(gyr2, fs)
    if mask is None:
        mask = np.ones(len(acc1), bool)
    mask = mask & (np.linalg.norm(gyr1, axis=1) + np.linalg.norm(gyr2, axis=1) > 0.3)
    rng = np.random.default_rng(seed)
    idx = _select(mask, max_samples, rng)
    if len(idx) < 30:
        raise ValueError("not enough movement to estimate lever arms (need varied joint motion)")
    C1 = rotational_accel_matrix(gyr1[idx], wd1[idx])
    C2 = rotational_accel_matrix(gyr2[idx], wd2[idx])
    a1, a2 = acc1[idx], acc2[idx]

    def resid(x):
        o1, o2 = x[:3], x[3:]
        e = np.linalg.norm(a1 - C1 @ o1, axis=1) - np.linalg.norm(a2 - C2 @ o2, axis=1)
        return np.concatenate([e, reg * x])

    best = None
    for x0 in ([0.1, 0, 0, 0.1, 0, 0], [0, 0.1, 0, 0, 0.1, 0], [0, 0, 0.1, 0, 0, 0.1],
               [0, 0, -0.1, 0, 0, -0.1]):
        r = least_squares(resid, np.array(x0, float), method="lm")
        if best is None or r.cost < best.cost:
            best = r
    e = resid(best.x)[:-6]
    return LeverArmResult(best.x[:3], best.x[3:], float(np.sqrt(np.mean(e ** 2))), len(idx))


def shift_to_axis(o1: np.ndarray, o2: np.ndarray, j1: np.ndarray, j2: np.ndarray):
    """Seel Eq. 9: slide a hinge's joint-centre estimate along the axis toward the sensors.

    o here points joint centre -> sensor, so the point on the axis closest to the sensors
    is found by removing the shared along-axis component.
    """
    s = (np.dot(o1, j1) + np.dot(o2, j2)) / 2.0
    return o1 - j1 * s, o2 - j2 * s
