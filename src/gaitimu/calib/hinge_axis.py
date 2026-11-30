"""Hinge (knee) axis direction in each sensor frame, from gyroscope data.

Seel et al. (2014), Eqs. 3-6. On a hinge the two angular velocities differ only by
rotation ABOUT the axis, so the parts NOT about the axis have the same length:

    || g1 × j1 ||  -  || g2 × j2 ||  =  0      for every sample

j1, j2 are written in spherical coordinates (2 angles each) and found by least squares
over varied movement (a pure pendulum swing is not enough: the thigh must also move in
other directions; see Nowka, Kok & Seel 2019).

Sign handling: the constraint can't tell j from -j.
  * match_signs() makes j1 and j2 point the same way using the relative orientation
    (R_s1s2 j2 must equal j1 for a hinge);
  * the overall sign (which way is flexion) is fixed later in joint_angles.py.
"""
from __future__ import annotations

from dataclasses import dataclass

import numpy as np
from scipy.optimize import least_squares

from ..quat import q_rotate


@dataclass
class AxisResult:
    j1: np.ndarray
    j2: np.ndarray
    residual_rms: float      # rad/s
    n_samples: int
    excitation: float        # rad/s, RMS of the off-axis angular rate (how informative the data was)


def _sph(phi, theta):
    return np.array([np.cos(phi) * np.cos(theta), np.cos(phi) * np.sin(theta), np.sin(phi)])


def estimate_hinge_axis(gyr1, gyr2, mask=None, max_samples: int = 2000, seed: int = 0) -> AxisResult:
    gyr1 = np.asarray(gyr1, float)
    gyr2 = np.asarray(gyr2, float)
    if mask is None:
        mask = np.ones(len(gyr1), bool)
    mask = mask & (np.linalg.norm(gyr1, axis=1) + np.linalg.norm(gyr2, axis=1) > 0.2)
    idx = np.flatnonzero(mask)
    if len(idx) > max_samples:
        idx = np.sort(np.random.default_rng(seed).choice(idx, max_samples, replace=False))
    if len(idx) < 30:
        raise ValueError("not enough movement to estimate the joint axis")
    g1, g2 = gyr1[idx], gyr2[idx]

    def resid(x):
        j1, j2 = _sph(x[0], x[1]), _sph(x[2], x[3])
        return np.linalg.norm(np.cross(g1, j1), axis=1) - np.linalg.norm(np.cross(g2, j2), axis=1)

    best = None
    rng = np.random.default_rng(seed)
    starts = [np.zeros(4)] + [rng.uniform([-1.5, -3.1, -1.5, -3.1], [1.5, 3.1, 1.5, 3.1]) for _ in range(11)]
    for x0 in starts:
        r = least_squares(resid, x0, method="lm")
        if best is None or r.cost < best.cost:
            best = r
    j1, j2 = _sph(best.x[0], best.x[1]), _sph(best.x[2], best.x[3])
    e = resid(best.x)
    exc = float(np.sqrt(np.mean(np.linalg.norm(np.cross(g1, j1), axis=1) ** 2)))
    return AxisResult(j1, j2, float(np.sqrt(np.mean(e ** 2))), len(idx), exc)


def match_signs(j1: np.ndarray, j2: np.ndarray, q_rel: np.ndarray, valid=None):
    """Flip j2 if needed so that R_s1s2 · j2 ≈ j1 (both point the same way).

    q_rel: (N, 4) relative orientation of sensor 2 in sensor-1 coordinates.
    """
    v = q_rotate(q_rel, j2)
    d = v @ j1
    if valid is not None:
        d = d[np.asarray(valid, bool)]
    return (j1, j2) if np.nanmean(d) >= 0 else (j1, -j2)


def axis_from_relative_rotation(q_rel: np.ndarray, fs: float, mask=None) -> np.ndarray:
    """Cross-check: principal direction of the relative angular velocity (sensor-1 frame).

    For a hinge, sensor 2 only rotates relative to sensor 1 about the joint axis, so the
    relative rotation rate points along j1. Returns a unit vector (sign arbitrary).
    """
    from ..quat import q_conj, q_log, q_mul
    dq = q_mul(q_rel[1:], q_conj(q_rel[:-1]))     # increment expressed in sensor-1 frame
    w = q_log(dq) * fs
    if mask is not None:
        w = w[np.asarray(mask, bool)[1:]]
    w = w[np.linalg.norm(w, axis=1) > 0.1]
    if len(w) < 10:
        raise ValueError("not enough relative rotation")
    vals, vecs = np.linalg.eigh(w.T @ w)
    return vecs[:, -1]
