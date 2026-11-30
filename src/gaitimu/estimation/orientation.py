"""Single-sensor orientation against gravity (tilt), magnetometer-free.

Used where an angle relative to GRAVITY is wanted (pelvic tilt, spec F4) and for the
legacy cross-check. Joint angles do NOT use this: they come from estimation/relative.py.
Backed by VQF (Laidig & Seel 2023), 6D mode (accelerometer + gyroscope only).
"""
from __future__ import annotations

import numpy as np

from ..quat import gravity_in_board, q_conj, q_mul, twist_angle, wrap_angle


def vqf_orientation(gyr: np.ndarray, acc: np.ndarray, fs: float) -> np.ndarray:
    """(N, 4) quaternions world <- sensor (heading arbitrary). acc m/s^2, gyr rad/s."""
    from vqf import offlineVQF

    out = offlineVQF(np.ascontiguousarray(gyr, float), np.ascontiguousarray(acc, float), None, 1.0 / fs)
    return out["quat6D"]


def up_in_sensor(gyr: np.ndarray, acc: np.ndarray, fs: float) -> np.ndarray:
    """World 'up' direction in the sensor frame over time (drift-free tilt)."""
    return gravity_in_board(vqf_orientation(gyr, acc, fs))


def tilt_about_axis(q_world_sensor: np.ndarray, axis_sensor: np.ndarray, ref_index_mask) -> np.ndarray:
    """Signed rotation (deg) of the sensor about a body-fixed axis since a reference window,
    measured against GRAVITY only (so turning / heading changes do not leak in).

    The 'up' direction seen by the sensor turns the opposite way to the sensor, so the
    sensor's rotation about the axis is minus the rotation of 'up' about it.
    """
    e = np.asarray(axis_sensor, float)
    e = e / np.linalg.norm(e)
    up = gravity_in_board(q_world_sensor)
    m = np.asarray(ref_index_mask, bool)
    u_ref = up[m].mean(axis=0)
    u_ref = u_ref - np.dot(u_ref, e) * e
    u = up - (up @ e)[:, None] * e
    ang_up = np.arctan2(np.cross(u_ref, u) @ e, u @ u_ref)
    return -np.rad2deg(ang_up)
