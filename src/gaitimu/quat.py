"""Quaternion and rotation helpers (vectorised numpy).

Conventions used everywhere in gaitimu:
  * quaternions are (w, x, y, z), unit length, Hamilton product;
  * ``q_AB`` rotates a vector from frame B into frame A: v_A = rotate(q_AB, v_B);
  * frames are right-handed.

Ported from DualIMU_Goniometer/knee_collector_uart.py (q_mul, q_conj, q_normalize,
q_canonical, q_from_axis_angle, average_quaternion, relative_quaternion,
gravity_in_board) and extended to work on arrays of shape (..., 4).
"""
from __future__ import annotations

import numpy as np

WORLD_UP = np.array([0.0, 0.0, 1.0])


def q_mul(a, b):
    """Hamilton product a ⊗ b for arrays of shape (..., 4)."""
    a = np.asarray(a, float)
    b = np.asarray(b, float)
    aw, ax, ay, az = np.moveaxis(a, -1, 0)
    bw, bx, by, bz = np.moveaxis(b, -1, 0)
    return np.stack([
        aw * bw - ax * bx - ay * by - az * bz,
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
    ], axis=-1)


def q_conj(q):
    q = np.asarray(q, float)
    return q * np.array([1.0, -1.0, -1.0, -1.0])


def q_normalize(q):
    q = np.asarray(q, float)
    n = np.linalg.norm(q, axis=-1, keepdims=True)
    return q / np.where(n == 0, 1.0, n)


def q_canonical(q):
    """Same rotation with w >= 0 (q and -q are the same rotation)."""
    q = np.asarray(q, float)
    return np.where(q[..., :1] < 0, -q, q)


def q_from_axis_angle(axis, angle):
    axis = np.asarray(axis, float)
    axis = axis / np.linalg.norm(axis, axis=-1, keepdims=True)
    angle = np.asarray(angle, float)[..., None]
    return np.concatenate([np.cos(angle / 2), axis * np.sin(angle / 2)], axis=-1)


def q_exp(rotvec):
    """Rotation vector (axis * angle, rad) -> unit quaternion."""
    v = np.asarray(rotvec, float)
    theta = np.linalg.norm(v, axis=-1, keepdims=True)
    half = theta / 2
    # sin(x)/x safe for small angles
    k = np.where(theta > 1e-12, np.sin(half) / np.where(theta > 1e-12, theta, 1.0), 0.5)
    return np.concatenate([np.cos(half), v * k], axis=-1)


def q_log(q):
    """Unit quaternion -> rotation vector (rad); shortest rotation."""
    q = q_canonical(q_normalize(q))
    w = np.clip(q[..., :1], -1.0, 1.0)
    v = q[..., 1:]
    s = np.linalg.norm(v, axis=-1, keepdims=True)
    angle = 2 * np.arctan2(s, w)
    k = np.where(s > 1e-12, angle / np.where(s > 1e-12, s, 1.0), 2.0)
    return v * k


def q_rotate(q, v):
    """Rotate vector(s) v by q: returns q ⊗ v ⊗ q*. Broadcasts over leading dims."""
    q = np.asarray(q, float)
    v = np.asarray(v, float)
    w = q[..., :1]
    u = q[..., 1:]
    t = 2 * np.cross(u, v)
    return v + w * t + np.cross(u, t)


def q_to_rotmat(q):
    q = q_normalize(q)
    w, x, y, z = np.moveaxis(q, -1, 0)
    return np.stack([
        np.stack([1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)], -1),
        np.stack([2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)], -1),
        np.stack([2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)], -1),
    ], axis=-2)


def q_from_rotmat(R):
    from scipy.spatial.transform import Rotation
    xyzw = Rotation.from_matrix(np.asarray(R, float)).as_quat()
    return q_canonical(np.concatenate([xyzw[..., 3:], xyzw[..., :3]], axis=-1))


def relative_quaternion(q_a, q_b):
    """Rotation of frame b relative to frame a: q_ab = conj(q_wa) ⊗ q_wb."""
    return q_mul(q_conj(q_a), q_b)


def average_quaternion(qs):
    """Mean rotation of an (N, 4) array (eigenvector method, sign-safe)."""
    qs = q_normalize(np.asarray(qs, float))
    M = qs.T @ qs
    vals, vecs = np.linalg.eigh(M)
    return q_canonical(vecs[:, -1])


def gravity_in_board(q_world_board):
    """World 'up' expressed in the board frame (unit vector). Yaw-invariant."""
    return q_rotate(q_conj(q_world_board), WORLD_UP)


def twist_angle(q, axis):
    """Signed angle (rad) of the rotation q about a unit axis (swing-twist split)."""
    q = q_normalize(q)
    axis = np.asarray(axis, float)
    axis = axis / np.linalg.norm(axis)
    proj = np.sum(q[..., 1:] * axis, axis=-1)
    return 2 * np.arctan2(proj, q[..., 0])


def wrap_angle(a):
    """Wrap radians to (-pi, pi]."""
    return (np.asarray(a) + np.pi) % (2 * np.pi) - np.pi


def skew(v):
    """Cross-product matrix [v×] such that skew(v) @ b == np.cross(v, b)."""
    x, y, z = v
    return np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]], float)
