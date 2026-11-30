"""Relative orientation between two connected segments WITHOUT a magnetometer.

Implements the joint-constraint filter of Weygers et al. (2020), "Drift-free inertial
sensor-based joint kinematics for long-term arbitrary movements", IEEE Sensors J.

Plain-language summary
----------------------
1. PREDICT: turn each sensor's orientation guess by its gyroscope reading (Eq. 2).
2. SHIFT: move each accelerometer reading to the joint centre using the lever arms,
   removing the "merry-go-round" swing term (Eq. 5).
3. CHECK: both shifted readings describe the SAME point (the joint centre), so after
   rotating each into the common world frame they must be equal (Eq. 4):
        R1 · a_jc1  =  R2 · a_jc2
   Movement (forward/sideways accelerations that both sensors share) locks the
   sensors' relative heading; gravity alone would only lock tilt.
4. CORRECT both orientations together with a multiplicative extended Kalman filter
   (Algorithm 1). The state is a small rotation η (3 numbers per sensor, 6 total)
   around the current guesses: R ≈ R̃ (I + [η×]) (Eq. 6).

The absolute orientations may drift; their RELATIVE orientation does not, as long as
the joint moves now and then. During long still periods the relative heading coasts on
the gyros (paper §VI) -- the quality report shows when that happened.

Offline we run the filter forwards AND backwards in time and blend the two using their
uncertainties, so the start of a recording does not depend on the filter having
"warmed up" (a simple stand-in for the paper's optimisation-based smoother).
"""
from __future__ import annotations

from dataclasses import dataclass
from typing import Optional

import numpy as np

from ..quat import q_conj, q_exp, q_mul, q_normalize, q_to_rotmat, relative_quaternion, skew
from .kinematics import angular_acceleration, joint_centre_acceleration


@dataclass
class RelativeResult:
    q1: np.ndarray           # (N, 4) world <- sensor 1 (world heading arbitrary, may drift)
    q2: np.ndarray           # (N, 4) world <- sensor 2
    q_rel: np.ndarray        # (N, 4) sensor 2 relative to sensor 1 (the part that matters)
    rel_sigma_deg: np.ndarray  # (N,) 1-sigma uncertainty of the relative orientation
    link_residual: np.ndarray  # (N,) |R1 a1 - R2 a2| after the update, m/s^2 (NaN if skipped)


def _tilt_quat(acc):
    """Orientation (world <- sensor) with the measured 'up' mapped to world z; heading 0."""
    up = acc / np.linalg.norm(acc)
    z = np.array([0.0, 0.0, 1.0])
    v = np.cross(up, z)
    s = np.linalg.norm(v)
    c = float(np.dot(up, z))
    if s < 1e-9:
        return np.array([1.0, 0, 0, 0]) if c > 0 else np.array([0.0, 1, 0, 0])
    ang = np.arctan2(s, c)
    return np.concatenate([[np.cos(ang / 2)], v / s * np.sin(ang / 2)])


class WeygersMEKF:
    """Joint-constraint MEKF for one pair of sensors (one joint)."""

    def __init__(self, fs: float, gyro_sigma: float = 0.01, link_sigma: float = 0.8,
                 p0: float = 1.0):
        self.fs = fs
        self.dt = 1.0 / fs
        self.gyro_sigma = gyro_sigma    # rad/s, gyro noise + unmodelled residual bias
        self.link_sigma = link_sigma    # m/s^2, mismatch allowed in the link equation
        self.p0 = p0                    # rad^2, initial uncertainty (relative heading unknown)

    def run(self, ajc1, gyr1, ajc2, gyr2, valid=None, q1_0=None, q2_0=None):
        n = len(gyr1)
        dt = self.dt
        valid = np.ones(n, bool) if valid is None else np.asarray(valid, bool)
        first = int(np.argmax(valid))
        q1 = np.array(q1_0 if q1_0 is not None else _tilt_quat(ajc1[first]), float)
        q2 = np.array(q2_0 if q2_0 is not None else _tilt_quat(ajc2[first]), float)
        P = np.eye(6) * self.p0
        Qd = np.eye(6) * (self.gyro_sigma * dt) ** 2
        Rm = np.eye(3) * self.link_sigma ** 2
        Q1 = np.zeros((n, 4)); Q2 = np.zeros((n, 4))
        sig = np.zeros(n); res = np.full(n, np.nan)
        I6 = np.eye(6)
        for k in range(n):
            if k > 0:
                # time update (Algorithm 1, steps 5-6). Error is in the body frame, so it
                # is carried along by the inverse of this step's rotation.
                d1 = q_exp(gyr1[k - 1] * dt)
                d2 = q_exp(gyr2[k - 1] * dt)
                q1 = q_mul(q1, d1)
                q2 = q_mul(q2, d2)
                F = np.zeros((6, 6))
                F[:3, :3] = q_to_rotmat(d1).T
                F[3:, 3:] = q_to_rotmat(d2).T
                P = F @ P @ F.T + Qd
            if valid[k]:
                # measurement update (steps 8-13) with the link equation (Eq. 4)
                R1 = q_to_rotmat(q1)
                R2 = q_to_rotmat(q2)
                a1, a2 = ajc1[k], ajc2[k]
                e = R1 @ a1 - R2 @ a2
                H = np.hstack([-R1 @ skew(a1), R2 @ skew(a2)])   # d e / d eta
                S = H @ P @ H.T + Rm
                K = P @ H.T @ np.linalg.inv(S)
                eta = K @ (-e)
                q1 = q_mul(q1, q_exp(eta[:3]))
                q2 = q_mul(q2, q_exp(eta[3:]))
                IKH = I6 - K @ H
                P = IKH @ P @ IKH.T + K @ Rm @ K.T              # Joseph form (stable)
                res[k] = np.linalg.norm(q_to_rotmat(q1) @ a1 - q_to_rotmat(q2) @ a2)
            q1 = q_normalize(q1); q2 = q_normalize(q2)
            P = 0.5 * (P + P.T)
            Q1[k], Q2[k] = q1, q2
            # uncertainty of the RELATIVE orientation (difference of the two errors, world-aligned approx.)
            Prel = P[:3, :3] + P[3:, 3:] - P[:3, 3:] - P[3:, :3]
            sig[k] = np.sqrt(max(np.trace(Prel), 0.0) / 3.0)
        return Q1, Q2, sig, res


def estimate_relative(acc1, gyr1, acc2, gyr2, fs: float, o1, o2, valid=None,
                      two_pass: bool = True, **filter_kw) -> RelativeResult:
    """Relative orientation of sensor 2 w.r.t. sensor 1 across a joint.

    acc in m/s^2 (specific force), gyr in rad/s, o1/o2 = joint centre -> sensor (m) in each
    sensor frame (from calib.lever_arms).
    """
    acc1, gyr1, acc2, gyr2 = (np.asarray(x, float) for x in (acc1, gyr1, acc2, gyr2))
    ajc1 = joint_centre_acceleration(acc1, gyr1, angular_acceleration(gyr1, fs), np.asarray(o1))
    ajc2 = joint_centre_acceleration(acc2, gyr2, angular_acceleration(gyr2, fs), np.asarray(o2))
    f = WeygersMEKF(fs, **filter_kw)
    q1, q2, sig_f, res = f.run(ajc1, gyr1, ajc2, gyr2, valid)
    q_rel = relative_quaternion(q1, q2)
    sig = sig_f
    if two_pass:
        # backward in time: reverse the samples and negate the gyro (ω̇ and the shifted
        # accelerations are unchanged by time reversal).
        v = None if valid is None else np.asarray(valid, bool)[::-1]
        b1, b2, sig_b, _ = f.run(ajc1[::-1], -gyr1[::-1], ajc2[::-1], -gyr2[::-1], v)
        qrel_b = relative_quaternion(b1, b2)[::-1]
        sig_b = sig_b[::-1]
        # inverse-variance blend of the two relative estimates
        w_f = 1.0 / np.maximum(sig_f, 1e-6) ** 2
        w_b = 1.0 / np.maximum(sig_b, 1e-6) ** 2
        sgn = np.sign(np.sum(q_rel * qrel_b, axis=1, keepdims=True))
        sgn[sgn == 0] = 1
        q_rel = q_normalize(w_f[:, None] * q_rel + w_b[:, None] * sgn * qrel_b)
        sig = 1.0 / np.sqrt(w_f + w_b)
    return RelativeResult(q1, q2, q_rel, np.rad2deg(sig), res)
