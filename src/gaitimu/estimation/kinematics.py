"""Small rigid-body helpers shared by calibration and estimation."""
from __future__ import annotations

import numpy as np


def angular_acceleration(gyr: np.ndarray, fs: float) -> np.ndarray:
    """dω/dt by the 5-point central difference (Seel et al. 2014, Eq. 1).

    ω̇(t) ≈ [ω(t-2Δ) - 8ω(t-Δ) + 8ω(t+Δ) - ω(t+2Δ)] / (12Δ); edges use np.gradient.
    """
    gyr = np.asarray(gyr, float)
    dt = 1.0 / fs
    out = np.gradient(gyr, dt, axis=0)
    if len(gyr) >= 5:
        out[2:-2] = (gyr[:-4] - 8 * gyr[1:-3] + 8 * gyr[3:-1] - gyr[4:]) / (12 * dt)
    return out


def rotational_accel_matrix(w: np.ndarray, wd: np.ndarray) -> np.ndarray:
    """C = [ω×]² + [ω̇×] for each sample, shape (N, 3, 3).

    For a point at offset o from a body's reference point (both in the body frame),
    C @ o = ω × (ω × o) + ω̇ × o is the centripetal + tangential acceleration.
    """
    w = np.atleast_2d(w)
    wd = np.atleast_2d(wd)
    n = len(w)
    S = np.zeros((n, 3, 3))
    D = np.zeros((n, 3, 3))
    for M, v in ((S, w), (D, wd)):
        M[:, 0, 1], M[:, 0, 2] = -v[:, 2], v[:, 1]
        M[:, 1, 0], M[:, 1, 2] = v[:, 2], -v[:, 0]
        M[:, 2, 0], M[:, 2, 1] = -v[:, 1], v[:, 0]
    return S @ S + D


def joint_centre_acceleration(acc: np.ndarray, gyr: np.ndarray, gyr_dot: np.ndarray,
                              o: np.ndarray) -> np.ndarray:
    """Shift accelerometer readings to the joint centre (Seel Eq. 12 / Weygers Eq. 5).

    o: vector FROM the joint centre TO the sensor, in the sensor frame (metres).
    The sensor feels a_jc + ω̇×o + ω×(ω×o); removing that rotation term leaves the
    joint centre's (specific-force) acceleration, the same physical quantity that the
    sensor on the other side of the joint sees.
    """
    C = rotational_accel_matrix(gyr, gyr_dot)
    return acc - np.einsum("nij,j->ni", C, o)


def motion_mask(gyr: np.ndarray, threshold: float = 0.2) -> np.ndarray:
    """Samples where the segment is rotating faster than `threshold` rad/s."""
    return np.linalg.norm(gyr, axis=1) > threshold
