"""From relative orientation to clinical joint angles.

Hinge joints (knee, prosthetic knee): the rotation since the reference pose, projected
on the knee axis (swing-twist split), plus the goniometer reading at the reference:

    angle(t) = goniometer_ref + sign * twist( q_rel(t) ⊗ q_ref* , j1 )

Ball joints (hip): the same "rotation since the reference pose", decomposed in a joint
frame built from the functional flexion axis (dominant axis of hip motion) and the
vertical at the reference pose. Flexion is the primary output; abduction and rotation
are EXPERIMENTAL (sign conventions not yet validated).

Which way is flexion? An explicit 'flexion_check' event (operator bends the joint) wins;
otherwise the joint is assumed to flex further than it extends during activity.
"""
from __future__ import annotations

from dataclasses import dataclass
from typing import Optional

import numpy as np
from scipy.spatial.transform import Rotation

from ..quat import q_conj, q_mul, q_to_rotmat, twist_angle, wrap_angle


@dataclass
class AngleResult:
    flex_deg: np.ndarray
    abd_deg: Optional[np.ndarray] = None
    rot_deg: Optional[np.ndarray] = None
    sign: float = 1.0
    sign_source: str = "asymmetry"
    sign_confidence: float = 0.0   # 0..1, how clearly the data said which way is flexion


def rotation_since_reference(q_rel: np.ndarray, q_ref: np.ndarray) -> np.ndarray:
    """Rotation from the reference pose to now, expressed in sensor-1 coordinates."""
    return q_mul(q_rel, q_conj(q_ref))


def flexion_sign(theta_deg: np.ndarray, mask=None, check: Optional[np.ndarray] = None):
    """+1/-1 so that flexion is positive. Returns (sign, source, confidence)."""
    if check is not None and np.any(check):
        change = np.nanmedian(theta_deg[check])
        return (1.0 if change >= 0 else -1.0), "flexion_check", 1.0
    x = theta_deg if mask is None or not np.any(mask) else theta_deg[mask]
    x = x[np.isfinite(x)]
    if len(x) == 0:
        return 1.0, "default", 0.0
    hi, lo = np.percentile(x, 99), -np.percentile(x, 1)
    conf = abs(hi - lo) / max(hi + lo, 1e-9)
    return (1.0 if hi >= lo else -1.0), "asymmetry", float(min(conf, 1.0))


def hinge_angle(q_rel, j1, q_ref, gonio_deg: float = 0.0, activity_mask=None,
                check_mask=None, sign: Optional[float] = None) -> AngleResult:
    d = rotation_since_reference(q_rel, q_ref)
    theta = np.rad2deg(wrap_angle(twist_angle(d, j1)))
    if sign is None:
        sign, src, conf = flexion_sign(theta, activity_mask, check_mask)
    else:
        src, conf = "setup", 1.0
    return AngleResult(gonio_deg + sign * theta, sign=sign, sign_source=src, sign_confidence=conf)


def ball_joint_frame(e1: np.ndarray, up_ref: np.ndarray) -> np.ndarray:
    """Columns: e1 = flexion axis, e2 = e3 × e1, e3 = vertical at the reference (sensor-1 frame)."""
    e1 = e1 / np.linalg.norm(e1)
    e3 = up_ref - np.dot(up_ref, e1) * e1
    e3 = e3 / np.linalg.norm(e3)
    e2 = np.cross(e3, e1)
    return np.column_stack([e1, e2, e3])


def ball_angles(q_rel, e1, up_ref, q_ref, gonio_deg: float = 0.0, activity_mask=None,
                check_mask=None, sign: Optional[float] = None) -> AngleResult:
    E = ball_joint_frame(e1, up_ref)
    D = q_to_rotmat(rotation_since_reference(q_rel, q_ref))
    DE = np.einsum("ji,njk,kl->nil", E, D, E)        # E^T D E
    eul = np.rad2deg(Rotation.from_matrix(DE).as_euler("XYZ"))
    flex, abd, rot = eul[:, 0], eul[:, 1], eul[:, 2]
    if sign is None:
        sign, src, conf = flexion_sign(flex, activity_mask, check_mask)
    else:
        src, conf = "setup", 1.0
    return AngleResult(gonio_deg + sign * flex, abd, rot, sign, src, conf)
