"""Plain-language checks that tell the operator whether a calibration can be trusted.

Each check returns (ok, message). The pipeline collects them into the quality report;
the future GUI will use the same checks to prompt "repeat calibration".
"""
from __future__ import annotations

from typing import List, Tuple

import numpy as np

LEVER_MIN_M, LEVER_MAX_M = 0.02, 0.50       # sensor 2-50 cm from the joint centre
AXIS_RESIDUAL_MAX = 0.15                    # rad/s, Seel axis-fit residual
EXCITATION_MIN = 0.2                        # rad/s, off-axis motion in the calibration
AXIS_AGREEMENT_MAX_DEG = 10.0               # gyro-based vs relative-rotation axis
LINK_RESIDUAL_MAX = 2.0                     # m/s^2, median link mismatch
REF_SPREAD_MAX_DEG = 3.0                    # joint must be still during the goniometer reading
SIGN_CONFIDENCE_MIN = 0.2

Check = Tuple[bool, str]


def check_lever_arms(o1, o2) -> List[Check]:
    out = []
    for name, o in (("sensor 1", o1), ("sensor 2", o2)):
        d = float(np.linalg.norm(o))
        ok = LEVER_MIN_M <= d <= LEVER_MAX_M
        out.append((ok, f"{name} is {d * 100:.0f} cm from the joint centre"
                    + ("" if ok else " (implausible: needs more varied movement)")))
    return out


def check_axis(residual: float, excitation: float, agreement_deg: float = None) -> List[Check]:
    out = [
        (residual <= AXIS_RESIDUAL_MAX, f"knee-axis fit residual {residual:.3f} rad/s"),
        (excitation >= EXCITATION_MIN, f"calibration movement excitation {excitation:.2f} rad/s"
         + ("" if excitation >= EXCITATION_MIN else " (too little: move the thigh in several directions)")),
    ]
    if agreement_deg is not None:
        out.append((agreement_deg <= AXIS_AGREEMENT_MAX_DEG,
                    f"two axis estimates agree within {agreement_deg:.1f} deg"))
    return out


def check_link(residuals: np.ndarray) -> Check:
    med = float(np.nanmedian(residuals)) if np.any(np.isfinite(residuals)) else np.nan
    return (bool(np.isfinite(med) and med <= LINK_RESIDUAL_MAX),
            f"median joint-constraint mismatch {med:.2f} m/s^2")


def check_reference(spread_deg: float, has_reference: bool) -> Check:
    if not has_reference:
        return (False, "no goniometer reference: angles are RELATIVE to the first still pose, not anatomical")
    return (spread_deg <= REF_SPREAD_MAX_DEG,
            f"joint moved {spread_deg:.1f} deg during the goniometer reference window")


def check_sign(source: str, confidence: float) -> Check:
    if source in ("flexion_check", "setup"):
        return (True, f"flexion direction from {source}")
    return (confidence >= SIGN_CONFIDENCE_MIN,
            f"flexion direction inferred from movement (confidence {confidence:.2f})"
            + ("" if confidence >= SIGN_CONFIDENCE_MIN else ": add a 'flexion check' to the protocol"))


def still_fraction(gyr1, gyr2, valid, threshold: float = 0.1) -> float:
    """Fraction of time both segments are nearly still (relative heading coasts on the gyros)."""
    m = (np.linalg.norm(gyr1, axis=1) < threshold) & (np.linalg.norm(gyr2, axis=1) < threshold)
    v = np.asarray(valid, bool)
    return float(np.mean(m[v])) if v.any() else 0.0
