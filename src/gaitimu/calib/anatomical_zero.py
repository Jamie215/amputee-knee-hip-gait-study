"""Anatomical zero from the clinician's goniometer reading.

No IMU algorithm can know where "anatomically straight" is: the sensors only see how
the BOARDS are oriented, not the bones. So the clinician holds the joint still in a
reference pose (any comfortable pose; a patient with a contracture does not need to
straighten), measures it with a goniometer, and enters that value. The relative
sensor orientation during that still window becomes the anchor:

    anatomical angle(t) = goniometer reading + rotation since the reference pose
"""
from __future__ import annotations

from dataclasses import dataclass
from typing import Dict, Optional

import numpy as np

from ..model.recording import Event, Recording
from ..quat import average_quaternion, q_canonical


@dataclass
class ZeroReference:
    q_ref: np.ndarray        # mean relative orientation (sensor 2 in sensor-1 frame) in the reference pose
    gonio_deg: float         # clinician's reading in that pose
    t_start: float
    t_end: float
    spread_deg: float        # how still the joint was during the window (max deviation)


def reference_event(rec: Recording, joint: str) -> Optional[Event]:
    for e in rec.events_of("reference"):
        if joint in e.data:
            return e
    return None


def zero_from_window(q_rel: np.ndarray, t: np.ndarray, event: Event, joint: str,
                     valid=None) -> ZeroReference:
    m = (t >= event.t_start) & (t <= event.t_end)
    if valid is not None:
        m &= np.asarray(valid, bool)
    if m.sum() < 5:
        raise ValueError(f"reference window for {joint} has too few valid samples")
    qs = q_canonical(q_rel[m])
    q_ref = average_quaternion(qs)
    dots = np.abs(qs @ q_ref)
    spread = float(np.rad2deg(2 * np.arccos(np.clip(dots.min(), -1, 1))))
    return ZeroReference(q_ref, float(event.data[joint]), event.t_start, event.t_end, spread)


def zeros_for_recording(rec: Recording, q_rel_by_joint: Dict[str, np.ndarray]) -> Dict[str, ZeroReference]:
    out = {}
    for joint, q_rel in q_rel_by_joint.items():
        e = reference_event(rec, joint)
        if e is not None:
            out[joint] = zero_from_window(q_rel, rec.t, e, joint)
    return out
