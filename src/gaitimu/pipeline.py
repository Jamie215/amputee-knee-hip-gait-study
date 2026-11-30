"""End-to-end processing: Recording + Setup -> anatomical joint angles + quality report.

For every joint in the setup:
  1. remove residual gyro bias (first 'still' event)
  2. lever arms (joint centre in each sensor frame) from movement      -> calib/lever_arms
  3. relative orientation with the joint-constraint filter              -> estimation/relative
  4. joint axis: hinge = Seel gyro fit (checked against the relative rotation);
     ball = dominant axis of relative rotation during activity
  5. anatomical zero from the goniometer 'reference' event              -> calib/anatomical_zero
  6. angles (+ a legacy gravity-inclination cross-check for hinges)
plus pelvic tilt against gravity when a pelvis segment exists (spec F4).

Recordings without gyro (v1 'D' lines, old CSVs) can only use the legacy method.
"""
from __future__ import annotations

from dataclasses import dataclass, field
from typing import Dict, List, Optional

import numpy as np
import pandas as pd

from .calib import quality as Q
from .calib.anatomical_zero import ZeroReference, reference_event, zero_from_window
from .calib.gyro_bias import remove_bias
from .calib.hinge_axis import axis_from_relative_rotation, estimate_hinge_axis, match_signs
from .calib.lever_arms import estimate_lever_arms, shift_to_axis
from .estimation.inclination import legacy_knee_angle
from .estimation.joint_angles import ball_angles, hinge_angle
from .estimation.orientation import tilt_about_axis, vqf_orientation
from .estimation.relative import estimate_relative
from .model.recording import Recording
from .model.setup import Joint, Setup
from .quat import gravity_in_board


@dataclass
class JointResult:
    joint: str
    type: str
    lever_arms: Dict[str, list] = field(default_factory=dict)
    axis: Dict[str, list] = field(default_factory=dict)
    zero: Optional[dict] = None
    sign: float = 1.0
    checks: List[tuple] = field(default_factory=list)

    @property
    def ok(self) -> bool:
        return all(c[0] for c in self.checks)


@dataclass
class ProcessResult:
    angles: pd.DataFrame
    joints: Dict[str, JointResult]
    bias: Dict[str, list]
    notes: List[str]

    def report(self) -> str:
        lines = []
        for n in self.notes:
            lines.append(f"NOTE: {n}")
        for j in self.joints.values():
            lines.append(f"[{'OK ' if j.ok else 'CHECK'}] joint {j.joint} ({j.type})")
            for ok, msg in j.checks:
                lines.append(f"    {'ok ' if ok else '!! '} {msg}")
        return "\n".join(lines)

    def to_dict(self) -> dict:
        return {"notes": self.notes, "bias_rad_s": self.bias,
                "joints": {k: {**vars(v), "ok": v.ok} for k, v in self.joints.items()}}


def _event_mask(rec: Recording, kind: str) -> np.ndarray:
    m = np.zeros(len(rec), bool)
    for e in rec.events_of(kind):
        m |= rec.window(e.t_start, e.t_end)
    return m


def _flexion_check_mask(rec: Recording, joint: str) -> Optional[np.ndarray]:
    m = np.zeros(len(rec), bool)
    for e in rec.events_of("flexion_check"):
        if not e.data or joint in e.data:
            m |= rec.window(e.t_start, e.t_end)
    return m if m.any() else None


def _default_reference(rec: Recording, valid) -> Optional[tuple]:
    """No goniometer reference: use the first still window (or the first second)."""
    evs = rec.events_of("still")
    if evs:
        return evs[0].t_start, evs[0].t_end
    v = np.flatnonzero(valid)
    return (rec.t[v[0]], rec.t[v[0]] + 1.0) if len(v) else None


def process(rec: Recording, setup: Setup, two_pass: bool = True, link_sigma: float = 0.3,
            legacy_crosscheck: bool = True) -> ProcessResult:
    notes: List[str] = []
    cols: Dict[str, np.ndarray] = {"t": rec.t}
    has_gyro = all(nd.gyr is not None for nd in rec.nodes.values())
    activity = _event_mask(rec, "activity")
    calibration = _event_mask(rec, "calibration")
    joints: Dict[str, JointResult] = {}

    if not has_gyro:
        notes.append("no gyroscope data (v1 firmware / old CSV): legacy gravity method only")
        return _legacy_only(rec, setup, notes)

    bias = remove_bias(rec)
    for seg, b in bias.items():
        if not b.accepted:
            notes.append(f"{seg}: still window not still enough, residual gyro bias not removed")

    q_world_by_seg: Dict[str, np.ndarray] = {}
    for j in setup.joints:
        if j.parent not in rec.nodes or j.child not in rec.nodes:
            notes.append(f"joint {j.name}: missing data for {j.parent} or {j.child}")
            continue
        jr, out = _process_joint(rec, j, activity, calibration, two_pass, link_sigma, legacy_crosscheck)
        joints[j.name] = jr
        cols.update(out)

    # pelvic tilt against gravity (F4), sign: anterior tilt positive (pelvis rotating the
    # same way that increases hip flexion when the thigh stays put)
    pelvis = [s.name for s in setup.segments if "pelvis" in s.name.lower()]
    hips = [j for j in setup.joints if j.type == "ball" and pelvis and j.parent == pelvis[0] and j.name in joints]
    if pelvis and hips:
        p = rec.nodes[pelvis[0]]
        qw = vqf_orientation(p.gyr, p.acc, rec.fs)
        q_world_by_seg[pelvis[0]] = qw
        jr = joints[hips[0].name]
        e1 = np.array(jr.axis["e1"])
        ref = jr.zero
        m = rec.window(ref["t_start"], ref["t_end"]) if ref else rec.window(rec.t[0], rec.t[0] + 1)
        cols["pelvis_tilt_change_deg"] = -tilt_about_axis(qw, e1, m)   # e1 is already flexion-signed
        notes.append("pelvis_tilt_change_deg: sagittal pelvic tilt relative to the reference pose (anterior +)")

    return ProcessResult(pd.DataFrame(cols), joints, {k: v.bias.tolist() for k, v in bias.items()}, notes)


def _process_joint(rec: Recording, j: Joint, activity, calibration, two_pass, link_sigma, legacy_crosscheck):
    a, b = rec.nodes[j.parent], rec.nodes[j.child]
    valid = a.valid & b.valid
    jr = JointResult(j.name, j.type)
    out: Dict[str, np.ndarray] = {}

    lev = estimate_lever_arms(a.acc, a.gyr, b.acc, b.gyr, rec.fs, valid)
    rel = estimate_relative(a.acc, a.gyr, b.acc, b.gyr, rec.fs, lev.o1, lev.o2, valid,
                            two_pass=two_pass, link_sigma=link_sigma)
    q_rel = rel.q_rel
    jr.checks.append(Q.check_link(rel.link_residual))
    sf = Q.still_fraction(a.gyr, b.gyr, valid)
    jr.checks.append((sf < 0.6, f"segments still {sf * 100:.0f}% of the time"
                      + ("" if sf < 0.6 else " (relative heading coasts on the gyros when still)")))

    ev = reference_event(rec, j.name)
    if ev is not None:
        zero: ZeroReference = zero_from_window(q_rel, rec.t, ev, j.name, valid)
        jr.checks.append(Q.check_reference(zero.spread_deg, True))
    else:
        win = _default_reference(rec, valid)
        from .model.recording import Event
        zero = zero_from_window(q_rel, rec.t, Event("auto", "reference", win[0], win[1], {j.name: 0.0}), j.name, valid)
        jr.checks.append(Q.check_reference(zero.spread_deg, False))
    jr.zero = {"gonio_deg": zero.gonio_deg, "t_start": zero.t_start, "t_end": zero.t_end,
               "spread_deg": zero.spread_deg, "anatomical": ev is not None}
    check = _flexion_check_mask(rec, j.name)
    act = activity if activity.any() else None
    sign = 1.0 if j.flexion_positive else -1.0

    if j.type == "hinge":
        cmask = calibration & valid if (calibration & valid).sum() > 100 else valid
        ax = estimate_hinge_axis(a.gyr, b.gyr, cmask)
        j1, j2 = match_signs(ax.j1, ax.j2, q_rel, valid)
        try:
            j_rel = axis_from_relative_rotation(q_rel, rec.fs, valid)
            agree = float(np.degrees(np.arccos(min(1.0, abs(float(j_rel @ j1))))))
        except ValueError:
            agree = None
        jr.checks += Q.check_axis(ax.residual_rms, ax.excitation, agree)
        o1, o2 = shift_to_axis(lev.o1, lev.o2, j1, j2)
        ang = hinge_angle(q_rel, j1, zero.q_ref, zero.gonio_deg, act, check)
        if ang.sign < 0:
            j1, j2 = -j1, -j2
        out[f"{j.name}_flex_deg"] = sign * (ang.flex_deg - zero.gonio_deg) + zero.gonio_deg
        jr.axis = {"j1": j1.tolist(), "j2": j2.tolist(), "residual_rad_s": ax.residual_rms,
                   "excitation_rad_s": ax.excitation, "agreement_deg": agree}
        if legacy_crosscheck:
            try:
                ga = gravity_in_board(vqf_orientation(a.gyr, a.acc, rec.fs))
                gb = gravity_in_board(vqf_orientation(b.gyr, b.acc, rec.fs))
                zm = rec.window(zero.t_start, zero.t_end)
                sw = calibration if calibration.any() else valid
                leg = legacy_knee_angle(ga, gb, zm, sw)
                # align the legacy sign/offset to ours for comparison (it has no anatomical zero)
                s = np.sign(np.nansum(leg * (out[f"{j.name}_flex_deg"] - zero.gonio_deg))) or 1.0
                out[f"{j.name}_legacy_deg"] = s * leg + zero.gonio_deg
            except Exception as exc:  # cross-check must never break processing
                jr.checks.append((True, f"legacy cross-check skipped: {exc}"))
    else:
        o1, o2 = lev.o1, lev.o2
        amask = activity & valid if (activity & valid).sum() > 100 else valid
        e1 = axis_from_relative_rotation(q_rel, rec.fs, amask)
        up = a.acc[rec.window(zero.t_start, zero.t_end) & valid].mean(axis=0)
        up = up / np.linalg.norm(up)
        ang = ball_angles(q_rel, e1, up, zero.q_ref, zero.gonio_deg, act, check)
        out[f"{j.name}_flex_deg"] = sign * (ang.flex_deg - zero.gonio_deg) + zero.gonio_deg
        out[f"{j.name}_abd_deg_experimental"] = ang.abd_deg
        out[f"{j.name}_rot_deg_experimental"] = ang.rot_deg
        jr.axis = {"e1": (ang.sign * e1).tolist(), "up_ref": up.tolist()}
    jr.sign = ang.sign
    jr.checks.append(Q.check_sign(ang.sign_source, ang.sign_confidence))
    jr.checks += Q.check_lever_arms(o1, o2)
    jr.lever_arms = {"o1_m": np.asarray(o1).tolist(), "o2_m": np.asarray(o2).tolist(),
                     "fit_residual_m_s2": lev.residual_rms}
    out[f"{j.name}_sigma_deg"] = rel.rel_sigma_deg
    out[f"{j.name}_valid"] = valid.astype(int)
    return jr, out


def _legacy_only(rec: Recording, setup: Setup, notes: List[str]) -> ProcessResult:
    cols: Dict[str, np.ndarray] = {"t": rec.t}
    joints = {}
    zero_m = _event_mask(rec, "reference")
    sweep_m = _event_mask(rec, "calibration")
    for j in setup.joints:
        if j.type != "hinge":
            notes.append(f"{j.name}: legacy method cannot measure a {j.type} joint")
            continue
        a, b = rec.nodes[j.parent], rec.nodes[j.child]
        if a.quat is None or b.quat is None:
            notes.append(f"{j.name}: no orientation data")
            continue
        if not zero_m.any() or not sweep_m.any():
            notes.append(f"{j.name}: needs zeroing and sweep windows")
            continue
        ga, gb = gravity_in_board(a.quat), gravity_in_board(b.quat)
        cols[f"{j.name}_legacy_deg"] = legacy_knee_angle(ga, gb, zero_m, sweep_m)
        cols[f"{j.name}_valid"] = (a.valid & b.valid).astype(int)
        joints[j.name] = JointResult(j.name, j.type, checks=[
            (False, "legacy method: 0 deg = zeroing pose (not anatomical); vertical-plane assumption")])
    return ProcessResult(pd.DataFrame(cols), joints, {}, notes)
