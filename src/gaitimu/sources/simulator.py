"""Synthetic leg: known joint angles in, realistic IMU signals out.

Every algorithm in gaitimu is tested against this simulator because it gives exact
ground truth (joint angles, sensor mountings, lever arms, axes) that real recordings
never have.

Model
-----
* Segments form a tree defined by the Setup (root = the segment that is never a child,
  e.g. the pelvis, or the thigh in a 2-node knee setup).
* Segment frame: x anterior, y left, z up along the segment (distal -> proximal).
* Knee (hinge):  R_child = R_parent · Ry(+flex)              (flexion swings the foot back)
* Hip (ball):    R_child = R_parent · Ry(-flex) · Rx(abd) · Rz(rot)
* Each sensor sits on the LATERAL side of its segment with a RANDOM orientation
  (free placement) and a known position.
* Signals are computed at 1 kHz from the exact kinematics, then sampled at fs:
    gyro  = angular velocity in the sensor frame (+ residual bias + noise)
    accel = R_ws^T (a_world - g_world)  (specific force; reads +9.81 "up" at rest)
* Optional per-node sampling offset reproduces unsynchronised boards.

Default protocol: still standing (bias + goniometer reference) -> ~20 s free leg
circling (calibration) -> still -> walking with 180° turns -> still.
"""
from __future__ import annotations

from dataclasses import dataclass, field
from typing import Dict, Optional, Tuple

import numpy as np

from .. import GRAVITY
from ..model.recording import Event, NodeData, Recording
from ..model.setup import Setup
from ..quat import q_conj, q_from_axis_angle, q_log, q_mul, q_normalize, q_rotate

EY = np.array([0.0, 1.0, 0.0])
EX = np.array([1.0, 0.0, 0.0])
EZ = np.array([0.0, 0.0, 1.0])
G_WORLD = np.array([0.0, 0.0, -GRAVITY])

SEGMENT_LENGTH = {"pelvis": 0.20, "thigh": 0.42, "socket": 0.30, "shank": 0.40, "pylon": 0.40}


def _seg_class(name: str, kind: str) -> str:
    n = name.lower()
    for k in ("pelvis", "socket", "pylon", "thigh", "shank"):
        if k in n or kind == k:
            return k
    return "thigh"


def _side(name: str) -> float:
    """+1 for a left-side segment, -1 for right (default right)."""
    n = name.lower()
    return 1.0 if (n.endswith("_l") or "left" in n) else -1.0


def _smooth_window(t, t0, t1, ramp=1.0):
    """1 inside [t0, t1] with raised-cosine ramps of `ramp` s at each end, 0 outside."""
    w = np.zeros_like(t)
    up = (t >= t0) & (t < t0 + ramp)
    w[up] = 0.5 - 0.5 * np.cos(np.pi * (t[up] - t0) / ramp)
    w[(t >= t0 + ramp) & (t <= t1 - ramp)] = 1.0
    dn = (t > t1 - ramp) & (t <= t1)
    w[dn] = 0.5 + 0.5 * np.cos(np.pi * (t[dn] - (t1 - ramp)) / ramp)
    return w


@dataclass
class Protocol:
    still_s: float = 5.0          # standing still: gyro bias + goniometer reference
    calib_s: float = 20.0         # free leg circling
    gap_s: float = 3.0            # still between calibration and activity
    walk_s: float = 60.0          # walking with turns
    end_still_s: float = 3.0
    stand_knee_deg: float = 4.0   # standing pose (e.g. a small flexion contracture)
    stand_hip_deg: float = 3.0
    turn_every_s: float = 10.0
    stride_hz: float = 0.9
    walk_speed: float = 1.1       # m/s
    body_roll_deg: float = 0.0    # 90 = lying on the side (knee axis vertical): breaks the legacy method

    @property
    def total(self) -> float:
        return self.still_s + self.calib_s + self.gap_s + self.walk_s + self.end_still_s


@dataclass
class Truth:
    t: np.ndarray
    joint_angles_deg: Dict[str, Dict[str, np.ndarray]]   # joint -> {flex, abd, rot}
    q_world_segment: Dict[str, np.ndarray]
    q_segment_sensor: Dict[str, np.ndarray]               # mounting rotation per segment
    sensor_pos_segment: Dict[str, np.ndarray]             # sensor position in segment frame
    lever_arms: Dict[str, Tuple[np.ndarray, np.ndarray]]  # joint -> (o_parent, o_child): joint centre -> sensor, in each SENSOR frame
    hinge_axes: Dict[str, Tuple[np.ndarray, np.ndarray]]  # joint -> (j_parent, j_child) in sensor frames (flexion-positive)
    pelvis_tilt_deg: Optional[np.ndarray] = None
    gyro_bias: Dict[str, np.ndarray] = field(default_factory=dict)


@dataclass
class SimConfig:
    fs: float = 100.0
    fs_internal: float = 1000.0
    gyro_noise: float = 0.003      # rad/s, white
    acc_noise: float = 0.03        # m/s^2, white
    gyro_bias: float = 0.002       # rad/s, residual bias magnitude per axis (after start-up calibration)
    acc_bias: float = 0.02         # m/s^2
    sample_offset_s: Dict[str, float] = field(default_factory=dict)  # per segment sampling delay
    random_mounting: bool = True
    gonio_error_deg: float = 0.0   # error of the simulated clinician reading
    seed: int = 1


def _joint_profiles(t, proto: Protocol, joint_type: str, rng) -> Dict[str, np.ndarray]:
    """Anatomical joint angles (deg) over the protocol."""
    t0c = proto.still_s
    t1c = t0c + proto.calib_s
    t0w = t1c + proto.gap_s
    t1w = t0w + proto.walk_s
    wc = _smooth_window(t, t0c, t1c, 1.5)
    ww = _smooth_window(t, t0w, t1w, 1.5)
    ph = rng.uniform(0, 2 * np.pi, 6)
    if joint_type == "hinge":
        base = proto.stand_knee_deg
        # calibration: bending with varying amplitude and rate
        calib = 35 * (1 - np.cos(2 * np.pi * 0.35 * (t - t0c))) * (0.6 + 0.4 * np.sin(2 * np.pi * 0.07 * t + ph[0]))
        # walking: stance bump + swing peak (~60 deg) per stride
        s = 2 * np.pi * proto.stride_hz * (t - t0w)
        walk = 15 * np.maximum(np.sin(s), 0) ** 2 + 55 * np.maximum(np.sin(s - 2.6), 0) ** 3
        flex = base + wc * calib + ww * walk
        return {"flex": flex, "abd": 0 * t, "rot": 0 * t}
    base = proto.stand_hip_deg
    calib_f = 30 * np.sin(2 * np.pi * 0.25 * (t - t0c) + ph[1]) + 10 * np.sin(2 * np.pi * 0.11 * t + ph[2])
    calib_a = 15 * np.sin(2 * np.pi * 0.25 * (t - t0c) + ph[1] + np.pi / 2)
    calib_r = 10 * np.sin(2 * np.pi * 0.17 * (t - t0c) + ph[3])
    s = 2 * np.pi * proto.stride_hz * (t - t0w)
    flex = base + wc * calib_f + ww * (10 + 22 * np.sin(s + 0.4))
    abd = wc * calib_a + ww * (4 * np.sin(2 * s + ph[4]))
    rot = wc * calib_r + ww * (5 * np.sin(s + ph[5]))
    return {"flex": flex, "abd": abd, "rot": rot}


def _root_motion(t, proto: Protocol, rng):
    """Root (pelvis) orientation and position in the world."""
    t0w = proto.still_s + proto.calib_s + proto.gap_s
    t1w = t0w + proto.walk_s
    ww = _smooth_window(t, t0w, t1w, 1.5)
    # heading: a smooth 180-degree turn every turn_every_s while walking
    k = np.floor(np.clip(t - t0w, 0, None) / proto.turn_every_s)
    frac = np.clip((t - t0w) / proto.turn_every_s - k, 0, 1)
    turn_progress = np.clip((frac - 0.8) / 0.2, 0, 1)  # last 20 % of each block is the turn
    yaw = np.pi * (k + 0.5 - 0.5 * np.cos(np.pi * turn_progress)) * (t > t0w) * (t < t1w)
    yaw = np.where(t >= t1w, yaw[np.searchsorted(t, t1w) - 1], yaw)
    s = 2 * np.pi * proto.stride_hz * (t - t0w)
    tilt = np.deg2rad(2 * ww * np.sin(2 * s) + 1.0)          # pelvic tilt about y
    obliq = np.deg2rad(3 * ww * np.sin(s))                     # about x
    q = q_mul(q_from_axis_angle(EZ, yaw), q_mul(q_from_axis_angle(EY, tilt), q_from_axis_angle(EX, obliq)))
    if proto.body_roll_deg:
        q = q_mul(q_from_axis_angle(EX, np.deg2rad(proto.body_roll_deg)), q)
    # position: forward along heading, slowed during turns; vertical bob
    speed = proto.walk_speed * ww * (1 - 0.8 * np.sin(np.pi * turn_progress))
    dt = t[1] - t[0]
    vx = speed * np.cos(yaw)
    vy = speed * np.sin(yaw)
    pos = np.stack([np.cumsum(vx) * dt, np.cumsum(vy) * dt, 0.95 + 0.02 * ww * np.sin(2 * s)], -1)
    sway = 0.01 * np.sin(2 * np.pi * 0.3 * t + rng.uniform(0, 6))  # small standing sway
    pos[:, 1] += sway
    return q, pos, np.rad2deg(tilt)


def _random_rotation(rng):
    q = rng.normal(size=4)
    return q / np.linalg.norm(q)


def simulate(setup: Setup, proto: Optional[Protocol] = None, cfg: Optional[SimConfig] = None) -> Tuple[Recording, Truth]:
    proto = proto or Protocol()
    cfg = cfg or SimConfig(fs=setup.sample_rate_hz)
    rng = np.random.default_rng(cfg.seed)
    dt = 1.0 / cfg.fs_internal
    t = np.arange(0, proto.total, dt)
    n = len(t)

    children = {j.child: j for j in setup.joints}
    roots = [s.name for s in setup.segments if s.name not in children]
    if len(roots) != 1:
        raise ValueError(f"setup must form a single tree, roots found: {roots}")
    root = roots[0]
    segs = {s.name: s for s in setup.segments}
    cls = {name: _seg_class(name, s.kind) for name, s in segs.items()}

    q_root, p_root, tilt = _root_motion(t, proto, rng)
    if cls[root] != "pelvis":
        # a thigh root (2-node knee): hang it from a hip that flexes like a hip
        hip = _joint_profiles(t, proto, "ball", rng)
        q_root = q_mul(q_root, q_mul(q_from_axis_angle(EY, -np.deg2rad(hip["flex"])),
                                     q_from_axis_angle(EX, np.deg2rad(hip["abd"]))))

    q_ws: Dict[str, np.ndarray] = {root: q_root}
    p_origin: Dict[str, np.ndarray] = {root: p_root}   # segment frame origin = its proximal joint
    angles: Dict[str, Dict[str, np.ndarray]] = {}
    joint_pos_parent: Dict[str, np.ndarray] = {}

    order = [root]
    while len(order) < len(segs):
        for j in setup.joints:
            if j.parent in order and j.child not in order:
                order.append(j.child)
    for child in order[1:]:
        j = children[child]
        prof = _joint_profiles(t, proto, j.type, rng)
        angles[j.name] = prof
        if j.type == "hinge":
            q_rel = q_from_axis_angle(EY, np.deg2rad(prof["flex"]))
            jp = np.array([0.0, 0.0, -SEGMENT_LENGTH[cls[j.parent]]])
        else:
            q_rel = q_mul(q_from_axis_angle(EY, -np.deg2rad(prof["flex"])),
                          q_mul(q_from_axis_angle(EX, np.deg2rad(prof["abd"])),
                                q_from_axis_angle(EZ, np.deg2rad(prof["rot"]))))
            jp = np.array([0.0, 0.09 * _side(child), -0.08]) if cls[j.parent] == "pelvis" else \
                np.array([0.0, 0.0, -SEGMENT_LENGTH[cls[j.parent]]])
        joint_pos_parent[j.name] = jp
        q_ws[child] = q_normalize(q_mul(q_ws[j.parent], q_rel))
        p_origin[child] = p_origin[j.parent] + q_rotate(q_ws[j.parent], jp)

    # sensor mounting (lateral side, free orientation)
    q_mount, s_pos = {}, {}
    for name in order:
        c = cls[name]
        if c == "pelvis":
            s_pos[name] = np.array([-0.10, 0.0, -0.02])           # sacrum
        else:
            L = SEGMENT_LENGTH[c]
            frac = 0.5 if c in ("thigh", "socket") else 0.35
            s_pos[name] = np.array([0.01, 0.06 * _side(name), -frac * L])
        q_mount[name] = _random_rotation(rng) if cfg.random_mounting else np.array([1.0, 0, 0, 0])

    # exact sensor kinematics at 1 kHz
    step = int(round(cfg.fs_internal / cfg.fs))
    nodes, truth_bias = {}, {}
    idx0 = np.arange(0, n - 2 * step - 1, step)
    t_out = t[idx0]
    for name in order:
        qs = q_normalize(q_mul(q_ws[name], q_mount[name]))           # world <- sensor
        ps = p_origin[name] + q_rotate(q_ws[name], s_pos[name])
        acc_w = np.gradient(np.gradient(ps, dt, axis=0), dt, axis=0)
        f_w = acc_w - G_WORLD
        f_s = q_rotate(q_conj(qs), f_w)
        dq = q_mul(q_conj(qs[:-2]), qs[2:])
        w = np.vstack([np.zeros(3), q_log(dq) / (2 * dt), np.zeros(3)])
        w[0], w[-1] = w[1], w[-2]
        off = int(round(cfg.sample_offset_s.get(name, 0.0) * cfg.fs_internal))
        idx = np.clip(idx0 + off, 0, n - 1)
        bias_g = rng.uniform(-1, 1, 3) * cfg.gyro_bias
        bias_a = rng.uniform(-1, 1, 3) * cfg.acc_bias
        truth_bias[name] = bias_g
        gyr = w[idx] + bias_g + rng.normal(0, cfg.gyro_noise, (len(idx), 3))
        acc = f_s[idx] + bias_a + rng.normal(0, cfg.acc_noise, (len(idx), 3))
        nodes[name] = NodeData(acc=acc, gyr=gyr, valid=np.ones(len(idx), bool),
                               t_local=t[idx])

    # ground truth on the output time base
    lever, axes = {}, {}
    for j in setup.joints:
        jp = joint_pos_parent[j.name]
        o_par = q_rotate(q_conj(q_mount[j.parent]), s_pos[j.parent] - jp)
        o_chi = q_rotate(q_conj(q_mount[j.child]), s_pos[j.child])
        lever[j.name] = (o_par, o_chi)
        sign = 1.0 if j.type == "hinge" else -1.0   # axis about which flexion is positive
        axes[j.name] = (q_rotate(q_conj(q_mount[j.parent]), sign * EY),
                        q_rotate(q_conj(q_mount[j.child]), sign * EY))

    ja = {k: {c: v[idx0] for c, v in d.items()} for k, d in angles.items()}
    proto_events = [
        Event("still_start", "still", 0.0, proto.still_s - 0.5),
        Event("reference", "reference", 1.0, proto.still_s - 1.0,
              {j.name: float(ja[j.name]["flex"][0] + rng.normal(0, cfg.gonio_error_deg) if cfg.gonio_error_deg else ja[j.name]["flex"][0])
               for j in setup.joints}),
        Event("calibration", "calibration", proto.still_s, proto.still_s + proto.calib_s),
        Event("walking", "activity", proto.still_s + proto.calib_s + proto.gap_s,
              proto.still_s + proto.calib_s + proto.gap_s + proto.walk_s),
    ]
    rec = Recording(t=t_out - t_out[0], nodes=nodes, fs=cfg.fs,
                    seq=np.arange(len(t_out)) % 65536, events=proto_events,
                    meta={"hardware": "simulated", "setup": setup.to_dict(), "seed": cfg.seed})
    truth = Truth(t=t_out - t_out[0], joint_angles_deg=ja,
                  q_world_segment={k: v[idx0] for k, v in q_ws.items()},
                  q_segment_sensor=q_mount, sensor_pos_segment=s_pos, lever_arms=lever,
                  hinge_axes=axes, pelvis_tilt_deg=tilt[idx0] if cls[root] == "pelvis" else None,
                  gyro_bias=truth_bias)
    return rec, truth
