"""Read CSVs written by the old DualIMU_Goniometer GUI/collector (knee_*.csv).

Those files hold each board's Mahony quaternion and (newer files) raw accelerometer,
but no gyro, so only the legacy gravity-inclination method can re-process them.
Columns used (GUI format): t_session_s, thigh_qw..qz, shank_qw..qz,
optional thigh_ax..az / shank_ax..az (g), status/phase, knee_angle_deg.
"""
from __future__ import annotations

from pathlib import Path
from typing import Union

import numpy as np
import pandas as pd

from .. import GRAVITY
from ..model.recording import Event, NodeData, Recording


def load_legacy_csv(path: Union[str, Path], fs: float = 50.0) -> Recording:
    df = pd.read_csv(path)
    if "t_thigh_us" in df:
        df = df.drop_duplicates("t_thigh_us")  # v1 GUI wrote ~20% duplicate rows
    t = df["t_session_s"].to_numpy(float)
    nodes = {}
    for seg in ("thigh", "shank"):
        q = df[[f"{seg}_q{c}" for c in "wxyz"]].to_numpy(float)
        acols = [f"{seg}_a{c}" for c in "xyz"]
        if all(c in df for c in acols):
            acc = df[acols].to_numpy(float) * GRAVITY
        else:  # no raw accel logged: use the gravity implied by the quaternion
            from ..quat import gravity_in_board
            acc = gravity_in_board(q) * GRAVITY
        valid = np.isfinite(q).all(1) & (np.abs(q).sum(1) > 0)
        if "status" in df and seg == "shank":
            valid &= df["status"].astype(str).str.lower().eq("valid").to_numpy() | ~df["status"].notna().to_numpy()
        nodes[seg] = NodeData(acc=acc, quat=np.nan_to_num(q), valid=valid)
    events = []
    if "phase" in df:
        for ph, kind in (("zeroing", "reference"), ("sweep", "calibration")):
            m = df["phase"].eq(ph).to_numpy()
            if m.any():
                events.append(Event(ph, kind, float(t[m].min()), float(t[m].max()),
                                    {"knee": 0.0} if kind == "reference" else {}))
    meta = {"hardware": "legacy_dual", "line_format": "legacy_csv", "source": str(path)}
    if "knee_angle_deg" in df:
        meta["logged_knee_angle_deg"] = df["knee_angle_deg"].to_numpy(float).tolist()
    return Recording(t=t, nodes=nodes, fs=fs, events=events, meta=meta)
