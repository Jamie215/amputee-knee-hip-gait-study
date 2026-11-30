"""Save / load recordings: one folder per recording, grouped into sessions.

    <session_dir>/
        session.json                  visit-level metadata, list of recordings
        <recording_name>/
            meta.json                 setup, fs, events (incl. goniometer refs), notes
            imu.csv                   wide table: t, seq, <seg>_ax..az, _gx..gz, _qw..qz, _valid, _tlocal

CSV keeps the files readable in Excel and diff-able; units are SI (m/s^2, rad/s, s).
Recordings and patient data are never committed (data/ is git-ignored).
"""
from __future__ import annotations

import json
from datetime import datetime
from pathlib import Path
from typing import Dict, List, Union

import numpy as np
import pandas as pd

from ..model.recording import Event, NodeData, Recording

AX = ("ax", "ay", "az")
GX = ("gx", "gy", "gz")
QX = ("qw", "qx", "qy", "qz")


def recording_to_frame(rec: Recording) -> pd.DataFrame:
    cols: Dict[str, np.ndarray] = {"t": rec.t}
    if rec.seq is not None:
        cols["seq"] = rec.seq
    for seg, nd in rec.nodes.items():
        for i, c in enumerate(AX):
            cols[f"{seg}_{c}"] = nd.acc[:, i]
        if nd.gyr is not None:
            for i, c in enumerate(GX):
                cols[f"{seg}_{c}"] = nd.gyr[:, i]
        if nd.quat is not None:
            for i, c in enumerate(QX):
                cols[f"{seg}_{c}"] = nd.quat[:, i]
        cols[f"{seg}_valid"] = nd.valid.astype(int)
        if nd.t_local is not None:
            cols[f"{seg}_tlocal"] = nd.t_local
    return pd.DataFrame(cols)


def frame_to_nodes(df: pd.DataFrame, segments: List[str]) -> Dict[str, NodeData]:
    nodes = {}
    for seg in segments:
        acc = df[[f"{seg}_{c}" for c in AX]].to_numpy(float)
        gcols = [f"{seg}_{c}" for c in GX]
        qcols = [f"{seg}_{c}" for c in QX]
        gyr = df[gcols].to_numpy(float) if all(c in df for c in gcols) else None
        quat = df[qcols].to_numpy(float) if all(c in df for c in qcols) else None
        valid = df[f"{seg}_valid"].to_numpy().astype(bool) if f"{seg}_valid" in df else None
        tl = df[f"{seg}_tlocal"].to_numpy(float) if f"{seg}_tlocal" in df else None
        nodes[seg] = NodeData(acc, gyr, quat, valid, tl)
    return nodes


def save_recording(rec: Recording, folder: Union[str, Path]) -> Path:
    folder = Path(folder)
    folder.mkdir(parents=True, exist_ok=True)
    recording_to_frame(rec).to_csv(folder / "imu.csv", index=False, float_format="%.6g")
    meta = dict(rec.meta)
    meta.update({
        "fs": rec.fs,
        "segments": list(rec.nodes),
        "events": [vars(e) for e in rec.events],
        "saved": datetime.now().isoformat(timespec="seconds"),
        "format": "gaitimu-recording-1",
    })
    with open(folder / "meta.json", "w") as f:
        json.dump(meta, f, indent=2, default=_json_default)
    return folder


def load_recording(folder: Union[str, Path]) -> Recording:
    folder = Path(folder)
    with open(folder / "meta.json") as f:
        meta = json.load(f)
    df = pd.read_csv(folder / "imu.csv")
    nodes = frame_to_nodes(df, meta["segments"])
    events = [Event(**e) for e in meta.pop("events", [])]
    fs = float(meta.pop("fs"))
    meta.pop("segments", None)
    seq = df["seq"].to_numpy() if "seq" in df else None
    return Recording(t=df["t"].to_numpy(float), nodes=nodes, fs=fs, seq=seq, events=events, meta=meta)


def save_session(session_dir: Union[str, Path], info: Dict, recordings: Dict[str, Recording]) -> Path:
    """Write a visit: session.json + one folder per recording (keys = folder names)."""
    session_dir = Path(session_dir)
    session_dir.mkdir(parents=True, exist_ok=True)
    for name, rec in recordings.items():
        save_recording(rec, session_dir / name)
    doc = dict(info)
    doc["recordings"] = sorted(set(doc.get("recordings", [])) | set(recordings))
    with open(session_dir / "session.json", "w") as f:
        json.dump(doc, f, indent=2, default=_json_default)
    return session_dir


def _json_default(o):
    if isinstance(o, (np.integer,)):
        return int(o)
    if isinstance(o, (np.floating,)):
        return float(o)
    if isinstance(o, np.ndarray):
        return o.tolist()
    return str(o)
