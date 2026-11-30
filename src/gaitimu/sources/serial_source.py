"""FUTURE N-port hub over USB serial (binary frames, io/protocol.py).

The hub firmware does not exist yet (see docs/hardware.md). This module already turns
a byte stream into a Recording so it can be tested against encoded frames today.
"""
from __future__ import annotations

from typing import Iterable, List

import numpy as np

from .. import GRAVITY
from ..io.protocol import Frame, FrameDecoder
from ..io.timealign import unwrap_clock
from ..model.recording import NodeData, Recording
from ..model.setup import Setup


def frames_to_recording(frames: List[Frame], setup: Setup) -> Recording:
    if not frames:
        raise ValueError("no frames")
    t = unwrap_clock(np.array([f.hub_time_us for f in frames]))
    t = t - t[0]
    nodes = {}
    for seg in setup.segments:
        port = int(seg.node)
        acc = np.full((len(frames), 3), np.nan)
        gyr = np.full((len(frames), 3), np.nan)
        valid = np.zeros(len(frames), bool)
        for i, f in enumerate(frames):
            s = f.ports.get(port)
            if s is not None:
                acc[i] = s.acc_g * GRAVITY
                gyr[i] = np.deg2rad(s.gyr_dps)
                valid[i] = s.status == 1
        nodes[seg.name] = NodeData(np.nan_to_num(acc), np.nan_to_num(gyr), None, valid)
    seq = np.array([f.seq for f in frames])
    return Recording(t=t, nodes=nodes, fs=setup.sample_rate_hz, seq=seq,
                     meta={"hardware": "hub", "setup": setup.to_dict()})


def bytes_to_recording(chunks: Iterable[bytes], setup: Setup) -> Recording:
    dec = FrameDecoder()
    frames: List[Frame] = []
    for c in chunks:
        frames.extend(dec.feed(c))
    rec = frames_to_recording(frames, setup)
    rec.meta["crc_errors"] = dec.crc_errors
    return rec
