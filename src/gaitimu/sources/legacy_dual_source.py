"""The EXISTING hardware: two Nano 33 BLE boards (central = thigh, peripheral = shank).

The central prints one text line per 50 Hz tick over USB serial:

  v2 firmware (firmware/legacy_dual, default):  'G' + 24 fields
    G,seq,t_thigh_us,tw,tx,ty,tz,tax,tay,taz,tgx,tgy,tgz,
      t_shank_us,sw,sx,sy,sz,sax,say,saz,sgx,sgy,sgz,pair_us
    (accel in g, gyro in rad/s, shank fields 0 and t_shank_us 0 when unmatched)

  v1 firmware (DualIMU_Goniometer) or v2 with EMIT_D_LINE=1:  'D' + 17 fields
    D,t_thigh_us,tw,tx,ty,tz,tax,tay,taz,t_shank_recv_us,sw,sx,sy,sz,sax,say,saz,age_us
    (no gyro: only the legacy gravity method can process these)

Lines starting with '#' are firmware messages / diagnostics.
The two physical boards are node ids 'thigh' (central) and 'shank' (peripheral); the
setup file maps them onto segments (e.g. 'thigh' -> socket on a transfemoral side).
"""
from __future__ import annotations

from dataclasses import dataclass, field
from typing import Iterable, List, Optional

import numpy as np

from .. import GRAVITY
from ..io.timealign import unwrap_clock
from ..model.recording import NodeData, Recording
from ..model.setup import Setup

CENTRAL_NODE = "thigh"
PERIPHERAL_NODE = "shank"


@dataclass
class LegacySample:
    kind: str                       # 'G' or 'D'
    seq: Optional[int]
    t_central_us: int
    q_c: np.ndarray
    acc_c_g: np.ndarray
    gyr_c: Optional[np.ndarray]     # rad/s (G only)
    t_periph_us: int                # G: peripheral clock; D: central receive time; 0 = invalid
    q_p: np.ndarray
    acc_p_g: np.ndarray
    gyr_p: Optional[np.ndarray]
    link_us: int                    # G: pair_us; D: age_us

    @property
    def periph_valid(self) -> bool:
        return self.t_periph_us != 0 and bool(np.any(self.q_p != 0))


def parse_line(line: str) -> Optional[LegacySample]:
    """Parse one central line; returns None for comments, banners and malformed lines."""
    p = line.strip().split(",")
    if not p or p[0] not in ("G", "D"):
        return None
    try:
        if p[0] == "G" and len(p) == 25:
            v = [float(x) for x in p[1:]]
            return LegacySample(
                "G", int(v[0]), int(v[1]),
                np.array(v[2:6]), np.array(v[6:9]), np.array(v[9:12]),
                int(v[12]), np.array(v[13:17]), np.array(v[17:20]), np.array(v[20:23]),
                int(v[23]))
        if p[0] == "D" and len(p) == 18:
            v = [float(x) for x in p[1:]]
            return LegacySample(
                "D", None, int(v[0]),
                np.array(v[1:5]), np.array(v[5:8]), None,
                int(v[8]), np.array(v[9:13]), np.array(v[13:16]), None,
                int(v[16]))
    except ValueError:
        return None
    return None


@dataclass
class LegacyRecordingBuilder:
    """Accumulates parsed samples and produces a Recording mapped through a Setup."""
    setup: Setup
    samples: List[LegacySample] = field(default_factory=list)
    comments: List[str] = field(default_factory=list)

    def add_line(self, line: str) -> Optional[LegacySample]:
        if line.startswith("#"):
            self.comments.append(line.rstrip())
            return None
        s = parse_line(line)
        if s is not None:
            self.samples.append(s)
        return s

    def add_lines(self, lines: Iterable[str]) -> None:
        for ln in lines:
            self.add_line(ln)

    def build(self, meta: Optional[dict] = None) -> Recording:
        if not self.samples:
            raise ValueError("no data lines received")
        S = self.samples
        kind = S[0].kind
        t_c = unwrap_clock(np.array([s.t_central_us for s in S]))
        t = t_c - t_c[0]
        pv = np.array([s.periph_valid for s in S])

        def node(prefix):
            central = prefix == "c"
            acc = np.array([s.acc_c_g if central else s.acc_p_g for s in S]) * GRAVITY
            quat = np.array([s.q_c if central else s.q_p for s in S])
            gyr = None
            if kind == "G":
                gyr = np.array([s.gyr_c if central else s.gyr_p for s in S])
            valid = np.ones(len(S), bool) if central else pv.copy()
            if central:
                t_local = t_c
            else:
                raw = np.array([s.t_periph_us for s in S], float)
                t_local = np.full(len(S), np.nan)
                if pv.any():
                    t_local[pv] = unwrap_clock(raw[pv].astype(np.int64))
            return NodeData(acc, gyr, quat, valid, t_local)

        nodes = {}
        for node_id, prefix in ((CENTRAL_NODE, "c"), (PERIPHERAL_NODE, "p")):
            seg = self.setup.segment_for_node(node_id)
            if seg is not None:
                nodes[seg.name] = node(prefix)
        seq = np.array([s.seq for s in S]) if kind == "G" else None
        link = np.array([s.link_us for s in S], float)
        m = {"hardware": "legacy_dual", "line_format": kind, "setup": self.setup.to_dict(),
             "link_us_median": float(np.median(link[link > 0])) if np.any(link > 0) else None,
             "periph_valid_pct": float(100 * pv.mean()),
             "firmware_comments": self.comments[:20]}
        if meta:
            m.update(meta)
        return Recording(t=t, nodes=nodes, fs=self.setup.sample_rate_hz, seq=seq, meta=m)


def read_serial_lines(port: str, baud: int = 115200, timeout: float = 1.0):
    """Yield decoded text lines from the central's USB serial port (opening it starts a collection)."""
    import serial  # pyserial

    with serial.Serial(port, baud, timeout=timeout) as ser:
        while True:
            raw = ser.readline()
            if not raw:
                yield None  # timeout tick, lets callers check stop conditions
                continue
            yield raw.decode("ascii", errors="replace")
