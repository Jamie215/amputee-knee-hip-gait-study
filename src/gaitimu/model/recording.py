"""In-memory recording: synchronised samples from N sensor nodes plus annotations.

Units inside gaitimu are SI: accelerometer in m/s^2 (specific force, reads +g "up"
at rest), gyroscope in rad/s, time in seconds. Degrees appear only in outputs.
"""
from __future__ import annotations

from dataclasses import dataclass, field
from typing import Dict, List, Optional

import numpy as np


@dataclass
class NodeData:
    acc: np.ndarray                      # (N, 3) m/s^2, sensor frame
    gyr: Optional[np.ndarray] = None     # (N, 3) rad/s, sensor frame (None for old D-line data)
    quat: Optional[np.ndarray] = None    # (N, 4) on-board orientation estimate, if streamed
    valid: Optional[np.ndarray] = None   # (N,) bool
    t_local: Optional[np.ndarray] = None # (N,) s, the node's own sample clock (if known)

    def __post_init__(self):
        n = len(self.acc)
        if self.valid is None:
            self.valid = np.ones(n, bool)
        for name in ("gyr", "quat", "valid", "t_local"):
            v = getattr(self, name)
            if v is not None and len(v) != n:
                raise ValueError(f"{name} has {len(v)} samples, acc has {n}")

    @property
    def has_gyro(self) -> bool:
        return self.gyr is not None

    def slice(self, sl) -> "NodeData":
        f = lambda a: None if a is None else a[sl]
        return NodeData(self.acc[sl], f(self.gyr), f(self.quat), f(self.valid), f(self.t_local))


@dataclass
class Event:
    """A labelled time window, e.g. the still bias window or the goniometer reference.

    kind: 'still' | 'calibration' | 'reference' | 'activity'
    data: for 'reference', {joint_name: goniometer angle in degrees}.
    """
    name: str
    kind: str
    t_start: float
    t_end: float
    data: Dict = field(default_factory=dict)


@dataclass
class Recording:
    t: np.ndarray                         # (N,) s, common time base (first sample ~0)
    nodes: Dict[str, NodeData]            # keyed by SEGMENT name
    fs: float
    seq: Optional[np.ndarray] = None      # (N,) sequence numbers from the hardware
    events: List[Event] = field(default_factory=list)
    meta: Dict = field(default_factory=dict)

    def __post_init__(self):
        for name, nd in self.nodes.items():
            if len(nd.acc) != len(self.t):
                raise ValueError(f"node {name}: {len(nd.acc)} samples, t has {len(self.t)}")

    def __len__(self) -> int:
        return len(self.t)

    @property
    def duration(self) -> float:
        return float(self.t[-1] - self.t[0]) if len(self.t) else 0.0

    def window(self, t_start: float, t_end: float) -> np.ndarray:
        """Boolean mask of samples within [t_start, t_end]."""
        return (self.t >= t_start) & (self.t <= t_end)

    def events_of(self, kind: str) -> List[Event]:
        return [e for e in self.events if e.kind == kind]

    def slice(self, t_start: float, t_end: float) -> "Recording":
        m = self.window(t_start, t_end)
        return Recording(
            t=self.t[m], nodes={k: v.slice(m) for k, v in self.nodes.items()}, fs=self.fs,
            seq=None if self.seq is None else self.seq[m],
            events=[e for e in self.events if e.t_end >= t_start and e.t_start <= t_end],
            meta=dict(self.meta),
        )

    def valid_fraction(self) -> Dict[str, float]:
        return {k: float(np.mean(v.valid)) if len(v.valid) else 0.0 for k, v in self.nodes.items()}
