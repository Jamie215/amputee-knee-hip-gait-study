"""Common interface for data sources (live hardware, replay, simulator).

Every source produces a Recording (offline) and, where it makes sense, can be iterated
sample by sample for a live display. Keeping this interface small is what lets the
same pipeline run on the existing two boards, a future N-port hub, or simulated data.
"""
from __future__ import annotations

from typing import Iterator, Protocol, Tuple

import numpy as np

from ..model.recording import Recording


class Source(Protocol):
    def record(self, duration_s: float) -> Recording: ...


def iter_samples(rec: Recording) -> Iterator[Tuple[float, dict]]:
    """Replay a stored Recording sample by sample: yields (t, {segment: (acc, gyr, valid)})."""
    for i, t in enumerate(rec.t):
        yield float(t), {
            seg: (nd.acc[i], None if nd.gyr is None else nd.gyr[i], bool(nd.valid[i]))
            for seg, nd in rec.nodes.items()
        }


def as_array(x) -> np.ndarray:
    return np.asarray(x, float)
