"""Gyroscope bias from a still window.

The firmware already removes a start-up bias; this estimates whatever is left from the
recording's own still window, with the same safety rule as the firmware: if the
"bias" is larger than 3 deg/s on any axis the segment was not still, so reject it.
"""
from __future__ import annotations

from dataclasses import dataclass
from typing import Dict, Optional

import numpy as np

from ..model.recording import NodeData, Recording

BIAS_SANITY = np.deg2rad(3.0)  # rad/s


@dataclass
class BiasResult:
    bias: np.ndarray        # rad/s
    accepted: bool
    n: int


def estimate_bias(gyr: np.ndarray, mask: np.ndarray) -> BiasResult:
    g = gyr[mask]
    if len(g) < 10:
        return BiasResult(np.zeros(3), False, len(g))
    b = g.mean(axis=0)
    ok = bool(np.max(np.abs(b)) <= BIAS_SANITY)
    return BiasResult(b if ok else np.zeros(3), ok, len(g))


def remove_bias(rec: Recording, event_kind: str = "still") -> Dict[str, BiasResult]:
    """Estimate each node's residual bias in the first 'still' event and subtract it (in place)."""
    evs = rec.events_of(event_kind)
    results: Dict[str, BiasResult] = {}
    if not evs:
        return results
    e = evs[0]
    m = rec.window(e.t_start, e.t_end)
    for seg, nd in rec.nodes.items():
        if nd.gyr is None:
            continue
        r = estimate_bias(nd.gyr, m & nd.valid)
        results[seg] = r
        if r.accepted:
            nd.gyr = nd.gyr - r.bias
    return results
