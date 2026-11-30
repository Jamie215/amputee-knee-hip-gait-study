"""Static-stability statistics (ported from DualIMU_Goniometer/analysis/static_test/stats.py).

Used for bench tests: hold a joint still and check noise, drift and Allan deviation.
"""
from __future__ import annotations

from dataclasses import dataclass
from typing import Dict, Sequence

import numpy as np


@dataclass
class StabilityStats:
    n: int
    mean: float
    sd: float
    drift_deg_per_min: float
    detrended_sd: float
    allan: Dict[float, float]


def allan_deviation(x: np.ndarray, fs: float, taus: Sequence[float] = (0.1, 1, 10, 30, 60)) -> Dict[float, float]:
    """sigma(tau) = sqrt(0.5 * mean((next block mean - this block mean)^2))."""
    out = {}
    x = np.asarray(x, float)
    for tau in taus:
        m = int(round(tau * fs))
        if m < 1:
            continue
        n = len(x) // m
        if n < 3:
            continue
        bm = x[: n * m].reshape(n, m).mean(axis=1)
        out[float(tau)] = float(np.sqrt(0.5 * np.mean(np.diff(bm) ** 2)))
    return out


def stability(t: np.ndarray, angle: np.ndarray, fs: float) -> StabilityStats:
    t = np.asarray(t, float)
    a = np.asarray(angle, float)
    ok = np.isfinite(a)
    t, a = t[ok], a[ok]
    slope, icpt = np.polyfit(t, a, 1)
    det = a - (slope * t + icpt)
    return StabilityStats(len(a), float(a.mean()), float(a.std()), float(slope * 60),
                          float(det.std()), allan_deviation(a, fs))
