"""Time alignment between sensor nodes.

With the v2 legacy-dual firmware, samples are paired by sequence number at capture
time (triggered sampling), so alignment is by construction. This module CHECKS that:
each node reports its own sample clock, and the offset between paired timestamps
should be constant (both boards read on the same token). A drifting or jumping offset
means the pairing went wrong.

For old recordings (v1 'D' lines, no pairing) it also offers interpolation of one
node onto another's time base.
"""
from __future__ import annotations

from dataclasses import dataclass

import numpy as np


@dataclass
class AlignmentReport:
    n_pairs: int
    offset_s: float          # mean (t_other - t_ref) after removing clock drift
    drift_ppm: float         # relative clock-rate difference between the two boards
    jitter_ms: float         # SD of residual pairing offset
    max_abs_residual_ms: float

    @property
    def ok(self) -> bool:
        """Pairing within the target (residual <= ~3 ms, P7 in docs/specifications.md)."""
        return self.max_abs_residual_ms <= 3.0


def unwrap_clock(t_us: np.ndarray, bits: int = 32) -> np.ndarray:
    """Unwrap a free-running microsecond counter into seconds."""
    t = np.asarray(t_us, np.int64)
    d = np.diff(t)
    d = np.where(d < -(1 << (bits - 1)), d + (1 << bits), d)
    return np.concatenate([[0], np.cumsum(d)]).astype(float) * 1e-6 + t[0] * 1e-6


def check_pairing(t_ref: np.ndarray, t_other: np.ndarray, valid: np.ndarray = None) -> AlignmentReport:
    """Fit t_other = a + b * t_ref on paired samples; report drift and residual spread.

    t_ref / t_other: each node's own sample time (s) for the SAME paired samples.
    Because the clocks are independent, a constant offset is expected and harmless;
    what matters is the residual after the linear fit (pairing jitter).
    """
    t_ref = np.asarray(t_ref, float)
    t_other = np.asarray(t_other, float)
    m = np.isfinite(t_ref) & np.isfinite(t_other)
    if valid is not None:
        m &= np.asarray(valid, bool)
    if m.sum() < 3:
        return AlignmentReport(int(m.sum()), np.nan, np.nan, np.nan, np.nan)
    x, y = t_ref[m], t_other[m]
    b, a = np.polyfit(x - x[0], y, 1)
    resid = y - (a + b * (x - x[0]))
    return AlignmentReport(
        n_pairs=int(m.sum()),
        offset_s=float(np.mean(y - x)),
        drift_ppm=float((b - 1.0) * 1e6),
        jitter_ms=float(np.std(resid) * 1e3),
        max_abs_residual_ms=float(np.max(np.abs(resid)) * 1e3),
    )


def rigid_lag_s(gyr_a: np.ndarray, gyr_b: np.ndarray, fs: float,
                valid: np.ndarray = None, max_lag_samples: int = 5) -> float:
    """Time offset (s) between two gyros fixed to ONE rigid object (bench test).

    On a rigid object both sensors turn at the same speed at every instant, whatever
    way each is mounted, so the size of the angular velocity |w| must match. We
    cross-correlate |w_a| and |w_b| and refine the peak between samples with a
    parabola. Positive = sensor b's data arrives LATE (b lags a).
    Needs vigorous movement; on still data the result is meaningless (NaN).
    """
    a = np.linalg.norm(np.asarray(gyr_a, float), axis=1)
    b = np.linalg.norm(np.asarray(gyr_b, float), axis=1)
    m = np.isfinite(a) & np.isfinite(b)
    if valid is not None:
        m &= np.asarray(valid, bool)
    if m.sum() < 10 * max_lag_samples or np.std(a[m]) < np.radians(20):
        return float("nan")
    a = np.where(m, a - a[m].mean(), 0.0)
    b = np.where(m, b - b[m].mean(), 0.0)
    L = max_lag_samples
    lags = np.arange(-L, L + 1)
    c = np.array([np.dot(a[L:-L], np.roll(b, -k)[L:-L]) for k in lags])
    k = int(np.argmax(c))
    frac = 0.0
    if 0 < k < len(c) - 1:
        y0, y1, y2 = c[k - 1], c[k], c[k + 1]
        den = y0 - 2 * y1 + y2
        if den != 0:
            frac = 0.5 * (y0 - y2) / den
    return float((lags[k] + frac) / fs)


def resample(t_src: np.ndarray, x: np.ndarray, t_dst: np.ndarray) -> np.ndarray:
    """Linear interpolation of x(t_src) onto t_dst, per column. NaN outside the range."""
    x = np.asarray(x, float)
    out = np.empty((len(t_dst),) + x.shape[1:])
    flat = x.reshape(len(x), -1)
    of = out.reshape(len(t_dst), -1)
    for k in range(flat.shape[1]):
        of[:, k] = np.interp(t_dst, t_src, flat[:, k], left=np.nan, right=np.nan)
    return out


def peak_error_from_offset(max_rate_dps: float, offset_ms: float) -> float:
    """Worst-case angle error (deg) from a timing offset: rate x offset."""
    return max_rate_dps * offset_ms / 1000.0
