"""Missing samples: detect from sequence numbers / valid flags, and fill short gaps.

Ported from DualIMU_Goniometer (DropoutHandler in knee_collector_uart.py and SampleGate
in knee_gui.py): short gaps are forward-filled, longer ones stay missing, and the
output always records which samples were real.
"""
from __future__ import annotations

from dataclasses import dataclass
from typing import Optional, Tuple

import numpy as np

MAX_FILL = 5  # samples (100 ms at 50 Hz), same default spirit as the old collector


class SampleGate:
    """Streaming version (live display): valid -> pass, short gap -> hold, long -> None."""

    def __init__(self, max_fill: int = MAX_FILL, fill_mode: bool = True):
        self.max_fill = max_fill
        self.fill_mode = fill_mode
        self.last_good = None
        self.consecutive_bad = 0
        self.n_valid = self.n_filled = self.n_missing = 0

    def process(self, ok: bool, value) -> Tuple[Optional[object], str]:
        if ok:
            self.last_good = value
            self.consecutive_bad = 0
            self.n_valid += 1
            return value, "valid"
        self.consecutive_bad += 1
        if self.fill_mode and self.last_good is not None and self.consecutive_bad <= self.max_fill:
            self.n_filled += 1
            return self.last_good, "filled"
        self.n_missing += 1
        return None, "missing"

    def valid_pct(self) -> Optional[float]:
        total = self.n_valid + self.n_filled + self.n_missing
        return None if total == 0 else 100.0 * self.n_valid / total


@dataclass
class GapReport:
    n: int
    n_valid: int
    n_seq_missing: int
    longest_gap: int

    @property
    def valid_pct(self) -> float:
        return 100.0 * self.n_valid / self.n if self.n else 0.0


def seq_missing(seq: np.ndarray, modulo: int = 1 << 16) -> int:
    """Number of samples lost on the link, from a wrapping sequence counter."""
    if seq is None or len(seq) < 2:
        return 0
    d = np.diff(np.asarray(seq, np.int64)) % modulo
    return int(np.sum(np.where(d >= 1, d - 1, 0)))


def gap_report(valid: np.ndarray, seq: Optional[np.ndarray] = None) -> GapReport:
    valid = np.asarray(valid, bool)
    longest = run = 0
    for v in valid:
        run = 0 if v else run + 1
        longest = max(longest, run)
    return GapReport(len(valid), int(valid.sum()), seq_missing(seq) if seq is not None else 0, longest)


def fill_short_gaps(x: np.ndarray, valid: np.ndarray, max_fill: int = MAX_FILL,
                    method: str = "linear") -> Tuple[np.ndarray, np.ndarray]:
    """Fill gaps of <= max_fill samples. Returns (filled array, filled-mask).

    Longer gaps are left as NaN. method: 'linear' (offline) or 'hold' (forward-fill).
    """
    x = np.array(x, float, copy=True)
    valid = np.asarray(valid, bool)
    x[~valid] = np.nan
    filled = np.zeros(len(valid), bool)
    i = 0
    n = len(valid)
    while i < n:
        if valid[i]:
            i += 1
            continue
        j = i
        while j < n and not valid[j]:
            j += 1
        length = j - i
        if length <= max_fill and i > 0:
            if method == "linear" and j < n:
                w = (np.arange(1, length + 1) / (length + 1))[:, None] if x.ndim > 1 else np.arange(1, length + 1) / (length + 1)
                x[i:j] = x[i - 1] + (x[j] - x[i - 1]) * w
            else:
                x[i:j] = x[i - 1]
            filled[i:j] = True
        i = j
    return x, filled
