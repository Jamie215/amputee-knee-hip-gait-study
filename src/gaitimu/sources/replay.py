"""Replay a stored recording as a live-like stream (for GUI development and tests)."""
from __future__ import annotations

import time
from pathlib import Path
from typing import Iterator, Tuple, Union

from ..io.storage import load_recording
from .base import iter_samples


def replay(folder: Union[str, Path], realtime: bool = False) -> Iterator[Tuple[float, dict]]:
    rec = load_recording(folder)
    t0 = time.monotonic()
    for t, sample in iter_samples(rec):
        if realtime:
            delay = t - (time.monotonic() - t0)
            if delay > 0:
                time.sleep(delay)
        yield t, sample
