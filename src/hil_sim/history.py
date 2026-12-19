"""Whole-run telemetry history for the dashboard.

Keeps every sample of the current run in preallocated numpy arrays, so the
dashboard can show any stretch of the run, not just the last few seconds.

Two jobs:
    append()  one sample per telemetry packet (called from the receiver thread)
    view()    the samples between two times, thinned to at most max_points
              for drawing, plus summary stats over the full-rate samples

Drawing tens of thousands of points every frame is wasted work: a plot a
thousand pixels wide can't show them. view() thins with a min/max envelope
(each bucket keeps its lowest and highest value), so spikes and noise bands
still look right on screen while the stats use every sample.

Not thread-safe on its own: the caller holds a lock around append() and view().
"""

import math
import warnings

import numpy as np


class RunHistory:
    def __init__(self, fields: tuple[str, ...], capacity: int) -> None:
        if fields[0] != "t_s":
            raise ValueError("the first field must be t_s (time)")
        self.fields = fields
        self.capacity = capacity
        self.data = {f: np.full(capacity, np.nan) for f in fields}
        self.count = 0

    def clear(self) -> None:
        self.count = 0

    def append(self, values: tuple[float, ...]) -> None:
        if self.count == self.capacity:
            # Full: drop the oldest half so recording can continue (rare: long runs).
            half = self.capacity // 2
            for arr in self.data.values():
                arr[: self.capacity - half] = arr[half:]
            self.count -= half
        i = self.count
        for name, value in zip(self.fields, values, strict=True):
            self.data[name][i] = value
        self.count += 1

    @property
    def t_first(self) -> float:
        return float(self.data["t_s"][0]) if self.count else math.nan

    @property
    def t_last(self) -> float:
        return float(self.data["t_s"][self.count - 1]) if self.count else math.nan

    def view(self, t_start: float, t_end: float, max_points: int = 1500) -> tuple[dict, dict]:
        """Samples with t_start <= t <= t_end: (thinned series for drawing, full-rate slices)."""
        t = self.data["t_s"][: self.count]
        lo = int(np.searchsorted(t, t_start, side="left"))
        hi = int(np.searchsorted(t, t_end, side="right"))
        full = {name: arr[lo:hi].copy() for name, arr in self.data.items()}
        return thin(full, max_points), full


def thin(series: dict[str, np.ndarray], max_points: int) -> dict[str, np.ndarray]:
    """Min/max envelope: about max_points points per series, spikes preserved."""
    n = len(series["t_s"])
    bucket = max(1, math.ceil(2 * n / max_points))
    if bucket <= 1:
        return series
    m = n // bucket
    out = {}
    out["t_s"] = np.repeat(series["t_s"][: m * bucket : bucket], 2)
    with warnings.catch_warnings():
        warnings.simplefilter("ignore", RuntimeWarning)  # all-NaN buckets (dropped packets)
        for name, arr in series.items():
            if name == "t_s":
                continue
            blocks = arr[: m * bucket].reshape(m, bucket)
            pair = np.column_stack([np.nanmin(blocks, axis=1), np.nanmax(blocks, axis=1)])
            out[name] = pair.ravel()
    return out
