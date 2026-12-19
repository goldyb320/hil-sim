"""Measurements on a recorded run, for pass/fail scenario checks.

A scenario runs the real rig, then asks questions of the plant's run log:
"when did the setpoint actually change?", "how long until speed settled within
2%?", "how big was the overshoot?". These functions answer them from the
full-rate (1 kHz) data in a Recording.

Times are simulation seconds. Checks anchor on when something *actually*
happened in the log (e.g. changed_at), not when the scenario asked for it,
because parameter messages take a tick or two to arrive.
"""

import math
from dataclasses import dataclass
from pathlib import Path

import numpy as np

from hil_sim.runlog import load_run


@dataclass
class Recording:
    meta: dict
    ch: dict[str, np.ndarray]
    folder: Path | None = None

    @classmethod
    def load(cls, folder: str | Path) -> "Recording":
        meta, ch = load_run(folder)
        return cls(meta, ch, Path(folder))

    @property
    def t(self) -> np.ndarray:
        return self.ch["t_s"]

    def mask(self, t0: float, t1: float = math.inf) -> np.ndarray:
        return (self.t >= t0) & (self.t <= t1)

    def value_at(self, name: str, t: float) -> float:
        """The channel's value at (the first sample at or after) time t."""
        i = int(np.searchsorted(self.t, t))
        return float(self.ch[name][min(i, len(self.t) - 1)])

    def changed_at(self, name: str, after: float = 0.0) -> float:
        """First time after `after` when the channel differs from its value at `after`."""
        m = self.mask(after)
        values = self.ch[name][m]
        times = self.t[m]
        base = values[0]
        diff = ~np.isclose(values, base, equal_nan=True)
        if not diff.any():
            raise AssertionError(f"{name} never changed after t={after:g} s")
        return float(times[np.argmax(diff)])

    def first_time(self, condition: np.ndarray, after: float = 0.0) -> float:
        """First time after `after` where a boolean array (one per sample) is true."""
        hits = condition & self.mask(after)
        if not hits.any():
            return math.inf
        return float(self.t[np.argmax(hits)])

    def min_in(self, name: str, t0: float, t1: float = math.inf) -> float:
        return float(np.nanmin(self.ch[name][self.mask(t0, t1)]))

    def max_in(self, name: str, t0: float, t1: float = math.inf) -> float:
        return float(np.nanmax(self.ch[name][self.mask(t0, t1)]))

    def mean_in(self, name: str, t0: float, t1: float = math.inf) -> float:
        return float(np.nanmean(self.ch[name][self.mask(t0, t1)]))

    def settling_time(
        self, target: float, after: float, until: float = math.inf, tol_frac: float = 0.02
    ) -> float:
        """Seconds after `after` until true speed enters and stays within tol of target
        (through `until`). inf if it never settles in that window."""
        m = self.mask(after, until)
        t, w = self.t[m], self.ch["omega_rad_s"][m]
        outside = np.abs(w - target) > tol_frac * abs(target)
        if not outside.any():
            return 0.0
        last_out = np.nonzero(outside)[0][-1]
        if last_out == len(t) - 1:
            return math.inf
        return float(t[last_out + 1] - after)

    def overshoot_frac(self, target: float, start: float, after: float, until: float) -> float:
        """Peak travel past the target, as a fraction of the step size (start -> target)."""
        w = self.ch["omega_rad_s"][self.mask(after, until)]
        step = target - start
        peak = w.max() if step >= 0 else w.min()
        return max(0.0, float((peak - target) / step)) if step else 0.0

    def summary(self) -> dict:
        return self.meta.get("summary", {})

    def overrun_frac(self) -> float:
        s = self.summary()
        return s.get("overruns", 0) / max(1, self.meta.get("samples", 1))
