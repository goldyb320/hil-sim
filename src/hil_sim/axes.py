"""Y-axis auto-ranging for live plots that doesn't zoom into nothing.

Plain "fit the axis to the data" fails on a control system that does its job:
once speed sits on the setpoint, the visible range shrinks to a fraction of a
rad/s, the axis zooms in until floating-point wiggle fills the plot, and the
line effectively disappears off the edges.

AutoRange fixes that with two rules:
    minimum span   the axis never shows less than min_span (e.g. 50 rad/s), so a
                   flat line sits in the middle of a sensible scale
    fast out, slow in   the range grows immediately when data needs more room,
                   but shrinks gradually, so the axis doesn't jump around
"""

import math
from dataclasses import dataclass


@dataclass
class AutoRange:
    min_span: float
    margin: float = 0.1  # extra room above and below the data, as a fraction of its span
    shrink_rate: float = 0.08  # fraction of the gap closed per update when shrinking
    lo: float = math.nan
    hi: float = math.nan

    def target(self, data_lo: float, data_hi: float) -> tuple[float, float]:
        span = (data_hi - data_lo) * (1 + 2 * self.margin)
        span = max(span, self.min_span)
        center = (data_lo + data_hi) / 2
        return center - span / 2, center + span / 2

    def update(self, data_lo: float, data_hi: float) -> tuple[float, float]:
        """Feed this frame's data range; get the axis limits to use."""
        t_lo, t_hi = self.target(data_lo, data_hi)
        if math.isnan(self.lo):
            self.lo, self.hi = t_lo, t_hi
            return self.lo, self.hi
        # Grow at once, shrink slowly.
        self.lo = t_lo if t_lo < self.lo else self.lo + self.shrink_rate * (t_lo - self.lo)
        self.hi = t_hi if t_hi > self.hi else self.hi + self.shrink_rate * (t_hi - self.hi)
        return self.lo, self.hi

    def reset(self) -> None:
        self.lo = self.hi = math.nan
