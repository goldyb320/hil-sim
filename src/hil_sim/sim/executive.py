"""Fixed-step real-time executive.

Calls a step function once per period, on absolute wall-clock deadlines
(start + k * period), and records how late each step started and how long it
took to compute. This is the heart of a real-time simulator: the plant must
advance exactly in step with the wall clock.

Waiting uses the hybrid strategy measured in scripts/measure_timing.py: sleep
until `spin_s` before the deadline, then busy-wait the rest. Set `spin_s` larger
than the OS's worst sleep oversleep (about 0.8 ms on the Windows development laptop).

Real-time notes:
- Deadlines are absolute, so a late step does not push later steps back
  (no drift). If the loop falls more than a full period behind, those
  steps are reported as overruns, not silently skipped.
- The timing arrays are preallocated so nothing is allocated inside the loop.
  (The step function itself still allocates numpy arrays; fine for now, worth
  revisiting if compute time becomes a problem.)
"""

import time
from collections.abc import Callable
from dataclasses import dataclass

import numpy as np


@dataclass
class TimingLog:
    period_s: float
    lateness_us: np.ndarray  # how late each step started vs its deadline
    compute_us: np.ndarray  # how long each step function took

    @property
    def overruns(self) -> int:
        """Steps that were not finished before the next step was due."""
        return int(np.sum(self.lateness_us + self.compute_us > self.period_s * 1e6))

    def summary(self) -> str:
        period_us = self.period_s * 1e6
        c50, c99 = np.percentile(self.compute_us, [50, 99])
        l50, l99 = np.percentile(self.lateness_us, [50, 99])
        cmax, lmax = self.compute_us.max(), self.lateness_us.max()
        n = len(self.compute_us)
        return (
            f"period {period_us:g} us, {n} steps\n"
            f"  compute : median {c50:7.1f} us  p99 {c99:7.1f} us  max {cmax:7.1f} us"
            f"  (budget used: median {100 * c50 / period_us:.0f}%,"
            f" max {100 * cmax / period_us:.0f}%)\n"
            f"  lateness: median {l50:7.1f} us  p99 {l99:7.1f} us  max {lmax:7.1f} us\n"
            f"  overruns: {self.overruns} / {n}"
        )


class FixedStepExecutive:
    def __init__(self, period_s: float, spin_s: float = 800e-6) -> None:
        self.period_ns = int(round(period_s * 1e9))
        self.spin_ns = int(round(spin_s * 1e9))

    def _wait_until(self, deadline_ns: int) -> None:
        remaining = deadline_ns - time.perf_counter_ns() - self.spin_ns
        if remaining > 0:
            time.sleep(remaining / 1e9)
        while time.perf_counter_ns() < deadline_ns:
            pass

    def run(self, step: Callable[[int], None], n_steps: int) -> TimingLog:
        """Call step(k) for k = 0 .. n_steps-1, one call per period."""
        lateness = np.zeros(n_steps)
        compute = np.zeros(n_steps)
        start = time.perf_counter_ns() + self.period_ns
        for k in range(n_steps):
            deadline = start + k * self.period_ns
            self._wait_until(deadline)
            t0 = time.perf_counter_ns()
            step(k)
            t1 = time.perf_counter_ns()
            lateness[k] = (t0 - deadline) / 1000
            compute[k] = (t1 - t0) / 1000
        return TimingLog(self.period_ns / 1e9, lateness, compute)
