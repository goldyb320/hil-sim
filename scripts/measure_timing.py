"""Milestone 2, step 1: how well can this computer hold a fixed real-time period?

Runs an empty loop that tries to wake up every --period-us microseconds and
records how late each wake-up was relative to its deadline. No simulation yet:
this measures the timing floor every later milestone has to live with.

Modes:
    sleep   time.sleep() until the deadline (gives the CPU back to the OS)
    spin    busy-wait on the clock until the deadline (precise, burns a core)
    hybrid  sleep until --spin-us before the deadline, then spin the rest

Deadlines are absolute (start + k * period) unless --relative is passed, in
which case each step just sleeps one period after the previous one finished.

Usage:
    python scripts/measure_timing.py --mode sleep
    python scripts/measure_timing.py --mode spin
    python scripts/measure_timing.py --mode hybrid
    python scripts/measure_timing.py --mode sleep --relative
"""

import argparse
import time

import matplotlib.pyplot as plt
import numpy as np


def wait_until(deadline_ns: int, mode: str, spin_ns: int) -> None:
    if mode == "sleep":
        remaining = deadline_ns - time.perf_counter_ns()
        if remaining > 0:
            time.sleep(remaining / 1e9)
    elif mode == "spin":
        while time.perf_counter_ns() < deadline_ns:
            pass
    else:  # hybrid
        remaining = deadline_ns - time.perf_counter_ns() - spin_ns
        if remaining > 0:
            time.sleep(remaining / 1e9)
        while time.perf_counter_ns() < deadline_ns:
            pass


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--period-us", type=float, default=1000.0, help="target period [us]")
    ap.add_argument("--steps", type=int, default=5000, help="number of periods to run")
    ap.add_argument("--mode", choices=["sleep", "spin", "hybrid"], default="sleep")
    ap.add_argument("--spin-us", type=float, default=300.0, help="hybrid spin window [us]")
    ap.add_argument("--relative", action="store_true", help="relative deadlines (drifts)")
    args = ap.parse_args()

    period_ns = int(args.period_us * 1000)
    spin_ns = int(args.spin_us * 1000)
    lateness_us = np.zeros(args.steps)  # preallocated: no allocation inside the loop

    start = time.perf_counter_ns()
    deadline = start + period_ns
    for k in range(args.steps):
        wait_until(deadline, args.mode, spin_ns)
        now = time.perf_counter_ns()
        lateness_us[k] = (now - deadline) / 1000

        # (later: one simulation step goes here)

        if args.relative:
            deadline = time.perf_counter_ns() + period_ns
        else:
            deadline = start + (k + 2) * period_ns
    elapsed_s = (time.perf_counter_ns() - start) / 1e9

    overruns = int(np.sum(lateness_us > args.period_us))
    ideal_s = args.steps * args.period_us / 1e6
    p50, p99 = np.percentile(lateness_us, [50, 99])
    print(
        f"mode={args.mode}  period={args.period_us:g} us  "
        f"deadlines={'relative' if args.relative else 'absolute'}"
    )
    print(f"  lateness: median {p50:8.1f} us   p99 {p99:8.1f} us   max {lateness_us.max():8.1f} us")
    print(f"  overruns (late by > 1 period): {overruns} / {args.steps}")
    print(
        f"  wall time {elapsed_s:.3f} s vs ideal {ideal_s:.3f} s  "
        f"(drift {1000 * (elapsed_s - ideal_s):+.1f} ms)"
    )

    fig, (ax_t, ax_h) = plt.subplots(2, 1)
    ax_t.plot(lateness_us, linewidth=0.6)
    ax_t.axhline(args.period_us, color="r", linewidth=0.8, label="1 period (overrun line)")
    ax_t.set_xlabel("step")
    ax_t.set_ylabel("lateness [us]")
    ax_t.legend()
    ax_h.hist(lateness_us, bins=100, log=True)
    ax_h.set_xlabel("lateness [us]")
    ax_h.set_ylabel("count (log scale)")
    fig.suptitle(
        f"Timing: {args.mode}, {args.period_us:g} us period, "
        f"{'relative' if args.relative else 'absolute'} deadlines"
    )
    plt.tight_layout()
    plt.show()


if __name__ == "__main__":
    main()


"""
RESULTS OF TIMING MEASUREMENT:

python scripts\measure_timing.py --mode sleep ==
  mode=sleep  period=1000 us  deadlines=absolute
  lateness: median    128.3 us   p99    574.1 us   max    731.0 us
  overruns (late by > 1 period): 0 / 5000
  wall time 5.000 s vs ideal 5.000 s  (drift +0.1 ms)
python scripts\measure_timing.py --mode sleep --relative == 
  mode=sleep  period=1000 us  deadlines=relative
  lateness: median    496.2 us   p99    600.5 us   max    684.7 us
  overruns (late by > 1 period): 0 / 5000
  wall time 7.219 s vs ideal 5.000 s  (drift +2218.6 ms)
python scripts\measure_timing.py --mode spin == 
  mode=spin  period=1000 us  deadlines=absolute
  lateness: median      0.2 us   p99      0.8 us   max     22.0 us
  overruns (late by > 1 period): 0 / 5000
  wall time 5.000 s vs ideal 5.000 s  (drift +0.0 ms)
python scripts\measure_timing.py --mode hybrid == 
  mode=hybrid  period=1000 us  deadlines=absolute
  lateness: median      0.3 us   p99    307.7 us   max    358.3 us
  overruns (late by > 1 period): 0 / 5000
  wall time 5.000 s vs ideal 5.000 s  (drift +0.0 ms)
  
  Hybrid is best for CPU usage and latency, just need to make sure the spind window is big enough 
  to catch the worst oversleeping period.
  
"""
