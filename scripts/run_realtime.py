"""Milestone 2, step 2: the motor and controller running in real time.

Same plant and PI controller as run_closed_loop.py, but now driven by the
FixedStepExecutive: every --ctrl-hz tick of real wall-clock time, the
controller updates once and the plant advances by one controller period
(in --plant-dt RK4 substeps). 0.5 s of simulated motor takes 0.5 s of real time.

The interesting output is the timing: how much of each period the computation
uses (the compute budget) and whether any step missed its deadline (overruns).

Usage:
    python scripts/run_realtime.py
    python scripts/run_realtime.py --ctrl-hz 5000
    python scripts/run_realtime.py --plant-dt 10e-6
"""

import argparse

import matplotlib.pyplot as plt
import numpy as np

from hil_sim.control.pi_controller import PIController
from hil_sim.plant.dc_motor import DCMotorParams, derivatives
from hil_sim.sim.executive import FixedStepExecutive
from hil_sim.sim.integrators import rk4_step


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--plant-dt", type=float, default=50e-6, help="plant integration step [s]")
    ap.add_argument("--ctrl-hz", type=float, default=1000.0, help="real-time tick rate [Hz]")
    ap.add_argument("--setpoint", type=float, default=500.0, help="speed setpoint [rad/s]")
    ap.add_argument("--kp", type=float, default=0.05)
    ap.add_argument("--ki", type=float, default=0.5)
    ap.add_argument("--t-end", type=float, default=2.0, help="real-time duration [s]")
    ap.add_argument("--load", type=float, default=0.02, help="load torque step [N*m]")
    ap.add_argument("--load-time", type=float, default=1.0, help="when the load hits [s]")
    ap.add_argument("--spin-us", type=float, default=800.0, help="hybrid spin window [us]")
    args = ap.parse_args()

    ctrl_dt = 1.0 / args.ctrl_hz
    substeps = max(1, round(ctrl_dt / args.plant_dt))
    plant_dt = ctrl_dt / substeps
    n = int(round(args.t_end / ctrl_dt))

    p = DCMotorParams()
    ctrl = PIController(kp=args.kp, ki=args.ki, output_min=-12.0, output_max=12.0)
    x = np.zeros(2)
    speed = np.zeros(n)
    v_log = np.zeros(n)

    def step(k: int) -> None:
        nonlocal x
        t = k * ctrl_dt
        v = ctrl.update(args.setpoint, x[1], ctrl_dt)
        t_load = args.load if t >= args.load_time else 0.0

        def f(s: np.ndarray) -> np.ndarray:
            return derivatives(s, v, t_load, p)

        for _ in range(substeps):
            x = rk4_step(f, x, plant_dt)
        speed[k] = x[1]
        v_log[k] = v

    print(
        f"running {args.t_end:g} s in real time: {args.ctrl_hz:g} Hz ticks, "
        f"{substeps} plant substeps of {plant_dt * 1e6:g} us each ..."
    )
    log = FixedStepExecutive(ctrl_dt, spin_s=args.spin_us * 1e-6).run(step, n)
    print(log.summary())

    t = np.arange(n) * ctrl_dt
    period_us = ctrl_dt * 1e6
    fig, axs = plt.subplots(2, 2, figsize=(11, 6))
    axs[0, 0].plot(t, speed)
    axs[0, 0].axhline(args.setpoint, color="k", linestyle="--")
    axs[0, 0].set_ylabel("speed [rad/s]")
    axs[0, 0].set_title("Motor (real time)")
    axs[1, 0].plot(t, v_log)
    axs[1, 0].set_ylabel("voltage cmd [V]")
    axs[1, 0].set_xlabel("time [s]")

    axs[0, 1].plot(t, log.compute_us, linewidth=0.6, label="compute")
    axs[0, 1].plot(t, log.lateness_us, linewidth=0.6, label="start lateness")
    axs[0, 1].axhline(period_us, color="r", linewidth=0.8, label="period (deadline)")
    axs[0, 1].set_ylabel("[us]")
    axs[0, 1].set_title("Timing per tick")
    axs[0, 1].legend()
    axs[1, 1].hist(log.compute_us, bins=80, log=True)
    axs[1, 1].axvline(period_us, color="r", linewidth=0.8)
    axs[1, 1].set_xlabel("compute time per tick [us]")
    axs[1, 1].set_ylabel("count (log)")

    fig.suptitle(
        f"Real-time loop: {args.ctrl_hz:g} Hz, plant dt {plant_dt * 1e6:g} us, "
        f"overruns {log.overruns}/{n}"
    )
    plt.tight_layout()
    plt.show()


if __name__ == "__main__":
    main()
