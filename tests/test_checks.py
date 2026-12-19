import math

import numpy as np

from hil_sim.checks import Recording


def synthetic() -> Recording:
    """1 kHz, setpoint steps 500 -> 800 at 1.0 s; speed follows a first-order rise
    with an overshoot bump past the 2% band, and the watchdog trips at 3.0 s."""
    t = np.arange(4000) * 0.001
    setpoint = np.where(t < 1.0, 500.0, 800.0)
    tau = 0.05
    rise = 500 + 300 * (1 - np.exp(-np.clip(t - 1.0, 0, None) / tau))
    bump = 30 * np.exp(-(((t - 1.2) / 0.03) ** 2))
    omega = np.where(t < 1.0, 500.0, rise + bump)
    tripped = (t >= 3.0).astype(float)
    ch = {"t_s": t, "omega_rad_s": omega, "setpoint_rad_s": setpoint, "watchdog_tripped": tripped}
    return Recording(meta={"samples": len(t), "summary": {"overruns": 40}}, ch=ch)


def test_changed_at_finds_the_step():
    r = synthetic()
    assert math.isclose(r.changed_at("setpoint_rad_s"), 1.0)


def test_settling_time_and_overshoot():
    r = synthetic()
    ts = r.settling_time(800, after=1.0, until=2.9, tol_frac=0.02)
    assert 0.15 < ts < 0.30  # leaves the band during the bump, then stays in
    os = r.overshoot_frac(800, start=500, after=1.0, until=2.9)
    assert 0.06 < os < 0.10


def test_never_settles_is_inf():
    r = synthetic()
    assert r.settling_time(900, after=1.0, until=2.9) == math.inf


def test_first_time_and_ranges():
    r = synthetic()
    assert math.isclose(r.first_time(r.ch["watchdog_tripped"] > 0), 3.0)
    assert r.min_in("omega_rad_s", 0.0, 0.9) == 500.0
    assert math.isclose(r.overrun_frac(), 0.01)
