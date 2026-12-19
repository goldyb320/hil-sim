"""Scripted pass/fail scenarios for the SIL rig (Milestone 3, step 4).

Each test runs the real controller and plant in real time through a timeline,
then checks the plant's recorded log against requirements. Run them with:

    pytest scenarios             # all of them (~40 s; they run in real time)
    pytest scenarios -k load     # just the ones with "load" in the name
    pytest scenarios -v -s       # show each test's log folder and timing

They are kept out of the normal `pytest` run (and CI) because they take real time
and depend on the machine keeping up. Every run is saved in logs/ as
"<time>_sil_plant_scenario_<test name>", so `python scripts/plot_run.py <folder>`
replots any of them.

Two kinds of test:
    requirements the controller meets today        -> should pass
    requirements it is known NOT to meet yet       -> marked xfail, with the reason.
These are the open controller exercises from docs/roadmap.md. When a fix lands,
the test unexpectedly passes, and pytest reports XPASS(strict) as a failure on
purpose: remove that xfail mark so the requirement is guarded from then on.
"""

import pytest
from rig import Fault, RigState, at

# ---------------------------------------------------------------- requirements met today


def test_step_500_to_800_settles_fast_without_much_overshoot(rig):
    """Setpoint step: within 2% in 0.3 s, overshoot under 5%, no watchdog trips."""
    rec = rig.run(duration=3.0, events=[at(1.0, setpoint=800.0)])
    t_step = rec.changed_at("setpoint_rad_s", after=0.5)

    settle = rec.settling_time(800.0, after=t_step, until=3.0, tol_frac=0.02)
    overshoot = rec.overshoot_frac(800.0, start=500.0, after=t_step, until=3.0)
    trips = rec.ch["watchdog_tripped"][rec.mask(0.1)].sum()

    assert settle < 0.3, f"took {settle:.3f} s to settle within 2%"
    assert overshoot < 0.05, f"overshoot {100 * overshoot:.1f}%"
    assert trips == 0, f"watchdog tripped for {trips:.0f} ticks"


def test_load_step_is_rejected(rig):
    """0.02 N*m load at 500 rad/s: dip under 8%, back within 2% in 0.5 s,
    and the steady voltage matches physics (speed/99 + 100*load = 7.05 V)."""
    rec = rig.run(duration=3.0, events=[at(1.0, load=0.02)])
    t_load = rec.changed_at("t_load_nm", after=0.5)

    dip = 1 - rec.min_in("omega_rad_s", t_load, t_load + 0.5) / 500.0
    settle = rec.settling_time(500.0, after=t_load, until=3.0, tol_frac=0.02)
    v_steady = rec.mean_in("v_applied", 2.5, 3.0)

    assert dip < 0.08, f"speed dipped {100 * dip:.1f}%"
    assert settle < 0.5, f"took {settle:.3f} s to recover within 2%"
    assert abs(v_steady - 7.05) < 0.1, f"steady voltage {v_steady:.2f} V, physics says 7.05 V"


def test_link_cut_trips_watchdog_and_stops_motor(rig):
    """Command link cut: watchdog trips within 25 ms, 0 V applied, motor nearly stopped in 1 s."""
    rec = rig.run(duration=3.0, events=[at(1.0, faults=Fault.CMD_LINK_CUT)])
    t_cut = rec.changed_at("fault_flags", after=0.5)

    t_trip = rec.first_time(rec.ch["watchdog_tripped"] > 0, after=t_cut)
    v_after = rec.max_in("v_applied", t_trip + 0.002, 3.0)
    speed_1s = rec.value_at("omega_rad_s", t_cut + 1.0)

    assert t_trip - t_cut < 0.025, f"watchdog tripped {1000 * (t_trip - t_cut):.0f} ms after cut"
    assert abs(v_after) < 1e-9, f"{v_after:.2f} V still applied after the trip"
    assert speed_1s < 50, f"still at {speed_1s:.0f} rad/s 1 s after the cut"


def test_sensor_noise_jitter_scales_with_kp(rig):
    """10 rad/s sensor noise: voltage jitter ~ Kp * 10 = 0.5 V, true speed stays within 2%."""
    rec = rig.run(duration=3.0, events=[at(1.0, faults=Fault.SENSOR_NOISE, sensor_noise=10.0)])
    t_on = rec.changed_at("fault_flags", after=0.5)
    m = rec.mask(t_on + 0.3, 3.0)

    v_jitter = rec.ch["v_cmd"][m].std()
    worst = abs(rec.ch["omega_rad_s"][m] - 500.0).max()

    assert 0.35 < v_jitter < 0.65, f"voltage jitter {v_jitter:.2f} V (expected ~0.5)"
    assert worst < 10, f"true speed strayed {worst:.1f} rad/s from setpoint"


# ------------------------------------------------- requirements not met yet (exercises)


@pytest.mark.xfail(
    strict=True,
    reason="Bumpless Ki changes not implemented in PIController yet (roadmap exercise)",
)
def test_changing_ki_does_not_kick_the_output(rig):
    """Changing Ki at steady state must not move the voltage by more than 0.5 V."""
    rec = rig.run(duration=2.5, events=[at(1.0, ki=1.0)])
    t_ki = rec.changed_at("ki", after=0.5)

    v_before = rec.mean_in("v_cmd", t_ki - 0.2, t_ki - 0.01)
    kick = rec.max_in("v_cmd", t_ki, t_ki + 0.05) - v_before

    assert abs(kick) < 0.5, f"output kicked {kick:+.2f} V when Ki changed"


@pytest.mark.xfail(
    strict=True,
    reason=(
        "Anti-windup only knows the nominal 12 V limit; the controller isn't told the "
        "real supply voltage yet (roadmap exercise)"
    ),
)
def test_no_windup_overshoot_after_supply_sag(rig):
    """2 s supply sag to 4 V at 500 rad/s: overshoot after recovery under 3%."""
    rec = rig.run(
        duration=4.5,
        events=[
            at(1.0, faults=Fault.SUPPLY_SAG, supply_v=4.0),
            at(3.0, faults=Fault(0)),
        ],
    )
    t_back = rec.changed_at("fault_flags", after=2.0)
    peak = rec.max_in("omega_rad_s", t_back, t_back + 1.0)

    assert peak < 500 * 1.03, f"overshot to {peak:.0f} rad/s ({100 * (peak / 500 - 1):.1f}%)"


@pytest.mark.xfail(
    strict=True,
    reason="No sensor plausibility check: a frozen speed reading isn't detected (roadmap exercise)",
)
def test_frozen_sensor_is_detected_and_made_safe(rig):
    """Frozen speed sensor, then a load hits: within 0.5 s of the load the system must
    either still hold speed within 10%, or have gone safe (0 V applied)."""
    rec = rig.run(
        duration=3.5,
        events=[at(1.0, faults=Fault.SENSOR_FREEZE), at(1.5, load=0.02)],
        start=RigState(),
    )
    t_load = rec.changed_at("t_load_nm", after=1.2)
    t_check = t_load + 0.5
    speed = rec.value_at("omega_rad_s", t_check)
    volts = rec.value_at("v_applied", t_check)

    holding = abs(speed - 500) < 50
    safe = abs(volts) < 1e-9
    assert holding or safe, f"at {t_check:.2f} s: {speed:.0f} rad/s with {volts:.2f} V applied"
