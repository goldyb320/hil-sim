"""Unit tests for the speed-sensor plausibility check.

Hand calculation (R = 1.0 ohm, Ke = 0.01 V*s/rad):
  healthy: 7.05 - 1.0*2.05 - 0.01*500 =  0.0 V
  frozen:  5.05 - 1.0*2.05 - 0.01*500 = -2.0 V
  high:    9.05 - 1.0*2.05 - 0.01*500 = +2.0 V
"""

import pytest

from hil_sim.control.plausibility import SensorPlausibility

HEALTHY = (7.05, 2.05, 500.0)  # (v_applied, i_a, omega_meas)
FROZEN = (5.05, 2.05, 500.0)
HIGH = (9.05, 2.05, 500.0)


def test_residual_matches_hand_calculation():
    d = SensorPlausibility()
    d.check(*HEALTHY)
    assert d.residual_v == pytest.approx(0.0, abs=1e-9)
    d.check(*FROZEN)
    assert d.residual_v == pytest.approx(-2.0)


def test_healthy_readings_never_fault():
    d = SensorPlausibility()
    for _ in range(1000):
        assert not d.check(*HEALTHY)


def test_faults_after_exactly_hold_ticks():
    d = SensorPlausibility(hold_ticks=20)
    for _ in range(19):
        assert not d.check(*FROZEN)
    assert d.check(*FROZEN)


def test_positive_residual_also_faults():
    d = SensorPlausibility(hold_ticks=20)
    for _ in range(20):
        d.check(*HIGH)
    assert d.faulted


def test_one_good_tick_resets_the_count():
    # 10 bad + 1 good + 10 bad = 20 bad ticks total, but never 20 in a row.
    d = SensorPlausibility(hold_ticks=20)
    for _ in range(10):
        d.check(*FROZEN)
    d.check(*HEALTHY)
    for _ in range(10):
        assert not d.check(*FROZEN)


def test_fault_latches_until_reset():
    d = SensorPlausibility(hold_ticks=20)
    for _ in range(20):
        d.check(*FROZEN)
    assert d.faulted
    for _ in range(100):
        assert d.check(*HEALTHY)  # still faulted: healthy numbers don't clear it
    d.reset()
    assert not d.faulted
    assert d.bad_ticks == 0
    assert not d.check(*HEALTHY)
