from hil_sim.control.pi_controller import PIController


def make() -> PIController:
    return PIController(kp=0.02, ki=0.5, output_min=-12.0, output_max=12.0)


def test_zero_error_gives_zero_output():
    c = make()
    assert c.update(setpoint=100.0, measurement=100.0, dt_s=0.001) == 0.0
    assert c.integral == 0.0


def test_output_clamps_at_both_limits():
    c = make()
    assert c.update(setpoint=10_000.0, measurement=0.0, dt_s=0.001) == 12.0
    c.reset()
    assert c.update(setpoint=-10_000.0, measurement=0.0, dt_s=0.001) == -12.0


def test_integral_accumulates_error_times_dt():
    c = make()
    for _ in range(100):
        c.update(setpoint=10.0, measurement=0.0, dt_s=0.001)  # error 10, never saturates
    assert abs(c.integral - 100 * 10.0 * 0.001) < 1e-12


def test_saturation_freezes_integral_instead_of_resetting():
    c = make()
    for _ in range(10):
        c.update(setpoint=10.0, measurement=0.0, dt_s=0.001)
    stored = c.integral
    assert stored > 0

    out = c.update(setpoint=10_000.0, measurement=0.0, dt_s=0.001)
    assert out == 12.0
    assert c.integral == stored  # frozen: not zeroed, not grown


def test_integral_unwinds_when_error_reverses_while_saturated():
    c = make()
    c.integral = 100.0  # I term alone asks for 50 V, far past the limit
    before = c.integral
    out = c.update(setpoint=0.0, measurement=10.0, dt_s=0.001)  # overshoot: negative error
    assert out == 12.0
    assert c.integral < before  # allowed to shrink, pulling the output back down
