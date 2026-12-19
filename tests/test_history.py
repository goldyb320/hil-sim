import math

import numpy as np

from hil_sim.history import RunHistory, thin

FIELDS = ("t_s", "omega_rad_s")


def filled(n: int, capacity: int | None = None) -> RunHistory:
    h = RunHistory(FIELDS, capacity or n)
    for k in range(n):
        h.append((k * 0.001, float(k)))
    return h


def test_view_returns_only_the_requested_time_range():
    h = filled(10_000)  # 10 s at 1 kHz
    _, full = h.view(2.0, 3.0)
    assert math.isclose(full["t_s"][0], 2.0)
    assert math.isclose(full["t_s"][-1], 3.0)
    assert len(full["t_s"]) == 1001


def test_thinning_caps_points_but_keeps_extremes():
    t = np.arange(100_000) * 0.001
    y = np.zeros_like(t)
    y[54_321] = 99.0  # one spike that naive every-Nth-sample thinning would miss
    out = thin({"t_s": t, "omega_rad_s": y}, max_points=1500)
    assert len(out["t_s"]) <= 1500
    assert len(out["t_s"]) == len(out["omega_rad_s"])
    assert out["omega_rad_s"].max() == 99.0


def test_small_ranges_are_not_thinned():
    h = filled(500)
    shown, full = h.view(0.0, 1.0, max_points=1500)
    assert len(shown["t_s"]) == len(full["t_s"]) == 500


def test_full_buffer_drops_oldest_half_and_keeps_recording():
    h = filled(1000, capacity=1000)
    h.append((1.0, 1000.0))
    assert h.count == 501
    assert math.isclose(h.t_first, 0.5)
    assert math.isclose(h.t_last, 1.0)


def test_clear_starts_a_new_run():
    h = filled(100)
    h.clear()
    assert h.count == 0
    assert math.isnan(h.t_last)
