from hil_sim.axes import AutoRange


def test_flat_data_still_gets_the_minimum_span_centered_on_it():
    ax = AutoRange(min_span=50)
    lo, hi = ax.update(500.0, 500.0)
    assert hi - lo == 50
    assert lo < 500.0 < hi


def test_tiny_wiggle_never_zooms_below_minimum_span():
    ax = AutoRange(min_span=50)
    for _ in range(1000):
        lo, hi = ax.update(499.999, 500.001)
    assert hi - lo >= 50 - 1e-9
    assert lo < 499.999 and hi > 500.001


def test_grows_immediately_when_data_needs_more_room():
    ax = AutoRange(min_span=50)
    ax.update(500.0, 500.0)
    lo, hi = ax.update(300.0, 800.0)
    assert lo <= 300.0 and hi >= 800.0


def test_shrinks_gradually_after_a_big_excursion():
    ax = AutoRange(min_span=50)
    ax.update(300.0, 800.0)
    first = ax.update(500.0, 500.0)
    assert first[1] - first[0] > 400  # one frame later: still wide
    for _ in range(200):
        lo, hi = ax.update(500.0, 500.0)
    assert abs((hi - lo) - 50) < 1.0  # eventually settles to the minimum span
    assert lo < 500.0 < hi
