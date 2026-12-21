"""Fixtures for the scenario suite: each test gets a fresh rig, named after the test."""

import warnings

import pytest
from rig import Rig

# The rig should keep real time; warn (don't fail) when it didn't, so a slow
# laptop is visible in the report without turning every scenario red.
OVERRUN_WARN_FRAC = 0.05


def pytest_addoption(parser: pytest.Parser) -> None:
    parser.addoption(
        "--link",
        choices=["udp", "fake"],
        default="udp",
        help="controller link: udp (sil_controller.py) or fake (fake_board.py over serial framing)",
    )


@pytest.fixture
def rig(request: pytest.FixtureRequest):
    r = Rig(request.node.name, link=request.config.getoption("--link"))
    yield r
    if r.last is not None:
        frac = r.last.overrun_frac()
        print(f"\n  log: {r.last.folder}  overruns {100 * frac:.1f}%")
        if frac > OVERRUN_WARN_FRAC:
            warnings.warn(
                f"{request.node.name}: {100 * frac:.0f}% of ticks overran; the rig was not "
                "keeping real time (results still valid in lockstep SIL, but timing is suspect)",
                stacklevel=1,
            )
