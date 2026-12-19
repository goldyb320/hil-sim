"""Fault injection in the signal path between the plant and the controller.

In a real HIL rig the simulator sits between the device under test and the
(simulated) world, so it controls every signal the controller sees and every
command it sends. That is where faults belong: the plant model stays honest
physics, the controller stays unaware, and the injector corrupts the signals
in between, exactly like a loose connector, a noisy sensor or a sagging supply.

Three places a fault can act, matching the three calls below:
    sensor path   what speed reading (if any) the controller receives
    command path  whether the controller's command reaches the power stage
    power stage   how much voltage the power stage can actually deliver

Real-time note: every call here is a few arithmetic operations and one random
number. Nothing allocates, blocks or does I/O, so it is safe inside the tick.
"""

import random
from dataclasses import dataclass, field

from hil_sim.io.udp import Fault


@dataclass
class FaultSettings:
    """The desired fault state, as sent by the dashboard."""

    flags: Fault = Fault(0)
    sensor_offset_rad_s: float = 0.0
    sensor_noise_rad_s: float = 0.0  # standard deviation
    sensor_loss_frac: float = 0.0  # 0..1
    supply_v: float = 12.0


@dataclass
class FaultInjector:
    settings: FaultSettings = field(default_factory=FaultSettings)
    seed: int | None = None
    _frozen_value: float | None = None
    _rng: random.Random = field(init=False)

    def __post_init__(self) -> None:
        self._rng = random.Random(self.seed)

    def update(self, settings: FaultSettings) -> None:
        """Apply new settings. Turning the freeze on (again) captures a fresh value."""
        if not (settings.flags & Fault.SENSOR_FREEZE):
            self._frozen_value = None
        self.settings = settings

    @property
    def flags(self) -> Fault:
        return self.settings.flags

    def sensor(self, true_speed: float) -> float | None:
        """The speed reading to send the controller, or None to drop the packet."""
        s = self.settings
        if s.flags & Fault.SENSOR_LOSS and self._rng.random() < s.sensor_loss_frac:
            return None
        if s.flags & Fault.SENSOR_FREEZE:
            if self._frozen_value is None:
                self._frozen_value = true_speed  # stuck at the reading when it froze
            reading = self._frozen_value
        else:
            reading = true_speed
        if s.flags & Fault.SENSOR_OFFSET:
            reading += s.sensor_offset_rad_s
        if s.flags & Fault.SENSOR_NOISE and s.sensor_noise_rad_s > 0:
            reading += self._rng.gauss(0.0, s.sensor_noise_rad_s)
        return reading

    def command_passes(self) -> bool:
        """False while the command link is cut: commands are lost on the way."""
        return not (self.settings.flags & Fault.CMD_LINK_CUT)

    def bus_voltage(self, nominal_v: float) -> float:
        """What a bus-voltage sensor reads: the sagged supply during SUPPLY_SAG."""
        if self.settings.flags & Fault.SUPPLY_SAG:
            return min(nominal_v, max(0.0, self.settings.supply_v))
        return nominal_v

    def limit_voltage(self, v: float) -> float:
        """What the power stage can actually deliver from the command it was given."""
        if self.settings.flags & Fault.SUPPLY_SAG:
            limit = max(0.0, self.settings.supply_v)
            return min(max(v, -limit), limit)
        return v
