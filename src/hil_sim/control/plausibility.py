"""Sensor plausibility check: does the speed reading agree with voltage and current?

A DC motor obeys (ignoring the small L*di/dt term):

    v_applied = R * i_a + Ke * omega

If the speed sensor is honest, the residual

    r = v_applied - R * i_a - Ke * omega_meas

stays near 0 V. A frozen or wrong speed reading breaks the balance
(e.g. frozen at 500 rad/s under load: r is about -2 V).

The check only trips if |r| stays above threshold for hold_ticks in a row,
so brief transients (startup, setpoint steps) don't cause false alarms.
Once tripped it latches: it stays faulted until reset() is called.
"""

from dataclasses import dataclass, field


@dataclass
class SensorPlausibility:
    # Motor model (must match the real motor; here, the plant's defaults)
    r_ohm: float = 1.0
    ke_v_s_rad: float = 0.01
    # Detection tuning
    threshold_v: float = 0.5
    hold_ticks: int = 20

    # Internal state (not constructor arguments)
    bad_ticks: int = field(default=0, init=False)
    faulted: bool = field(default=False, init=False)
    residual_v: float = field(default=0.0, init=False)  # last residual, for debugging

    def check(self, v_applied: float, i_a: float, omega_meas: float) -> bool:
        """Run one tick of the check. Returns True if the sensor is faulted."""

        self.residual_v = v_applied - self.r_ohm * i_a - self.ke_v_s_rad * omega_meas

        if abs(self.residual_v) > self.threshold_v:
            self.bad_ticks += 1
        else:
            self.bad_ticks = 0

        # (never set it back to False here)

        if self.bad_ticks >= self.hold_ticks:
            self.faulted = True

        return self.faulted

    def reset(self) -> None:
        """Clear the fault and the counter"""
        print("controller: speed sensor implausible, output disabled")
        self.bad_ticks = 0
        self.faulted = False
