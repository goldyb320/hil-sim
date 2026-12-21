"""The controller link: how the plant talks to whatever runs the controller.

The plant only ever does three things with the controller:
    send_sensor(...)   send this tick's measurements
    poll_command()     newest command that has arrived (never waits)
    send_params(...)   pass on setpoint/gains from the dashboard (PIL only)

Each backend does those over a different wire:
    UdpControllerLink     SIL: sil_controller.py on this laptop, UDP (io/udp.py)
    SerialControllerLink  PIL: a board on a serial port, framed (io/serial_link.py);
                          also the fake board, through pyserial's socket:// URL

The plant picks one with --link and never needs to know which it got. That is
the point of this layer: the same plant, dashboard and scenarios test a Python
controller or a real MCU.
"""

from __future__ import annotations

from typing import NamedTuple, Protocol

from hil_sim.io.udp import COMMAND, SENSOR, UdpEndpoint


class Command(NamedTuple):
    """One controller reply, whatever wire it came over."""

    seq: int  # sequence number of the SENSOR message it answers
    v_cmd: float
    setpoint: float  # setpoint and gains the controller is actually using (echoed)
    kp: float
    ki: float
    status: int = 0  # controller status bits (see STATUS_SENSOR_FAULT)


STATUS_SENSOR_FAULT = 0x01  # controller has latched a sensor plausibility fault


class ControllerLink(Protocol):
    forwards_params: bool  # True if the plant must pass dashboard params on (PIL)

    def send_sensor(self, seq: int, t_s: float, omega: float, i_a: float, v_bus: float) -> None:
        """Send one tick's measurements. Must not block for long."""
        ...

    def poll_command(self) -> Command | None:
        """Newest command received since the last call, or None. Never waits."""
        ...

    def send_params(self, setpoint: float, kp: float, ki: float) -> None:
        """Forward the desired setpoint and gains to the controller."""
        ...

    def stats(self) -> dict[str, int]:
        """Link health counters for the run summary (empty if the link has none)."""
        ...

    def close(self) -> None: ...


class UdpControllerLink:
    """SIL backend: the existing UDP messages, unchanged (sil_controller.py speaks these)."""

    forwards_params = False  # the dashboard sends params to sil_controller.py directly

    def __init__(self, local_port: int, remote_port: int) -> None:
        self._ep = UdpEndpoint(local_port=local_port, remote_port=remote_port)

    def send_sensor(self, seq: int, t_s: float, omega: float, i_a: float, v_bus: float) -> None:
        self._ep.send(SENSOR.pack(seq, t_s, omega, i_a, v_bus))

    def poll_command(self) -> Command | None:
        data = self._ep.recv_latest()
        if data is None or len(data) != COMMAND.size:
            return None
        return Command(*COMMAND.unpack(data))

    def send_params(self, setpoint: float, kp: float, ki: float) -> None:
        raise NotImplementedError("in SIL the dashboard sends params to the controller directly")

    def stats(self) -> dict[str, int]:
        return {}

    def close(self) -> None:
        self._ep.close()
