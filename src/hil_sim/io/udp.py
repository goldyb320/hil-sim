"""UDP link between the plant process and the controller process.

This is the first piece of the I/O layer: the plant and controller only ever
exchange these fixed-size binary messages, never Python objects or shared
state. Later, a real board replaces the controller process and the same kind
of messages travel over serial or CAN instead of UDP.

Message formats (little-endian, fixed size):
    SENSOR   plant -> controller   seq (uint32), t_s, omega_rad_s (speed reading),
                                   i_a (motor current reading), v_bus (supply
                                   voltage the power stage can deliver) (float64 each)
    COMMAND  controller -> plant   seq it answers (uint32), v_cmd, and the
                                   controller's active setpoint_rad_s, kp, ki
                                   (float64 each), echoed so the plant can log
                                   and report what the controller is really using
    TELEMETRY plant -> dashboard   seq (uint32), t_s, omega_rad_s (true),
                                   omega_meas_rad_s (what the controller was sent),
                                   i_a, v_cmd, v_applied, t_load_nm,
                                   setpoint_rad_s, kp, ki (float64 each),
                                   cmd_age_ticks (int32, -1 = none yet),
                                   watchdog_tripped (uint8), fault_flags (uint8)
    CTRL_PARAMS dashboard -> controller   setpoint_rad_s, kp, ki (float64 each)
    PLANT_PARAMS dashboard -> plant       load_override (uint8, 0 = use the
                                          scripted load), t_load_nm (float64),
                                          fault_flags (uint8, see Fault),
                                          sensor_offset_rad_s, sensor_noise_rad_s,
                                          sensor_loss_frac, supply_v (float64 each)

Parameter messages carry the complete desired state, not a change ("set Kp to
0.1", not "raise Kp"). The dashboard resends them several times a second, so a
lost packet is healed by the next one and a receiver that starts late catches up.

UDP is fire-and-forget: packets can be late, dropped, or (rarely) reordered,
and nothing tells you. Each message carries a sequence number so the receiver
can measure how old the data it's using is.
"""

import socket
import struct
from enum import IntFlag

SENSOR = struct.Struct("<Idddd")
COMMAND = struct.Struct("<Idddd")
TELEMETRY = struct.Struct("<IddddddddddiBB")
CTRL_PARAMS = struct.Struct("<ddd")
PLANT_PARAMS = struct.Struct("<BdBdddd")


class Fault(IntFlag):
    """Faults the plant (the simulator) can inject, as bits in fault_flags.

    Sensor faults change what the controller is told; link faults change what
    gets through; the supply fault changes what the power stage can deliver.
    """

    SENSOR_FREEZE = 1  # speed reading stuck at its value when the fault started
    SENSOR_OFFSET = 2  # speed reading = true speed + sensor_offset_rad_s
    SENSOR_NOISE = 4  # speed reading + Gaussian noise, std sensor_noise_rad_s
    SENSOR_LOSS = 8  # each sensor packet dropped with probability sensor_loss_frac
    CMD_LINK_CUT = 16  # controller commands no longer reach the power stage
    SUPPLY_SAG = 32  # power stage can only deliver +/- supply_v


class UdpEndpoint:
    def __init__(self, local_port: int, remote_port: int, host: str = "127.0.0.1") -> None:
        self.remote = (host, remote_port)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        # Windows quirk: if the other process isn't running yet, sending to its
        # port makes the *next* recv raise ConnectionResetError. Turn that off.
        if hasattr(socket, "SIO_UDP_CONNRESET"):
            self.sock.ioctl(socket.SIO_UDP_CONNRESET, False)
        self.sock.bind((host, local_port))

    def send(self, data: bytes) -> None:
        self.sock.sendto(data, self.remote)

    def recv(self, timeout_s: float) -> bytes | None:
        """Wait up to timeout_s for one packet. None if nothing arrived."""
        self.sock.settimeout(timeout_s)
        try:
            data, _ = self.sock.recvfrom(64)
            return data
        except (TimeoutError, ConnectionResetError):
            return None

    def recv_latest(self) -> bytes | None:
        """Never blocks: drain every waiting packet and return only the newest.

        The real-time loop must never wait on the network, and only the most
        recent command matters; older ones are already stale.
        """
        self.sock.setblocking(False)
        latest = None
        while True:
            try:
                latest, _ = self.sock.recvfrom(64)
            except (BlockingIOError, ConnectionResetError):
                return latest

    def close(self) -> None:
        self.sock.close()


class UdpSender:
    """Send-only endpoint, for one-way streams such as telemetry.

    Nothing listening is fine: the packets are simply dropped, and the sender
    never waits. That is what lets the plant stream telemetry every tick
    without caring whether a dashboard is open.
    """

    def __init__(self, remote_port: int, host: str = "127.0.0.1") -> None:
        self.remote = (host, remote_port)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setblocking(False)

    def send(self, data: bytes) -> None:
        try:
            self.sock.sendto(data, self.remote)
        except (BlockingIOError, ConnectionResetError, OSError):
            pass  # a dropped telemetry packet must never stall the real-time loop

    def close(self) -> None:
        self.sock.close()


class UdpReceiver:
    """Receive-only endpoint that never blocks, for parameter/control messages.

    poll_latest() drains everything waiting and returns only the newest packet
    of the expected size (or None). Safe to call from inside a real-time loop.
    """

    def __init__(self, local_port: int, size: int, host: str = "127.0.0.1") -> None:
        self.size = size
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        if hasattr(socket, "SIO_UDP_CONNRESET"):
            self.sock.ioctl(socket.SIO_UDP_CONNRESET, False)
        self.sock.bind((host, local_port))
        self.sock.setblocking(False)

    def poll_latest(self) -> bytes | None:
        latest = None
        while True:
            try:
                data, _ = self.sock.recvfrom(256)
            except (BlockingIOError, ConnectionResetError):
                return latest
            if len(data) == self.size:
                latest = data

    def close(self) -> None:
        self.sock.close()
