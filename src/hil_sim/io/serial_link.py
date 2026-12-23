"""Serial backend for the controller link (PIL: the controller runs on a board).

Wire format: each message is one frame (io/framing.py: CRC-16 + COBS + 0x00).
Inside the frame, the first byte says what kind of message it is. All numbers
are little-endian; floats are float32, because
  * at 2 Mbaud the link moves ~200 bytes per ms, and a tick is 1 ms, and
  * the ESP32's FPU is single precision (double math there is slow software).

    SENSOR   plant -> board   type 0x01, seq (u32), t_s, omega, i_a, v_bus (f32)
    COMMAND  board -> plant   type 0x02, seq it answers (u32), v_cmd, setpoint,
                              kp, ki (f32), status (u8, see link.STATUS_*)
    PARAMS   plant -> board   type 0x03, setpoint, kp, ki (f32)

On the wire: SENSOR 21 B payload -> 25 B framed (~0.13 ms at 2 Mbaud);
COMMAND 22 B -> 26 B. The firmware must use exactly these layouts.

Opening a real serial port toggles its DTR/RTS lines, and on most ESP32 boards
those are wired to reset the chip. The port is opened with both held low so
the board is not reset just because the plant started. If it does reset, its
boot log arrives as garbage and the frame reader resyncs on its own.
"""

from __future__ import annotations

import socket
import struct

from hil_sim.io.framing import FrameReader, encode_frame
from hil_sim.io.link import Command

MSG_SENSOR = 0x01
MSG_COMMAND = 0x02
MSG_PARAMS = 0x03

SER_SENSOR = struct.Struct("<BIffff")
SER_COMMAND = struct.Struct("<BIffffB")
SER_PARAMS = struct.Struct("<Bfff")

# 2 Mbaud: exact for the ESP32-S3 UART (80 MHz / 40) and the CH343 (48 MHz / 24).
# At 921600 the round trip through the controller was ~0.8 ms, too tight for a 1 ms
# tick (~30% of replies a tick late in the plant); at 2 Mbaud it's ~0.2% (notes 8l).
DEFAULT_BAUD = 2_000_000
READ_CHUNK = 4096  # max bytes taken from the port per poll (~20 ms of data at 2 Mbaud)


def open_serial_port(url: str, baud: int = DEFAULT_BAUD):
    """Open a serial port by name (COM5, /dev/ttyUSB0) or pyserial URL (socket://, loop://).

    Non-blocking reads (timeout=0): read() returns whatever has arrived, at once.
    """
    import serial  # pyserial; imported here so SIL works without it installed

    # Non-blocking writes on real ports: on Windows a blocking write waits until the
    # whole USB transfer has completed, which cost ~0.4 ms of every 1 ms tick.
    # socket:// (the fake board) keeps blocking writes: they're instant on localhost.
    write_timeout = None if "://" in url else 0
    port = serial.serial_for_url(
        url, do_not_open=True, baudrate=baud, timeout=0, write_timeout=write_timeout
    )
    port.dtr = False  # don't reset the ESP32 on open (see module docstring)
    port.rts = False
    port.open()
    # socket:// (the fake board) is TCP underneath. Turn off Nagle's algorithm,
    # which would hold back small writes to batch them: ms of added latency.
    sock = getattr(port, "_socket", None)
    if isinstance(sock, socket.socket):
        sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
    return port


class SerialControllerLink:
    """Controller link over a framed serial byte stream."""

    forwards_params = True  # the board only has this link, so the plant passes params on

    def __init__(self, url: str = "", baud: int = DEFAULT_BAUD, port=None) -> None:
        self.port = port if port is not None else open_serial_port(url, baud)
        self.reader = FrameReader()
        self.unexpected_frames = 0  # valid frames that weren't a COMMAND

    def send_sensor(self, seq: int, t_s: float, omega: float, i_a: float, v_bus: float) -> None:
        self.port.write(encode_frame(SER_SENSOR.pack(MSG_SENSOR, seq, t_s, omega, i_a, v_bus)))

    def poll_command(self) -> Command | None:
        # With timeout=0, read(n) returns at once with whatever has arrived (up to n).
        # Don't size it with port.in_waiting: on socket:// that only says 0 or 1
        # ("something is there"), which would read one byte per tick and fall behind.
        data = self.port.read(READ_CHUNK)
        if not data:
            return None
        latest = None
        for payload in self.reader.feed(data):
            if len(payload) == SER_COMMAND.size and payload[0] == MSG_COMMAND:
                _, *fields = SER_COMMAND.unpack(payload)
                latest = Command(*fields)  # keep only the newest, like UDP recv_latest
            else:
                self.unexpected_frames += 1
        return latest

    def send_params(self, setpoint: float, kp: float, ki: float) -> None:
        self.port.write(encode_frame(SER_PARAMS.pack(MSG_PARAMS, setpoint, kp, ki)))

    def stats(self) -> dict[str, int]:
        return {
            "link_good_frames": self.reader.good_frames,
            "link_bad_frames": self.reader.bad_frames,
            "link_unexpected_frames": self.unexpected_frames,
        }

    def close(self) -> None:
        self.port.close()
