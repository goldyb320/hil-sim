"""Tests for the controller link layer (UDP and serial backends).

The serial tests use pyserial's loop:// port: everything written to it comes
back out, so the test can play the board's side by writing frames into it.
"""

import time

import pytest

from hil_sim.io.framing import decode_frame, encode_frame
from hil_sim.io.link import STATUS_SENSOR_FAULT, Command, UdpControllerLink
from hil_sim.io.serial_link import (
    MSG_COMMAND,
    MSG_SENSOR,
    SER_COMMAND,
    SER_PARAMS,
    SER_SENSOR,
    SerialControllerLink,
    open_serial_port,
)
from hil_sim.io.udp import COMMAND, SENSOR, UdpEndpoint

pytest.importorskip("serial")


def command_frame(seq, v, setpoint=500.0, kp=0.05, ki=0.5, status=0):
    return encode_frame(SER_COMMAND.pack(MSG_COMMAND, seq, v, setpoint, kp, ki, status))


@pytest.fixture
def loop_link():
    link = SerialControllerLink(port=open_serial_port("loop://"))
    yield link
    link.close()


# ---------------------------------------------------------------- wire format


def test_serial_message_sizes_match_the_documented_layout():
    # The firmware must use exactly these sizes; changing them breaks the board.
    assert SER_SENSOR.size == 21
    assert SER_COMMAND.size == 22
    assert SER_PARAMS.size == 13
    assert len(encode_frame(bytes(SER_SENSOR.size))) <= 25


# ---------------------------------------------------------------- serial link


def test_poll_returns_none_when_nothing_arrived(loop_link):
    assert loop_link.poll_command() is None


def test_poll_decodes_a_command(loop_link):
    loop_link.port.write(command_frame(7, 3.25, status=STATUS_SENSOR_FAULT))
    cmd = loop_link.poll_command()
    assert cmd == Command(7, 3.25, 500.0, pytest.approx(0.05), 0.5, STATUS_SENSOR_FAULT)


def test_poll_keeps_only_the_newest_command(loop_link):
    for seq in range(5):
        loop_link.port.write(command_frame(seq, float(seq)))
    assert loop_link.poll_command().seq == 4
    assert loop_link.poll_command() is None


def test_command_split_across_polls_is_reassembled(loop_link):
    frame = command_frame(3, 1.5)
    loop_link.port.write(frame[:10])
    assert loop_link.poll_command() is None
    loop_link.port.write(frame[10:])
    assert loop_link.poll_command().seq == 3


def test_corrupted_command_is_dropped_and_counted(loop_link):
    bad = bytearray(command_frame(1, 9.0))
    bad[5] ^= 0x10
    loop_link.port.write(bytes(bad) + command_frame(2, 2.0))
    assert loop_link.poll_command().seq == 2
    assert loop_link.stats()["link_bad_frames"] == 1


def test_sensor_and_params_go_out_framed(loop_link):
    # loop:// echoes what the link sends; they aren't COMMANDs, so they count as unexpected.
    loop_link.send_sensor(42, 0.042, 500.0, 2.05, 12.0)
    loop_link.send_params(800.0, 0.05, 0.5)
    assert loop_link.poll_command() is None
    assert loop_link.stats()["link_good_frames"] == 2
    assert loop_link.stats()["link_unexpected_frames"] == 2


def test_sensor_payload_layout():
    link = SerialControllerLink(port=open_serial_port("loop://"))
    link.send_sensor(42, 0.5, 500.0, 2.0, 12.0)
    wire = link.port.read(100)
    link.close()
    payload = decode_frame(wire[:-1])
    assert SER_SENSOR.unpack(payload) == (MSG_SENSOR, 42, 0.5, 500.0, 2.0, 12.0)


# ---------------------------------------------------------------- UDP link


def test_udp_link_speaks_the_existing_sil_messages():
    link = UdpControllerLink(local_port=5045, remote_port=5046)
    ctrl = UdpEndpoint(local_port=5046, remote_port=5045)
    try:
        link.send_sensor(9, 0.009, 501.0, 2.0, 12.0)
        assert SENSOR.unpack(ctrl.recv(timeout_s=1.0)) == (9, 0.009, 501.0, 2.0, 12.0)
        ctrl.send(COMMAND.pack(9, 6.5, 500.0, 0.05, 0.5))
        deadline = time.monotonic() + 1.0
        cmd = None
        while cmd is None and time.monotonic() < deadline:
            cmd = link.poll_command()
        assert cmd == Command(9, 6.5, 500.0, 0.05, 0.5)
        assert not link.forwards_params
        assert link.stats() == {}
    finally:
        link.close()
        ctrl.close()
