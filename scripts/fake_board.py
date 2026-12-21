"""Fake board: pretends to be the ESP32 running the controller, so the serial
path (framing, CRC, resync, the plant's --link serial) can be tested with no
hardware.

It speaks exactly the serial protocol the firmware will (io/serial_link.py),
over a TCP socket that pyserial opens like a serial port (socket:// URL), and
runs the same controller as sil_controller.py: PI with bus-voltage limits, plus
the sensor plausibility check. When the real board arrives it replaces this
script one-for-one: same plant command, a COM port instead of socket://.

--corrupt flips random bits in what it sends back, to watch the plant's CRC
check reject damaged frames (they show up as link_bad_frames in the summary).

Start this FIRST, then the plant in a second terminal:
    python scripts/fake_board.py
    python scripts/sil_plant.py --link serial --serial-port socket://localhost:5020 --no-plot

Usage:
    python scripts/fake_board.py --setpoint 800
    python scripts/fake_board.py --corrupt 0.001     # ~1 bit flipped per 1000 bytes sent
"""

import argparse
import random
import socket

from hil_sim.control.pi_controller import PIController
from hil_sim.control.plausibility import SensorPlausibility
from hil_sim.io.framing import FrameReader, encode_frame
from hil_sim.io.link import STATUS_SENSOR_FAULT
from hil_sim.io.serial_link import (
    MSG_COMMAND,
    MSG_PARAMS,
    MSG_SENSOR,
    SER_COMMAND,
    SER_PARAMS,
    SER_SENSOR,
)


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--tcp-port", type=int, default=5020, help="port the plant connects to")
    ap.add_argument("--setpoint", type=float, default=500.0, help="initial speed setpoint [rad/s]")
    ap.add_argument("--kp", type=float, default=0.05, help="initial proportional gain")
    ap.add_argument("--ki", type=float, default=0.5, help="initial integral gain")
    ap.add_argument("--ctrl-hz", type=float, default=1000.0, help="expected update rate [Hz]")
    ap.add_argument(
        "--corrupt", type=float, default=0.0, help="chance per sent byte of one bit flipping"
    )
    ap.add_argument("--seed", type=int, default=0, help="random seed for --corrupt")
    args = ap.parse_args()

    dt = 1.0 / args.ctrl_hz
    setpoint = args.setpoint
    ctrl = PIController(kp=args.kp, ki=args.ki, output_min=-12.0, output_max=12.0)
    detector = SensorPlausibility()
    v_prev = 0.0
    reader = FrameReader()
    rng = random.Random(args.seed)
    flipped = 0
    unexpected = 0

    server = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    server.bind(("127.0.0.1", args.tcp_port))
    server.listen(1)
    server.settimeout(60.0)
    print(
        f"fake board: setpoint {setpoint:g} rad/s, Kp {ctrl.kp:g}, Ki {ctrl.ki:g}; "
        f"waiting for plant on socket://localhost:{args.tcp_port} ..."
    )
    try:
        conn, _ = server.accept()
    except TimeoutError:
        print("fake board: no plant connected within 60 s, exiting")
        return
    server.close()
    conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
    conn.settimeout(1.0)

    count = 0
    while True:
        try:
            data = conn.recv(4096)
        except (TimeoutError, ConnectionResetError):
            break
        if not data:
            break  # plant closed the port

        for payload in reader.feed(data):
            kind = payload[0]
            if kind == MSG_SENSOR and len(payload) == SER_SENSOR.size:
                _, seq, _t_s, omega, i_a, v_bus = SER_SENSOR.unpack(payload)
                ctrl.output_min = -v_bus
                ctrl.output_max = v_bus
                faulted = detector.check(v_prev, i_a, omega)
                v = ctrl.update(setpoint, omega, dt)
                if faulted:
                    v = 0.0
                v_prev = v
                status = STATUS_SENSOR_FAULT if faulted else 0
                frame = bytearray(
                    encode_frame(
                        SER_COMMAND.pack(MSG_COMMAND, seq, v, setpoint, ctrl.kp, ctrl.ki, status)
                    )
                )
                if args.corrupt > 0:
                    for i in range(len(frame)):
                        if rng.random() < args.corrupt:
                            frame[i] ^= 1 << rng.randrange(8)
                            flipped += 1
                conn.sendall(frame)
                count += 1
            elif kind == MSG_PARAMS and len(payload) == SER_PARAMS.size:
                _, new_setpoint, new_kp, new_ki = SER_PARAMS.unpack(payload)
                if (new_setpoint, new_kp, new_ki) != (setpoint, ctrl.kp, ctrl.ki):
                    print(
                        f"fake board: params changed -> setpoint {new_setpoint:g}, "
                        f"Kp {new_kp:g}, Ki {new_ki:g}"
                    )
                setpoint, ctrl.kp, ctrl.ki = new_setpoint, new_kp, new_ki
            else:
                unexpected += 1
    conn.close()
    print(
        f"fake board: plant went quiet, exiting after {count} updates "
        f"(frames in: {reader.good_frames} good, {reader.bad_frames} bad, "
        f"{unexpected} unexpected; {flipped} bits flipped on the way out)"
    )


if __name__ == "__main__":
    main()
