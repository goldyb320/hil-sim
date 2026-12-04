"""Milestone 2, step 3 (controller side): the PI controller as its own process.

Waits for SENSOR packets from sil_plant.py, runs one PI update per packet, and
sends a COMMAND back carrying the sequence number it is answering. It has no
clock of its own: it reacts to measurements, like an interrupt-driven
controller on an MCU.

Start this FIRST, in its own terminal, then start sil_plant.py in another.

Usage:
    python scripts/sil_controller.py
    python scripts/sil_controller.py --setpoint 800 --kp 0.05 --ki 0.5
"""

import argparse

from hil_sim.control.pi_controller import PIController
from hil_sim.io.udp import COMMAND, SENSOR, UdpEndpoint


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--setpoint", type=float, default=500.0, help="speed setpoint [rad/s]")
    ap.add_argument("--kp", type=float, default=0.05)
    ap.add_argument("--ki", type=float, default=0.5)
    ap.add_argument("--ctrl-hz", type=float, default=1000.0, help="expected update rate [Hz]")
    ap.add_argument("--port", type=int, default=5006, help="port this process listens on")
    ap.add_argument("--plant-port", type=int, default=5005, help="port the plant listens on")
    args = ap.parse_args()

    dt = 1.0 / args.ctrl_hz
    ctrl = PIController(kp=args.kp, ki=args.ki, output_min=-12.0, output_max=12.0)
    link = UdpEndpoint(local_port=args.port, remote_port=args.plant_port)

    print(
        f"controller: setpoint {args.setpoint:g} rad/s, waiting for plant on port {args.port} ..."
    )
    count = 0
    while True:
        data = link.recv(timeout_s=1.0 if count else 60.0)
        if data is None:
            break  # plant stopped (or never started)
        seq, _t_s, omega = SENSOR.unpack(data)
        v = ctrl.update(args.setpoint, omega, dt)
        link.send(COMMAND.pack(seq, v))
        count += 1
    link.close()
    print(f"controller: plant went quiet, exiting after {count} updates")


if __name__ == "__main__":
    main()
