"""SIL controller side: the PI controller as its own process.

Waits for SENSOR packets from sil_plant.py, runs one PI update per packet, and
sends a COMMAND back carrying the sequence number it is answering. It has no
clock of its own: it reacts to measurements, like an interrupt-driven
controller on an MCU.

Each SENSOR packet carries three measurements: speed (omega), motor current
(i_a) and the bus voltage the power stage can actually deliver (v_bus).

Live parameters (Milestone 3, step 2): the dashboard can send CTRL_PARAMS
(setpoint, Kp, Ki) to --param-port at any time. After each control update the
controller checks for one without waiting, and applies the newest. Every
COMMAND echoes the setpoint and gains actually in use, so the plant can log
them and the dashboard can confirm a change really took effect.

Start this FIRST, in its own terminal, then start sil_plant.py in another.

Usage:
    python scripts/sil_controller.py
    python scripts/sil_controller.py --setpoint 800 --kp 0.05 --ki 0.5
"""

import argparse

from hil_sim.control.pi_controller import PIController
from hil_sim.control.plausibility import SensorPlausibility
from hil_sim.io.udp import COMMAND, CTRL_PARAMS, SENSOR, UdpEndpoint, UdpReceiver


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--setpoint", type=float, default=500.0, help="initial speed setpoint [rad/s]")
    ap.add_argument("--kp", type=float, default=0.05, help="initial proportional gain")
    ap.add_argument("--ki", type=float, default=0.5, help="initial integral gain")
    ap.add_argument("--ctrl-hz", type=float, default=1000.0, help="expected update rate [Hz]")
    ap.add_argument("--port", type=int, default=5006, help="port this process listens on")
    ap.add_argument("--plant-port", type=int, default=5005, help="port the plant listens on")
    ap.add_argument("--param-port", type=int, default=5008, help="port for live parameters")
    args = ap.parse_args()

    dt = 1.0 / args.ctrl_hz
    setpoint = args.setpoint
    ctrl = PIController(kp=args.kp, ki=args.ki, output_min=-12.0, output_max=12.0)
    detector = SensorPlausibility()
    v_prev = 0.0
    link = UdpEndpoint(local_port=args.port, remote_port=args.plant_port)
    params = UdpReceiver(local_port=args.param_port, size=CTRL_PARAMS.size)

    print(
        f"controller: setpoint {setpoint:g} rad/s, Kp {ctrl.kp:g}, Ki {ctrl.ki:g}; "
        f"waiting for plant on port {args.port} ..."
    )
    count = 0
    while True:
        data = link.recv(timeout_s=1.0 if count else 60.0)
        if data is None:
            break  # plant stopped (or never started)
        seq, _t_s, omega, i_a, v_bus = SENSOR.unpack(data)
        ctrl.output_min = -v_bus
        ctrl.output_max = v_bus

        faulted = detector.check(v_prev, i_a, omega)

        v = ctrl.update(setpoint, omega, dt)

        if faulted:
            v = 0.0
        v_prev = v

        link.send(COMMAND.pack(seq, v, setpoint, ctrl.kp, ctrl.ki))
        count += 1

        # Live parameters: never wait for them, just take the newest if one arrived.
        # Applied after replying, so checking for them adds no delay to this command.
        new = params.poll_latest()
        if new is not None:
            new_setpoint, new_kp, new_ki = CTRL_PARAMS.unpack(new)
            if (new_setpoint, new_kp, new_ki) != (setpoint, ctrl.kp, ctrl.ki):
                print(
                    f"controller: params changed -> setpoint {new_setpoint:g}, "
                    f"Kp {new_kp:g}, Ki {new_ki:g}"
                )
            setpoint, ctrl.kp, ctrl.ki = new_setpoint, new_kp, new_ki
    link.close()
    params.close()
    print(f"controller: plant went quiet, exiting after {count} updates")


if __name__ == "__main__":
    main()
