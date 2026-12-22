"""Test-bench harness: run the real SIL rig through a scripted timeline.

What a run does:
    1. starts sil_controller.py and sil_plant.py as separate processes, on their
       own ports (so a dashboard on the default ports can stay open),
    2. watches the plant's telemetry to know the simulation time,
    3. at each event's time, changes the desired setpoint/gains/load/faults and
       sends them the same way the dashboard does (full desired state, resent
       10 times a second),
    4. waits for the plant to finish and loads its run log as a Recording.

The checks then run on the plant's own full-rate log, not on telemetry, so a
lost UDP packet can't make a test pass or fail.

The controller can be reached two ways (pytest option --link, see conftest.py):
    udp   sil_controller.py over UDP (default, the SIL rig)
    fake  scripts/fake_board.py over the framed serial protocol (socket://), so
          the plant's --link serial path is exercised exactly as the real
          board will be, with no hardware
    serial  a real board running firmware/pil_controller on --serial-port (PIL).
          No controller process is started; the board stays powered between
          scenarios and starts a fresh session after 500 ms without data.

This is the same pattern real HIL test benches use: a test sequencer drives the
rig through its normal control interfaces and judges the recorded result.
"""

import math
import re
import socket
import subprocess
import sys
import time
from dataclasses import dataclass, field, replace
from pathlib import Path

from hil_sim.checks import Recording
from hil_sim.io.udp import CTRL_PARAMS, PLANT_PARAMS, TELEMETRY, Fault, UdpSender

REPO = Path(__file__).resolve().parent.parent

# A separate port set from the defaults (5005-5009), so scenarios can run while
# a dashboard is open on the normal rig.
PORTS = {
    "plant": 5015,
    "ctrl": 5016,
    "telemetry": 5017,
    "ctrl_params": 5018,
    "plant_params": 5019,
    "fake_board": 5025,
}


@dataclass(frozen=True)
class RigState:
    """Everything a scenario can set. Mirrors the dashboard's controls."""

    setpoint: float = 500.0
    kp: float = 0.05
    ki: float = 0.5
    load: float = 0.0
    faults: Fault = Fault(0)
    sensor_offset: float = 50.0
    sensor_noise: float = 10.0
    sensor_loss: float = 0.2
    supply_v: float = 12.0


@dataclass
class Event:
    t: float
    changes: dict = field(default_factory=dict)


def at(t: float, **changes) -> Event:
    """A timeline entry: at sim time t, change these RigState fields."""
    unknown = set(changes) - set(RigState.__dataclass_fields__)
    if unknown:
        raise ValueError(f"unknown rig settings: {sorted(unknown)}")
    return Event(t, changes)


class Rig:
    def __init__(self, name: str, link: str = "udp", serial_port: str = "") -> None:
        if link not in ("udp", "fake", "serial"):
            raise ValueError(f"unknown link {link!r}: use 'udp', 'fake' or 'serial'")
        if link == "serial" and not serial_port:
            raise ValueError("link 'serial' needs a serial port (pytest --serial-port COM5)")
        self.name = name
        self.link = link
        self.serial_port = serial_port
        self.last: Recording | None = None

    def run(self, duration: float, events: list[Event], start: RigState | None = None) -> Recording:
        state = start or RigState()
        events = sorted(events, key=lambda e: e.t)
        to_ctrl = UdpSender(remote_port=PORTS["ctrl_params"])
        to_plant = UdpSender(remote_port=PORTS["plant_params"])
        telem = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        telem.bind(("127.0.0.1", PORTS["telemetry"]))
        telem.settimeout(0.002)

        gains = [f"--setpoint={state.setpoint}", f"--kp={state.kp}", f"--ki={state.ki}"]
        ctrl_cmd: list[str] = []
        if self.link == "serial":
            # Real board: nothing to launch. Its initial setpoint/gains match RigState's
            # defaults; the plant forwards whatever the scenario sets.
            plant_link = [
                "--link=serial",
                f"--serial-port={self.serial_port}",
                f"--ctrl-param-port={PORTS['ctrl_params']}",
            ]
        elif self.link == "fake":
            ctrl_cmd = ["fake_board.py", *gains, f"--tcp-port={PORTS['fake_board']}"]
            # The plant talks to the fake board over serial framing and forwards the
            # setpoint/gains it receives on the controller's param port.
            plant_link = [
                "--link=serial",
                f"--serial-port=socket://localhost:{PORTS['fake_board']}",
                f"--ctrl-param-port={PORTS['ctrl_params']}",
            ]
        else:
            ctrl_cmd = [
                "sil_controller.py",
                *gains,
                f"--port={PORTS['ctrl']}",
                f"--plant-port={PORTS['plant']}",
                f"--param-port={PORTS['ctrl_params']}",
            ]
            plant_link = []
        ctrl = None
        if ctrl_cmd:
            ctrl = subprocess.Popen(
                [sys.executable, str(REPO / "scripts" / ctrl_cmd[0]), *ctrl_cmd[1:]],
                cwd=REPO,
                stdout=subprocess.DEVNULL,
                stderr=subprocess.PIPE,
                text=True,
            )
        # Let the controller import and bind before the plant starts. For a real
        # board this is also the >500 ms of silence that starts a fresh session.
        time.sleep(1.0)
        plant = subprocess.Popen(
            [
                sys.executable,
                str(REPO / "scripts" / "sil_plant.py"),
                f"--t-end={duration}",
                "--load=0",
                "--no-plot",
                f"--tag=scenario_{self.name}",
                f"--port={PORTS['plant']}",
                f"--ctrl-port={PORTS['ctrl']}",
                f"--ui-port={PORTS['telemetry']}",
                f"--param-port={PORTS['plant_params']}",
                *plant_link,
            ],
            cwd=REPO,
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            text=True,
        )

        def send() -> None:
            to_ctrl.send(CTRL_PARAMS.pack(state.setpoint, state.kp, state.ki))
            to_plant.send(
                PLANT_PARAMS.pack(
                    1,  # load override on: the scenario owns the load
                    state.load,
                    int(state.faults),
                    state.sensor_offset,
                    state.sensor_noise,
                    state.sensor_loss,
                    state.supply_v,
                )
            )

        sim_t = -math.inf
        next_event = 0
        last_send = 0.0
        try:
            while plant.poll() is None:
                try:
                    packet, _ = telem.recvfrom(256)
                    if len(packet) == TELEMETRY.size:
                        sim_t = TELEMETRY.unpack(packet)[1]
                except (TimeoutError, ConnectionResetError):
                    pass
                changed = False
                while next_event < len(events) and sim_t >= events[next_event].t:
                    state = replace(state, **events[next_event].changes)
                    next_event += 1
                    changed = True
                now = time.monotonic()
                if changed or now - last_send > 0.1:
                    send()
                    last_send = now
            out, err = plant.communicate()
            ctrl_crashed = ctrl is not None and ctrl.poll() not in (None, 0)
        finally:
            for proc in (plant, ctrl):
                if proc is not None and proc.poll() is None:
                    proc.terminate()
                    proc.wait(timeout=5)
            telem.close()
            to_ctrl.close()
            to_plant.close()
        ctrl_err = ctrl.stderr.read() if ctrl is not None and ctrl.stderr else ""

        # Rig health first: a scenario judged on a broken rig can pass for the wrong
        # reason (a motor that never ran can't overshoot). Fail loudly instead.
        if ctrl_crashed:
            assert ctrl is not None
            raise RuntimeError(f"controller crashed (exit {ctrl.returncode}):\n{ctrl_err}")

        match = re.search(r"saved run to (\S+)", out)
        if plant.returncode != 0 or not match:
            raise RuntimeError(f"plant failed (exit {plant.returncode}):\n{out}\n{err}")
        if next_event < len(events):
            raise RuntimeError(f"run ended before event at t={events[next_event].t:g} s")
        self.last = Recording.load(REPO / match.group(1))
        received = self.last.summary().get("commands_received", 0)
        if received < 0.9 * self.last.meta.get("samples", 1):
            raise RuntimeError(
                f"rig unhealthy: only {received} controller commands for "
                f"{self.last.meta.get('samples')} ticks; is the controller working?\n{ctrl_err}"
            )
        return self.last
