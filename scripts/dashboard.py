"""Milestone 3: live dashboard and control panel for the running simulator.

Watches: the TELEMETRY packets sil_plant.py streams every tick, shown as live
plots plus a status panel (link health, command age, watchdog, dropped packets).

Controls (step 2): sliders for the controller's setpoint, Kp and Ki, and a
manual load override for the plant, applied while the motor runs.

Architecture (the important part):
    - A background thread receives telemetry into ring buffers. It never touches the GUI.
    - The GUI loop redraws about 60 times a second from a copy of the buffers.
    - Nothing on the real-time side ever waits for the dashboard. Telemetry is
      fire-and-forget; parameters are picked up by the rig only when it checks.
      If the dashboard is slow, closed, or crashes, the real-time loop is unaffected.
    - Parameters are sent as the complete desired state ("Kp is 0.1"), resent
      10 times a second once you touch a control, so a lost packet is healed by
      the next one. The panel shows what the rig reports it is *actually* using,
      so you can see when a change has really taken effect.

Start it any time, before or during a run:
    python scripts/dashboard.py
    python scripts/dashboard.py --window 10      # show the last 10 s
Then run the controller and plant as usual (plant with --no-plot and a long --t-end).
"""

import argparse
import math
import socket
import threading
import time
from collections import deque

import dearpygui.dearpygui as dpg

from hil_sim.io.udp import CTRL_PARAMS, PLANT_PARAMS, TELEMETRY, UdpSender

GREEN = (80, 200, 120)
AMBER = (240, 180, 60)
RED = (235, 90, 80)
GREY = (150, 150, 150)

FIELDS = ("t_s", "omega_rad_s", "i_a", "v_cmd", "v_applied", "t_load_nm", "setpoint_rad_s")
PARAM_RESEND_S = 0.1  # resend the desired parameters 10 times a second


class TelemetryBuffer:
    """Ring buffers filled by a receiver thread; read by the GUI thread."""

    def __init__(self, port: int, window_s: float, tick_hz: float = 1000.0) -> None:
        maxlen = int(window_s * tick_hz)
        self.data = {f: deque(maxlen=maxlen) for f in FIELDS}
        self.lock = threading.Lock()
        self.last_seq = -1
        self.cmd_age = -1
        self.tripped = False
        self.active = {"setpoint": math.nan, "kp": math.nan, "ki": math.nan, "load": math.nan}
        self.received = 0
        self.dropped = 0  # sequence gaps: packets UDP lost (or that arrived out of order)
        self.runs_seen = 0
        self.last_packet_time = 0.0  # wall-clock time of the newest packet

        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(("127.0.0.1", port))
        self.sock.settimeout(0.2)
        self.running = True
        self.thread = threading.Thread(target=self._receive, daemon=True)
        self.thread.start()

    def _receive(self) -> None:
        while self.running:
            try:
                packet, _ = self.sock.recvfrom(256)
            except (TimeoutError, ConnectionResetError):
                continue
            except OSError:
                return  # socket closed on shutdown
            if len(packet) != TELEMETRY.size:
                continue
            (seq, t, omega, i_a, v_cmd, v_app, t_load, setpoint, kp, ki, age, tripped) = (
                TELEMETRY.unpack(packet)
            )
            with self.lock:
                if seq < self.last_seq or self.last_seq < 0:
                    # Sequence restarted: a new plant run began. Start fresh.
                    for buf in self.data.values():
                        buf.clear()
                    self.runs_seen += 1
                    self.received = self.dropped = 0
                elif seq > self.last_seq + 1:
                    self.dropped += seq - self.last_seq - 1
                self.last_seq = seq
                values = (t, omega, i_a, v_cmd, v_app, t_load, setpoint)
                for name, value in zip(FIELDS, values, strict=True):
                    self.data[name].append(value)
                self.active = {"setpoint": setpoint, "kp": kp, "ki": ki, "load": t_load}
                self.cmd_age = age
                self.tripped = bool(tripped)
                self.received += 1
                self.last_packet_time = time.monotonic()

    def snapshot(self) -> tuple[dict[str, list[float]], dict]:
        """Copy everything under the lock, so the GUI never reads half-updated data."""
        with self.lock:
            series = {name: list(buf) for name, buf in self.data.items()}
            status = {
                "seq": self.last_seq,
                "cmd_age": self.cmd_age,
                "tripped": self.tripped,
                "active": dict(self.active),
                "received": self.received,
                "dropped": self.dropped,
                "runs_seen": self.runs_seen,
                "since_last_s": time.monotonic() - self.last_packet_time,
            }
        return series, status

    def close(self) -> None:
        self.running = False
        self.sock.close()


class Controls:
    """The control panel's desired state, and the senders that deliver it."""

    def __init__(self, ctrl_port: int, plant_port: int) -> None:
        self.to_ctrl = UdpSender(remote_port=ctrl_port)
        self.to_plant = UdpSender(remote_port=plant_port)
        self.ctrl_touched = False  # only start sending once you change something
        self.load_touched = False
        self.synced_from_rig = False
        self.last_send = 0.0

    def mark_ctrl(self, *_: object) -> None:
        self.ctrl_touched = True
        self.send(force=True)

    def mark_load(self, *_: object) -> None:
        self.load_touched = True
        self.send(force=True)

    def send(self, force: bool = False) -> None:
        now = time.monotonic()
        if not force and now - self.last_send < PARAM_RESEND_S:
            return
        self.last_send = now
        if self.ctrl_touched:
            self.to_ctrl.send(
                CTRL_PARAMS.pack(
                    dpg.get_value("in_setpoint"), dpg.get_value("in_kp"), dpg.get_value("in_ki")
                )
            )
        if self.load_touched:
            override = 1 if dpg.get_value("in_override") else 0
            self.to_plant.send(PLANT_PARAMS.pack(override, dpg.get_value("in_load")))

    def sync_from_rig(self, active: dict) -> None:
        """Set the sliders to what the rig is actually using."""
        if any(math.isnan(active[k]) for k in ("setpoint", "kp", "ki")):
            return
        dpg.set_value("in_setpoint", active["setpoint"])
        dpg.set_value("in_kp", active["kp"])
        dpg.set_value("in_ki", active["ki"])
        dpg.set_value("in_load", active["load"])
        self.synced_from_rig = True

    def close(self) -> None:
        self.to_ctrl.close()
        self.to_plant.close()


def add_plot(title: str, y_label: str, series: list[tuple[str, str]], height: int) -> None:
    with dpg.plot(label=title, height=height, width=-1):
        dpg.add_plot_legend()
        dpg.add_plot_axis(dpg.mvXAxis, label="sim time [s]", tag=f"x_{title}")
        with dpg.plot_axis(dpg.mvYAxis, label=y_label, tag=f"y_{title}"):
            for tag, label in series:
                dpg.add_line_series([], [], label=label, tag=tag)


def add_slider(label: str, tag: str, lo: float, hi: float, value: float, fmt: str, cb) -> None:
    dpg.add_slider_float(
        label=label,
        tag=tag,
        min_value=lo,
        max_value=hi,
        default_value=value,
        format=fmt,
        width=170,
        callback=cb,
    )


def build_ui(window_s: float, controls: Controls, buf: TelemetryBuffer) -> None:
    with dpg.window(tag="main"):
        with dpg.group(horizontal=True):
            dpg.add_text("LINK", tag="link", color=GREY)
            dpg.add_spacer(width=20)
            dpg.add_text("WATCHDOG", tag="wd", color=GREY)
            dpg.add_spacer(width=20)
            dpg.add_text("", tag="stats")
        dpg.add_text(
            f"Showing the last {window_s:g} s. Waiting for telemetry on the plant's --ui-port...",
            tag="hint",
            color=GREY,
        )
        dpg.add_separator()

        with dpg.group(horizontal=True):
            with dpg.child_window(width=290, height=-1, border=False):
                dpg.add_text("Controller (live)")
                add_slider(
                    "setpoint", "in_setpoint", 0, 1150, 500, "%.0f rad/s", controls.mark_ctrl
                )
                add_slider("Kp", "in_kp", 0, 0.3, 0.05, "%.3f", controls.mark_ctrl)
                add_slider("Ki", "in_ki", 0, 3, 0.5, "%.2f", controls.mark_ctrl)
                dpg.add_text("", tag="ctrl_active", color=GREY, wrap=270)
                dpg.add_text("", tag="ctrl_sync", color=GREY)
                dpg.add_spacer(height=10)
                dpg.add_separator()
                dpg.add_text("Plant load (live)")
                dpg.add_checkbox(
                    label="override scripted load", tag="in_override", callback=controls.mark_load
                )
                add_slider("load", "in_load", 0, 0.05, 0.0, "%.3f N*m", controls.mark_load)
                dpg.add_text("", tag="load_active", color=GREY)
                dpg.add_spacer(height=10)
                dpg.add_separator()
                dpg.add_button(
                    label="Reset sliders to rig values",
                    callback=lambda: controls.sync_from_rig(buf.snapshot()[1]["active"]),
                )
                dpg.add_text("Ctrl+click a slider to type an exact value.", color=GREY, wrap=270)

            with dpg.child_window(width=-1, height=-1, border=False):
                add_plot("Speed", "rad/s", [("s_omega", "speed"), ("s_setpoint", "setpoint")], 230)
                add_plot(
                    "Voltage",
                    "V",
                    [("s_vcmd", "commanded (controller)"), ("s_vapp", "applied (power stage)")],
                    200,
                )
                add_plot("Current", "A", [("s_ia", "armature current")], 180)
                add_plot("Load", "N*m", [("s_load", "load torque")], 130)


def close_enough(a: float, b: float) -> bool:
    return not math.isnan(a) and abs(a - b) <= 1e-6 * max(1.0, abs(b))


def update_ui(buf: TelemetryBuffer, controls: Controls, window_s: float) -> None:
    series, st = buf.snapshot()
    controls.send()

    if st["seq"] < 0:
        dpg.configure_item("link", default_value="LINK: no data yet", color=GREY)
        return
    if st["since_last_s"] > 0.5:
        dpg.configure_item(
            "link", default_value=f"LINK: silent for {st['since_last_s']:.0f} s", color=RED
        )
    else:
        dpg.configure_item("link", default_value="LINK: live", color=GREEN)

    if st["tripped"]:
        dpg.configure_item("wd", default_value="WATCHDOG: TRIPPED (0 V)", color=RED)
    else:
        dpg.configure_item("wd", default_value="WATCHDOG: ok", color=GREEN)

    age = st["cmd_age"]
    age_txt = "none" if age < 0 else f"{age} tick{'s' if age != 1 else ''}"
    dpg.set_value(
        "stats",
        f"sim t {series['t_s'][-1] if series['t_s'] else 0:6.2f} s   "
        f"cmd age {age_txt}   received {st['received']}   "
        f"dropped {st['dropped']}   runs seen {st['runs_seen']}",
    )
    dpg.set_value("hint", f"Showing the last {window_s:g} s.")

    # Control panel: what the rig reports it is using, and whether it matches the sliders.
    act = st["active"]
    if not controls.synced_from_rig and not controls.ctrl_touched:
        controls.sync_from_rig(act)
    if math.isnan(act["kp"]):
        dpg.set_value("ctrl_active", "Controller: no reply yet")
        dpg.configure_item("ctrl_sync", default_value="")
    else:
        dpg.set_value(
            "ctrl_active",
            f"Controller is using: setpoint {act['setpoint']:.0f}, "
            f"Kp {act['kp']:.3f}, Ki {act['ki']:.2f}",
        )
        in_sync = (
            close_enough(act["setpoint"], dpg.get_value("in_setpoint"))
            and close_enough(act["kp"], dpg.get_value("in_kp"))
            and close_enough(act["ki"], dpg.get_value("in_ki"))
        )
        if in_sync:
            dpg.configure_item("ctrl_sync", default_value="in sync", color=GREEN)
        else:
            dpg.configure_item("ctrl_sync", default_value="waiting for controller...", color=AMBER)
    dpg.set_value("load_active", f"Plant load now: {act['load']:.3f} N*m")

    t = series["t_s"]
    if not t:
        return
    dpg.set_value("s_omega", [t, series["omega_rad_s"]])
    dpg.set_value("s_setpoint", [t, series["setpoint_rad_s"]])
    dpg.set_value("s_vcmd", [t, series["v_cmd"]])
    dpg.set_value("s_vapp", [t, series["v_applied"]])
    dpg.set_value("s_ia", [t, series["i_a"]])
    dpg.set_value("s_load", [t, series["t_load_nm"]])

    t_hi = t[-1]
    setpoints = [s for s in series["setpoint_rad_s"] if not math.isnan(s)]
    y_data = {
        "Speed": series["omega_rad_s"] + setpoints,
        "Voltage": series["v_cmd"] + series["v_applied"],
        "Current": series["i_a"],
        "Load": series["t_load_nm"],
    }
    for title, ys in y_data.items():
        dpg.set_axis_limits(f"x_{title}", max(0.0, t_hi - window_s), max(window_s, t_hi))
        lo, hi = min(ys), max(ys)
        pad = 0.1 * (hi - lo) if hi > lo else max(1e-3, 0.1 * abs(hi))
        dpg.set_axis_limits(f"y_{title}", lo - pad, hi + pad)


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", type=int, default=5007, help="telemetry port (plant's --ui-port)")
    ap.add_argument("--ctrl-port", type=int, default=5008, help="controller's --param-port")
    ap.add_argument("--plant-port", type=int, default=5009, help="plant's --param-port")
    ap.add_argument("--window", type=float, default=5.0, help="seconds of history to show")
    args = ap.parse_args()

    buf = TelemetryBuffer(args.port, args.window)
    controls = Controls(args.ctrl_port, args.plant_port)

    dpg.create_context()
    build_ui(args.window, controls, buf)
    dpg.create_viewport(title="hil-sim dashboard", width=1300, height=900)
    dpg.setup_dearpygui()
    dpg.show_viewport()
    dpg.set_primary_window("main", True)
    while dpg.is_dearpygui_running():
        update_ui(buf, controls, args.window)
        dpg.render_dearpygui_frame()
    dpg.destroy_context()
    buf.close()
    controls.close()


if __name__ == "__main__":
    main()
