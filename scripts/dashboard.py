"""Milestone 3: live dashboard and control panel for the running simulator.

Watches: the TELEMETRY packets sil_plant.py streams every tick, shown as live
plots plus a status panel (link health, command age, watchdog, dropped packets).

Controls (step 2): sliders for the controller's setpoint, Kp and Ki, and a
manual load override for the plant, applied while the motor runs.

Faults (step 3): inject sensor, link and supply faults into the running rig.
The speed plot shows the true speed and what the controller is being told, so
you can see the gap a fault opens up, which the controller itself cannot see.

Y axes: each plot auto-ranges to its data but never shows less than a minimum
span (Y_RANGES below), and widens at once but narrows gradually, so a signal
sitting flat on its setpoint stays visible instead of the axis zooming into noise.

History: the whole current run is kept, not just the last few seconds. Untick
"follow live" (or drag the time slider, or use the step buttons) to scroll back;
"window" sets how many seconds are on screen. The stats line summarizes exactly
the stretch you're looking at, from every sample (the plots are thinned to about
1,500 points each for drawing, keeping each bucket's min and max so spikes show).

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
    python scripts/dashboard.py --window 10      # start with 10 s on screen
Then run the controller and plant as usual (plant with --no-plot and a long --t-end).
"""

import argparse
import math
import socket
import threading
import time

import dearpygui.dearpygui as dpg
import numpy as np

from hil_sim.axes import AutoRange
from hil_sim.history import RunHistory
from hil_sim.io.udp import CTRL_PARAMS, PLANT_PARAMS, TELEMETRY, Fault, UdpSender

GREEN = (80, 200, 120)
AMBER = (240, 180, 60)
RED = (235, 90, 80)
GREY = (150, 150, 150)

FIELDS = (
    "t_s",
    "omega_rad_s",
    "omega_meas_rad_s",
    "i_a",
    "v_cmd",
    "v_applied",
    "t_load_nm",
    "setpoint_rad_s",
    "watchdog_tripped",
    "fault_flags",
)
FAULT_NAMES = {
    Fault.SENSOR_FREEZE: "sensor frozen",
    Fault.SENSOR_OFFSET: "sensor offset",
    Fault.SENSOR_NOISE: "sensor noise",
    Fault.SENSOR_LOSS: "sensor packet loss",
    Fault.CMD_LINK_CUT: "command link cut",
    Fault.SUPPLY_SAG: "supply sag",
}
PARAM_RESEND_S = 0.1  # resend the desired parameters 10 times a second

# Y axes never zoom in past these spans, so a flat, well-regulated signal stays
# visible mid-plot instead of the axis zooming into rounding noise.
Y_RANGES = {
    "Speed": AutoRange(min_span=50.0),  # rad/s
    "Voltage": AutoRange(min_span=2.0),  # V
    "Current": AutoRange(min_span=1.0),  # A
    "Load": AutoRange(min_span=0.01),  # N*m
}
_runs_seen_for_axes = -1


class TelemetryBuffer:
    """Whole-run history filled by a receiver thread; read by the GUI thread."""

    def __init__(self, port: int, history_s: float, tick_hz: float = 1000.0) -> None:
        self.history = RunHistory(FIELDS, capacity=int(history_s * tick_hz))
        self.lock = threading.Lock()
        self.last_seq = -1
        self.cmd_age = -1
        self.tripped = False
        self.fault_flags = 0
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
            (
                seq,
                t,
                omega,
                omega_meas,
                i_a,
                v_cmd,
                v_app,
                t_load,
                setpoint,
                kp,
                ki,
                age,
                tripped,
                fault_flags,
            ) = TELEMETRY.unpack(packet)
            with self.lock:
                if seq < self.last_seq or self.last_seq < 0:
                    # Sequence restarted: a new plant run began. Start fresh.
                    self.history.clear()
                    self.runs_seen += 1
                    self.received = self.dropped = 0
                elif seq > self.last_seq + 1:
                    self.dropped += seq - self.last_seq - 1
                self.last_seq = seq
                self.history.append(
                    (
                        t,
                        omega,
                        omega_meas,
                        i_a,
                        v_cmd,
                        v_app,
                        t_load,
                        setpoint,
                        tripped,
                        fault_flags,
                    )
                )
                self.active = {"setpoint": setpoint, "kp": kp, "ki": ki, "load": t_load}
                self.cmd_age = age
                self.tripped = bool(tripped)
                self.fault_flags = fault_flags
                self.received += 1
                self.last_packet_time = time.monotonic()

    def snapshot(self, t_start: float, t_end: float) -> tuple[dict, dict, dict]:
        """Copy the requested time range under the lock, so the GUI never reads
        half-updated data. Returns (thinned series to draw, full-rate series, status)."""
        with self.lock:
            shown, full = self.history.view(t_start, t_end)
            status = {
                "seq": self.last_seq,
                "cmd_age": self.cmd_age,
                "tripped": self.tripped,
                "fault_flags": self.fault_flags,
                "active": dict(self.active),
                "received": self.received,
                "dropped": self.dropped,
                "runs_seen": self.runs_seen,
                "since_last_s": time.monotonic() - self.last_packet_time,
                "t_first": self.history.t_first,
                "t_last": self.history.t_last,
            }
        return shown, full, status

    def status(self) -> dict:
        return self.snapshot(0.0, -1.0)[2]

    def close(self) -> None:
        self.running = False
        self.sock.close()


class Controls:
    """The control panel's desired state, and the senders that deliver it."""

    def __init__(self, ctrl_port: int, plant_port: int) -> None:
        self.to_ctrl = UdpSender(remote_port=ctrl_port)
        self.to_plant = UdpSender(remote_port=plant_port)
        self.ctrl_touched = False  # only start sending once you change something
        self.plant_touched = False
        self.synced_from_rig = False
        self.last_send = 0.0

    def mark_ctrl(self, *_: object) -> None:
        self.ctrl_touched = True
        self.send(force=True)

    def mark_plant(self, *_: object) -> None:
        self.plant_touched = True
        self.send(force=True)

    def clear_faults(self, *_: object) -> None:
        for tag, _name in FAULT_CHECKBOXES:
            dpg.set_value(tag, False)
        self.mark_plant()

    def fault_flags(self) -> int:
        flags = Fault(0)
        for tag, fault in FAULT_CHECKBOXES:
            if dpg.get_value(tag):
                flags |= fault
        return int(flags)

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
        if self.plant_touched:
            override = 1 if dpg.get_value("in_override") else 0
            self.to_plant.send(
                PLANT_PARAMS.pack(
                    override,
                    dpg.get_value("in_load"),
                    self.fault_flags(),
                    dpg.get_value("f_offset_val"),
                    dpg.get_value("f_noise_val"),
                    dpg.get_value("f_loss_val") / 100.0,
                    dpg.get_value("f_sag_val"),
                )
            )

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


FAULT_CHECKBOXES = [
    ("f_freeze", Fault.SENSOR_FREEZE),
    ("f_offset", Fault.SENSOR_OFFSET),
    ("f_noise", Fault.SENSOR_NOISE),
    ("f_loss", Fault.SENSOR_LOSS),
    ("f_cut", Fault.CMD_LINK_CUT),
    ("f_sag", Fault.SUPPLY_SAG),
]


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
            dpg.add_text("FAULTS", tag="faults", color=GREY)
            dpg.add_spacer(width=20)
            dpg.add_text("", tag="stats")
        dpg.add_text(
            "Waiting for telemetry on the plant's --ui-port...",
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
                    label="override scripted load", tag="in_override", callback=controls.mark_plant
                )
                add_slider("load", "in_load", 0, 0.05, 0.0, "%.3f N*m", controls.mark_plant)
                dpg.add_text("", tag="load_active", color=GREY)
                dpg.add_spacer(height=10)
                dpg.add_separator()
                dpg.add_text("Faults (live)")
                m = controls.mark_plant
                dpg.add_checkbox(label="freeze speed sensor", tag="f_freeze", callback=m)
                dpg.add_checkbox(label="sensor offset", tag="f_offset", callback=m)
                add_slider("##offset", "f_offset_val", -200, 200, 50, "%+.0f rad/s", m)
                dpg.add_checkbox(label="sensor noise", tag="f_noise", callback=m)
                add_slider("##noise", "f_noise_val", 0, 50, 10, "std %.1f rad/s", m)
                dpg.add_checkbox(label="drop sensor packets", tag="f_loss", callback=m)
                add_slider("##loss", "f_loss_val", 0, 100, 20, "%.0f %% dropped", m)
                dpg.add_checkbox(label="cut command link", tag="f_cut", callback=m)
                dpg.add_checkbox(label="supply sag", tag="f_sag", callback=m)
                add_slider("##sag", "f_sag_val", 0, 12, 6, "limit %.1f V", m)
                dpg.add_button(label="Clear all faults", callback=controls.clear_faults)
                dpg.add_spacer(height=10)
                dpg.add_separator()
                dpg.add_button(
                    label="Reset sliders to rig values",
                    callback=lambda: controls.sync_from_rig(buf.status()["active"]),
                )
                dpg.add_text("Ctrl+click a slider to type an exact value.", color=GREY, wrap=270)

            with dpg.child_window(width=-1, height=-1, border=False):
                with dpg.group(horizontal=True):
                    dpg.add_checkbox(label="follow live", tag="v_follow", default_value=True)
                    dpg.add_spacer(width=10)
                    dpg.add_slider_float(
                        label="window",
                        tag="v_window",
                        min_value=1,
                        max_value=120,
                        default_value=window_s,
                        format="%.0f s",
                        width=140,
                    )
                    dpg.add_spacer(width=10)
                    dpg.add_button(label="< back", callback=lambda: step_view(-0.5))
                    dpg.add_button(label="fwd >", callback=lambda: step_view(+0.5))
                    dpg.add_button(label="Live", callback=go_live)
                dpg.add_slider_float(
                    label="##view_end",
                    tag="v_end",
                    min_value=0,
                    max_value=1,
                    default_value=0,
                    format="view ends at %.2f s",
                    width=-1,
                    callback=lambda: dpg.set_value("v_follow", False),
                )
                dpg.add_text("", tag="view_stats", color=GREY)
                add_plot(
                    "Speed",
                    "rad/s",
                    [
                        ("s_meas", "measured (controller sees)"),
                        ("s_omega", "true speed"),  # drawn on top of the measurement
                        ("s_setpoint", "setpoint"),
                    ],
                    230,
                )
                add_plot(
                    "Voltage",
                    "V",
                    [("s_vcmd", "commanded (controller)"), ("s_vapp", "applied (power stage)")],
                    200,
                )
                add_plot("Current", "A", [("s_ia", "armature current")], 180)
                add_plot("Load", "N*m", [("s_load", "load torque")], 130)


def step_view(fraction_of_window: float) -> None:
    """Scroll the view by a fraction of the window width (stops following live)."""
    dpg.set_value("v_follow", False)
    shift = fraction_of_window * dpg.get_value("v_window")
    dpg.set_value("v_end", dpg.get_value("v_end") + shift)


def go_live() -> None:
    dpg.set_value("v_follow", True)


def close_enough(a: float, b: float) -> bool:
    return not math.isnan(a) and abs(a - b) <= 1e-6 * max(1.0, abs(b))


def describe_view(full: dict) -> str:
    """Stats over every sample in the visible stretch (not the thinned plot points)."""
    if len(full["t_s"]) == 0:
        return "In view: no samples"
    w = full["omega_rad_s"]
    meas = full["omega_meas_rad_s"]
    v = full["v_applied"]
    i = full["i_a"]
    tripped_pct = 100.0 * np.mean(full["watchdog_tripped"] > 0)
    flags = Fault(0)
    for f in np.unique(full["fault_flags"]):
        flags |= Fault(int(f))
    faults = ", ".join(name for f, name in FAULT_NAMES.items() if flags & f) or "none"
    meas_txt = f"{np.nanmean(meas):.1f}" if np.any(~np.isnan(meas)) else "n/a"
    return (
        f"In view ({full['t_s'][0]:.2f}-{full['t_s'][-1]:.2f} s): "
        f"speed min/mean/max {w.min():.1f} / {w.mean():.1f} / {w.max():.1f} rad/s, "
        f"measured mean {meas_txt}\n"
        f"applied V mean {v.mean():.2f}, max {v.max():.2f}   |   "
        f"current mean {i.mean():.2f}, max {i.max():.2f} A   |   "
        f"watchdog tripped {tripped_pct:.1f}% of the time\n"
        f"faults active in view: {faults}"
    )


def nan_limits(*arrays: np.ndarray) -> tuple[float, float] | None:
    values = np.concatenate([a[~np.isnan(a)] for a in arrays])
    if len(values) == 0:
        return None
    return float(values.min()), float(values.max())


def update_ui(buf: TelemetryBuffer, controls: Controls) -> None:
    st = buf.status()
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

    flags = Fault(st["fault_flags"])
    if flags:
        names = ", ".join(name for f, name in FAULT_NAMES.items() if flags & f)
        dpg.configure_item("faults", default_value=f"FAULTS: {names}", color=AMBER)
    else:
        dpg.configure_item("faults", default_value="FAULTS: none", color=GREEN)

    age = st["cmd_age"]
    age_txt = "none" if age < 0 else f"{age} tick{'s' if age != 1 else ''}"
    t_first, t_last = st["t_first"], st["t_last"]
    dpg.set_value(
        "stats",
        f"sim t {t_last:6.2f} s   cmd age {age_txt}   received {st['received']}   "
        f"dropped {st['dropped']}   runs seen {st['runs_seen']}",
    )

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

    if math.isnan(t_last):
        return

    # Which stretch of the run to show: the newest window, or wherever you scrolled to.
    window = dpg.get_value("v_window")
    dpg.configure_item("v_end", min_value=t_first, max_value=max(t_last, t_first + 1e-3))
    if dpg.get_value("v_follow"):
        view_end = t_last
    else:
        view_end = min(max(dpg.get_value("v_end"), t_first), t_last)
    dpg.set_value("v_end", view_end)
    view_start = view_end - window
    dpg.set_value(
        "hint",
        ("Following live. " if dpg.get_value("v_follow") else "Paused view (plots still record). ")
        + f"Showing {window:.0f} s; this run has {t_last - t_first:.1f} s recorded.",
    )

    shown, full, _ = buf.snapshot(view_start, view_end)
    dpg.set_value("view_stats", describe_view(full))
    t = shown["t_s"]
    if len(t) == 0:
        return
    meas_ok = ~np.isnan(shown["omega_meas_rad_s"])  # dropped sensor packets are NaN
    dpg.set_value("s_omega", [t.tolist(), shown["omega_rad_s"].tolist()])
    dpg.set_value("s_setpoint", [t.tolist(), shown["setpoint_rad_s"].tolist()])
    dpg.set_value("s_meas", [t[meas_ok].tolist(), shown["omega_meas_rad_s"][meas_ok].tolist()])
    dpg.set_value("s_vcmd", [t.tolist(), shown["v_cmd"].tolist()])
    dpg.set_value("s_vapp", [t.tolist(), shown["v_applied"].tolist()])
    dpg.set_value("s_ia", [t.tolist(), shown["i_a"].tolist()])
    dpg.set_value("s_load", [t.tolist(), shown["t_load_nm"].tolist()])

    global _runs_seen_for_axes
    if st["runs_seen"] != _runs_seen_for_axes:  # new plant run: forget the old ranges
        for ax in Y_RANGES.values():
            ax.reset()
        _runs_seen_for_axes = st["runs_seen"]

    x_lo, x_hi = (view_start, view_end) if view_start > 0 else (0.0, window)
    y_data = {
        "Speed": (shown["omega_rad_s"], shown["setpoint_rad_s"], shown["omega_meas_rad_s"]),
        "Voltage": (shown["v_cmd"], shown["v_applied"]),
        "Current": (shown["i_a"],),
        "Load": (shown["t_load_nm"],),
    }
    for title, arrays in y_data.items():
        dpg.set_axis_limits(f"x_{title}", x_lo, x_hi)
        limits = nan_limits(*arrays)
        if limits is None:
            continue
        lo, hi = Y_RANGES[title].update(*limits)
        dpg.set_axis_limits(f"y_{title}", lo, hi)


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", type=int, default=5007, help="telemetry port (plant's --ui-port)")
    ap.add_argument("--ctrl-port", type=int, default=5008, help="controller's --param-port")
    ap.add_argument("--plant-port", type=int, default=5009, help="plant's --param-port")
    ap.add_argument("--window", type=float, default=5.0, help="seconds shown at once (initial)")
    ap.add_argument(
        "--history", type=float, default=900.0, help="seconds of the current run kept in memory"
    )
    args = ap.parse_args()

    buf = TelemetryBuffer(args.port, args.history)
    controls = Controls(args.ctrl_port, args.plant_port)

    dpg.create_context()
    build_ui(args.window, controls, buf)
    dpg.create_viewport(title="hil-sim dashboard", width=1300, height=900)
    dpg.setup_dearpygui()
    dpg.show_viewport()
    dpg.set_primary_window("main", True)
    while dpg.is_dearpygui_running():
        update_ui(buf, controls)
        dpg.render_dearpygui_frame()
    dpg.destroy_context()
    buf.close()
    controls.close()


if __name__ == "__main__":
    main()
