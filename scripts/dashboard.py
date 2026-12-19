"""Milestone 3, step 1: live dashboard for the running simulator.

Listens for the TELEMETRY packets sil_plant.py streams every tick and shows
the last few seconds as live plots, plus a status panel: link health, command
age, watchdog state, and dropped packets.

Read-only for now: it watches the rig but cannot change it yet.

Architecture (the important part):
    - A background thread receives packets and appends them to ring buffers.
      It never touches the GUI.
    - The GUI loop redraws about 60 times a second from a copy of the buffers.
    - The plant never waits for the dashboard. If the dashboard is slow,
      closed, or crashes, the real-time loop is unaffected; telemetry packets
      are just dropped. A UI must never be able to stall the thing it watches.

Start it any time, before or during a run:
    python scripts/dashboard.py
    python scripts/dashboard.py --window 10      # show the last 10 s
Then run the controller and plant as usual (plant with --no-plot and a long --t-end).
"""

import argparse
import socket
import threading
import time
from collections import deque

import dearpygui.dearpygui as dpg

from hil_sim.io.udp import TELEMETRY

GREEN = (80, 200, 120)
AMBER = (240, 180, 60)
RED = (235, 90, 80)
GREY = (150, 150, 150)

FIELDS = ("t_s", "omega_rad_s", "i_a", "v_cmd", "v_applied", "t_load_nm")


class TelemetryBuffer:
    """Ring buffers filled by a receiver thread; read by the GUI thread."""

    def __init__(self, port: int, window_s: float, tick_hz: float = 1000.0) -> None:
        maxlen = int(window_s * tick_hz)
        self.data = {f: deque(maxlen=maxlen) for f in FIELDS}
        self.lock = threading.Lock()
        self.last_seq = -1
        self.cmd_age = -1
        self.tripped = False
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
                packet, _ = self.sock.recvfrom(128)
            except (TimeoutError, ConnectionResetError):
                continue
            except OSError:
                return  # socket closed on shutdown
            if len(packet) != TELEMETRY.size:
                continue
            seq, t, omega, i_a, v_cmd, v_app, t_load, age, tripped = TELEMETRY.unpack(packet)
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
                for name, value in zip(FIELDS, (t, omega, i_a, v_cmd, v_app, t_load), strict=True):
                    self.data[name].append(value)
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
                "received": self.received,
                "dropped": self.dropped,
                "runs_seen": self.runs_seen,
                "since_last_s": time.monotonic() - self.last_packet_time,
            }
        return series, status

    def close(self) -> None:
        self.running = False
        self.sock.close()


def add_plot(title: str, y_label: str, series: list[tuple[str, str]], height: int) -> None:
    with dpg.plot(label=title, height=height, width=-1):
        dpg.add_plot_legend()
        dpg.add_plot_axis(dpg.mvXAxis, label="sim time [s]", tag=f"x_{title}")
        with dpg.plot_axis(dpg.mvYAxis, label=y_label, tag=f"y_{title}"):
            for tag, label in series:
                dpg.add_line_series([], [], label=label, tag=tag)


def build_ui(window_s: float) -> None:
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
        add_plot("Speed", "rad/s", [("s_omega", "speed")], 230)
        add_plot(
            "Voltage",
            "V",
            [("s_vcmd", "commanded (controller)"), ("s_vapp", "applied (power stage)")],
            200,
        )
        add_plot("Current", "A", [("s_ia", "armature current")], 180)
        add_plot("Load", "N*m", [("s_load", "load torque")], 130)


def update_ui(buf: TelemetryBuffer, window_s: float) -> None:
    series, st = buf.snapshot()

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

    t = series["t_s"]
    if not t:
        return
    dpg.set_value("s_omega", [t, series["omega_rad_s"]])
    dpg.set_value("s_vcmd", [t, series["v_cmd"]])
    dpg.set_value("s_vapp", [t, series["v_applied"]])
    dpg.set_value("s_ia", [t, series["i_a"]])
    dpg.set_value("s_load", [t, series["t_load_nm"]])

    t_hi = t[-1]
    y_data = {
        "Speed": series["omega_rad_s"],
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
    ap.add_argument("--window", type=float, default=5.0, help="seconds of history to show")
    args = ap.parse_args()

    buf = TelemetryBuffer(args.port, args.window)

    dpg.create_context()
    build_ui(args.window)
    dpg.create_viewport(title="hil-sim dashboard", width=1100, height=900)
    dpg.setup_dearpygui()
    dpg.show_viewport()
    dpg.set_primary_window("main", True)
    while dpg.is_dearpygui_running():
        update_ui(buf, args.window)
        dpg.render_dearpygui_frame()
    dpg.destroy_context()
    buf.close()


if __name__ == "__main__":
    main()
