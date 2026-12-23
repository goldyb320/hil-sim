"""SIL plant side: the motor as its own real-time process (the simulator).

Runs the DC motor on the FixedStepExecutive at --ctrl-hz. Every tick:
    1. pick up the newest COMMAND from the controller (never waits for it)
    2. send the current speed to the controller as a SENSOR packet
    3. advance the motor one tick, using the voltage it currently has

So the controller's answer to tick k's measurement is applied from tick k+1 on:
a one-tick delay, exactly like a real controller that samples, computes, and
then updates its PWM.

Comm-loss watchdog: if no fresh command has arrived for --watchdog-ms, the
power stage drops to its safe state (0 V) until commands resume. Without it,
a dead controller leaves the last voltage applied forever. --watchdog-ms 0
disables it, to reproduce that failure.

Every tick it also streams a TELEMETRY packet to --ui-port for the live
dashboard (scripts/dashboard.py). If no dashboard is running, the packets are
simply dropped; the plant never waits for it.

Live load (Milestone 3, step 2): the dashboard can send PLANT_PARAMS to
--param-port to override the scripted --load/--load-time step with a load it
sets by hand. Checked once per tick without waiting. The setpoint and gains the
controller reports in each COMMAND are logged too, so every run records the
tuning that produced it.

Fault injection (Milestone 3, step 3): the same PLANT_PARAMS message carries
fault settings (see hil_sim.io.faults). The plant owns every signal between the
motor and the controller, so it is where faults are injected: a frozen, offset,
noisy or lossy speed sensor, a cut command link, or a sagging supply. The motor
physics stay honest; only the signals are corrupted. Both the true speed and the
speed the controller was told are logged, along with which faults were active.

Each SENSOR packet also carries the motor current and the bus (supply) voltage,
the two other measurements every real motor drive has. A controller can use the
bus voltage as its true output limit (so anti-windup works during a supply sag)
and the current to cross-check the speed reading (to catch a frozen sensor).

Controller link (Milestone 4): --link udp (default) talks to sil_controller.py;
--link serial talks to a board on --serial-port (COM5, or socket://localhost:5020
for scripts/fake_board.py), framed with CRC (hil_sim.io.serial_link). The board
has only that one link, so in serial mode the plant also listens for the
dashboard's CTRL_PARAMS on --ctrl-param-port and forwards them to the board.

Every run is saved to logs/<timestamp>_sil_plant[_<tag>]/ (meta.json + data.csv)
once it finishes. Replot or compare runs with scripts/plot_run.py.

Start sil_controller.py FIRST, then this, in a second terminal.

Usage:
    python scripts/sil_plant.py
    python scripts/sil_plant.py --t-end 5 --load 0.02 --load-time 2
    python scripts/sil_plant.py --t-end 8 --load-time 5 --watchdog-ms 0
    python scripts/sil_plant.py --tag kp005 --no-plot
    python scripts/sil_plant.py --t-end 60 --no-plot    # long run to watch on the dashboard
    python scripts/sil_plant.py --link serial --serial-port socket://localhost:5020 --no-plot
    python scripts/sil_plant.py --link serial --serial-port COM5 --no-plot   # real board
"""

import argparse

import matplotlib.pyplot as plt
import numpy as np

from hil_sim.io.faults import FaultInjector, FaultSettings
from hil_sim.io.link import ControllerLink, UdpControllerLink
from hil_sim.io.udp import (
    CTRL_PARAMS,
    PLANT_PARAMS,
    TELEMETRY,
    Fault,
    UdpReceiver,
    UdpSender,
)
from hil_sim.plant.dc_motor import DCMotorParams, derivatives
from hil_sim.runlog import save_run
from hil_sim.sim.executive import FixedStepExecutive
from hil_sim.sim.integrators import rk4_step


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--plant-dt", type=float, default=100e-6, help="plant integration step [s]")
    ap.add_argument("--ctrl-hz", type=float, default=1000.0, help="real-time tick rate [Hz]")
    ap.add_argument("--t-end", type=float, default=3.0, help="real-time duration [s]")
    ap.add_argument("--load", type=float, default=0.02, help="load torque step [N*m]")
    ap.add_argument("--load-time", type=float, default=1.5, help="when the load hits [s]")
    ap.add_argument("--spin-us", type=float, default=800.0, help="hybrid spin window [us]")
    ap.add_argument("--v-bus", type=float, default=12.0, help="nominal supply voltage [V]")
    ap.add_argument(
        "--watchdog-ms",
        type=float,
        default=20.0,
        help="comm-loss timeout before going to 0 V [ms] (0 = disabled)",
    )
    ap.add_argument("--tag", default="", help="short label added to the log folder name")
    ap.add_argument("--no-plot", action="store_true", help="save the log but skip the plot")
    ap.add_argument("--ui-port", type=int, default=5007, help="port the dashboard listens on")
    ap.add_argument("--param-port", type=int, default=5009, help="port for live load control")
    ap.add_argument("--port", type=int, default=5005, help="port this process listens on")
    ap.add_argument("--ctrl-port", type=int, default=5006, help="port the controller listens on")
    ap.add_argument(
        "--link", choices=["udp", "serial"], default="udp", help="how to reach the controller"
    )
    ap.add_argument(
        "--serial-port", default="", help="serial port for --link serial: COM5, socket://host:port"
    )
    ap.add_argument("--baud", type=int, default=2_000_000, help="baud rate for --link serial")
    ap.add_argument(
        "--ctrl-param-port",
        type=int,
        default=5008,
        help="--link serial: port to receive dashboard CTRL_PARAMS on (forwarded to the board)",
    )
    args = ap.parse_args()
    if args.link == "serial" and not args.serial_port:
        ap.error("--link serial needs --serial-port (e.g. COM5 or socket://localhost:5020)")

    tick_dt = 1.0 / args.ctrl_hz
    substeps = max(1, round(tick_dt / args.plant_dt))
    plant_dt = tick_dt / substeps
    n = int(round(args.t_end / tick_dt))
    wd_ticks = round(args.watchdog_ms / 1000 / tick_dt) if args.watchdog_ms > 0 else None

    p = DCMotorParams()
    link: ControllerLink
    if args.link == "serial":
        from hil_sim.io.serial_link import SerialControllerLink  # needs pyserial

        link = SerialControllerLink(args.serial_port, args.baud)
        ctrl_params = UdpReceiver(local_port=args.ctrl_param_port, size=CTRL_PARAMS.size)
    else:
        link = UdpControllerLink(local_port=args.port, remote_port=args.ctrl_port)
        ctrl_params = None
    ui = UdpSender(remote_port=args.ui_port)
    params = UdpReceiver(local_port=args.param_port, size=PLANT_PARAMS.size)
    x = np.zeros(2)
    v_cmd = 0.0  # last voltage commanded by the controller
    v = 0.0  # voltage actually applied by the power stage
    last_cmd_seq = -1
    nan = float("nan")
    ctrl_cfg = (nan, nan, nan)  # setpoint, kp, ki the controller reports using
    load_override: float | None = None  # set from the dashboard; None = scripted load
    faults = FaultInjector()
    speed = np.zeros(n)
    speed_meas = np.full(n, np.nan)  # what the controller was told (NaN = packet dropped)
    fault_log = np.zeros(n)
    current = np.zeros(n)
    v_cmd_log = np.zeros(n)
    v_log = np.zeros(n)
    age = np.full(n, np.nan)  # how many ticks old the applied command is
    tripped = np.zeros(n, dtype=bool)  # watchdog holding the output at 0 V
    load_log = np.zeros(n)
    setpoint_log = np.full(n, np.nan)
    kp_log = np.full(n, np.nan)
    ki_log = np.full(n, np.nan)

    def step(k: int) -> None:
        nonlocal x, v, v_cmd, last_cmd_seq, ctrl_cfg, load_override
        # Send this tick's measurement FIRST, before anything else: the controller's
        # reply has to make it back before the next tick starts, and over serial the
        # round trip (~0.8 ms) leaves little slack. Every microsecond spent here
        # before sending comes straight out of that slack.
        t = k * tick_dt
        measured = faults.sensor(x[1])
        if measured is not None:
            link.send_sensor(k, t, measured, x[0], faults.bus_voltage(args.v_bus))

        cmd = link.poll_command()  # always drain the link, even if it is "cut"
        if cmd is not None and faults.command_passes():
            last_cmd_seq, v_cmd = cmd.seq, cmd.v_cmd
            ctrl_cfg = (cmd.setpoint, cmd.kp, cmd.ki)

        if ctrl_params is not None:  # PIL: pass the dashboard's setpoint/gains on to the board
            wanted = ctrl_params.poll_latest()
            if wanted is not None:
                link.send_params(*CTRL_PARAMS.unpack(wanted))

        live = params.poll_latest()
        if live is not None:
            override_on, live_load, flags, offset, noise, loss, supply = PLANT_PARAMS.unpack(live)
            load_override = live_load if override_on else None
            faults.update(FaultSettings(Fault(flags), offset, noise, loss, supply))
        if last_cmd_seq >= 0:
            age[k] = k - last_cmd_seq

        # Watchdog: a command older than the timeout (or none at all yet) is not trusted.
        if wd_ticks is None:
            tripped[k] = False
        else:
            tripped[k] = last_cmd_seq < 0 or (k - last_cmd_seq) > wd_ticks
        v = faults.limit_voltage(0.0 if tripped[k] else v_cmd)

        if load_override is not None:
            t_load = load_override
        else:
            t_load = args.load if t >= args.load_time else 0.0

        def f(s: np.ndarray) -> np.ndarray:
            return derivatives(s, v, t_load, p)

        for _ in range(substeps):
            x = rk4_step(f, x, plant_dt)
        speed[k] = x[1]
        speed_meas[k] = nan if measured is None else measured
        fault_log[k] = int(faults.flags)
        current[k] = x[0]
        v_cmd_log[k] = v_cmd
        v_log[k] = v
        load_log[k] = t_load
        setpoint_log[k], kp_log[k], ki_log[k] = ctrl_cfg

        cmd_age = k - last_cmd_seq if last_cmd_seq >= 0 else -1
        ui.send(
            TELEMETRY.pack(
                k,
                t,
                x[1],
                speed_meas[k],
                x[0],
                v_cmd,
                v,
                t_load,
                *ctrl_cfg,
                cmd_age,
                int(tripped[k]),
                int(faults.flags),
            )
        )

    where = args.serial_port if args.link == "serial" else f"UDP port {args.ctrl_port}"
    print(
        f"plant: running {args.t_end:g} s in real time at {args.ctrl_hz:g} Hz, "
        f"controller on {where} ..."
    )
    log = FixedStepExecutive(tick_dt, spin_s=args.spin_us * 1e-6).run(step, n)
    link_stats = link.stats()
    link.close()
    ui.close()
    params.close()
    if ctrl_params is not None:
        ctrl_params.close()

    print(log.summary())
    got = age[~np.isnan(age)]
    if len(got) == 0:
        print("  NO commands received: is sil_controller.py running?")
    else:
        stale = int(np.sum(got > 1))
        print(
            f"  command age: median {np.median(got):.0f} ticks, max {got.max():.0f} ticks, "
            f"{stale} ticks used a command older than 1 tick"
        )
    if link_stats:
        print(
            "  link: "
            f"{link_stats['link_good_frames']} good frames, "
            f"{link_stats['link_bad_frames']} bad (CRC/framing), "
            f"{link_stats['link_unexpected_frames']} unexpected"
        )
    if wd_ticks:
        print(
            f"  watchdog ({args.watchdog_ms:g} ms): output forced to 0 V "
            f"for {int(tripped.sum())} of {n} ticks"
        )

    t = np.arange(n) * tick_dt
    folder = save_run(
        script="sil_plant",
        tag=args.tag,
        args=vars(args),
        channels={
            "t_s": t,
            "omega_rad_s": speed,
            "omega_meas_rad_s": speed_meas,
            "i_a": current,
            "v_cmd": v_cmd_log,
            "v_applied": v_log,
            "t_load_nm": load_log,
            "setpoint_rad_s": setpoint_log,
            "kp": kp_log,
            "ki": ki_log,
            "cmd_age_ticks": age,
            "watchdog_tripped": tripped,
            "fault_flags": fault_log,
            "lateness_us": log.lateness_us,
            "compute_us": log.compute_us,
        },
        summary={
            "overruns": log.overruns,
            "compute_median_us": float(np.median(log.compute_us)),
            "compute_max_us": float(log.compute_us.max()),
            "lateness_max_us": float(log.lateness_us.max()),
            "commands_received": int(len(got)),
            "watchdog_ticks": int(tripped.sum()),
            "fault_ticks": int(np.count_nonzero(fault_log)),
            "final_speed_rad_s": float(speed[-1]),
            **link_stats,
        },
    )
    print(f"  saved run to {folder}")
    if args.no_plot:
        return

    fig, axs = plt.subplots(3, 1, sharex=True, figsize=(9, 7))
    for ax in axs:
        ax.fill_between(
            t,
            0,
            1,
            where=tripped,
            color="r",
            alpha=0.12,
            transform=ax.get_xaxis_transform(),
            label="watchdog tripped",
        )
    axs[0].plot(t, speed, label="speed")
    axs[0].plot(t, setpoint_log, "k--", linewidth=0.8, label="setpoint")
    if fault_log.any():
        axs[0].plot(t, speed_meas, ":", linewidth=0.8, label="measured (controller sees)")
        axs[0].legend(loc="lower right")
    axs[0].set_ylabel("speed [rad/s]")
    if tripped.any():
        axs[0].legend(loc="lower right")
    axs[1].plot(t, v_log)
    axs[1].set_ylabel("voltage applied [V]")
    axs[2].plot(t, age, drawstyle="steps-post")
    axs[2].set_ylabel("command age [ticks]")
    axs[2].set_xlabel("time [s]")
    wd_txt = f"watchdog {args.watchdog_ms:g} ms" if wd_ticks else "watchdog OFF"
    over = "serial" if args.link == "serial" else "UDP"
    fig.suptitle(f"Plant over {over}: {args.ctrl_hz:g} Hz, {wd_txt}, overruns {log.overruns}/{n}")
    plt.tight_layout()
    plt.show()


if __name__ == "__main__":
    main()
