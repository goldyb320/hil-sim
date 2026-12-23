"""Why do ~30% of the board's replies arrive a tick late? Measure it directly.

Drives the real controller firmware (firmware/pil_controller) the way the plant
does: one SENSOR message every 1 ms on an absolute deadline, using the real
protocol. No physics, so plant compute is out of the picture. Two modes:

  --poll continuous   read the port in a tight loop all the time and timestamp
                      each COMMAND the moment it is seen: the true arrival time.
  --poll tick         read the port once per tick, at the start of the tick,
                      exactly like sil_plant.py does.

Compare them:
  * continuous shows when replies really arrive (round trip per SENSOR, and how
    many land after the next tick has started, i.e. would be "age 2").
  * tick shows what the plant sees when it only asks once per tick.
If continuous says replies arrive in ~0.6 ms but tick still sees many late
ones, data is sitting somewhere (driver or chip) until a read is asked for.
If both agree, the delay is in the link or the board, not in how we read.

The sensor values are made self-consistent (the "measured current" matches the
voltage the board last sent) so the plausibility check never trips.

Usage:
    python scripts/measure_pil_timing.py --port COM4 --poll continuous
    python scripts/measure_pil_timing.py --port COM4 --poll tick
    python scripts/measure_pil_timing.py --port COM4 --poll continuous --seconds 10 --no-plot
"""

import argparse
import time

import numpy as np

from hil_sim.io.framing import FrameReader, encode_frame
from hil_sim.io.serial_link import (
    DEFAULT_BAUD,
    MSG_COMMAND,
    MSG_SENSOR,
    SER_COMMAND,
    SER_SENSOR,
    open_serial_port,
)

R_OHM = 1.0  # motor model, only used to make the fake current consistent
KE = 0.01
OMEGA = 500.0
V_BUS = 12.0


def run(port, n: int, period_ns: int, continuous: bool):
    """Per tick / seq: send time, reply arrival time, tick-start read time, age seen."""
    reader = FrameReader()
    send_ns = np.zeros(n, dtype=np.int64)
    arrive_ns = np.zeros(n, dtype=np.int64)  # 0 = never arrived
    seen_age = np.full(n, -1, dtype=np.int64)  # at tick k: k - newest seq seen so far
    tick_read_ns = np.zeros(n, dtype=np.int64)  # when the tick-start read happened
    v_last = 0.0
    newest = -1

    def drain() -> None:
        nonlocal v_last, newest
        data = port.read(4096)
        if not data:
            return
        now = time.perf_counter_ns()
        for payload in reader.feed(data):
            if len(payload) == SER_COMMAND.size and payload[0] == MSG_COMMAND:
                _, seq, v_cmd, *_ = SER_COMMAND.unpack(payload)
                if 0 <= seq < n and arrive_ns[seq] == 0:
                    arrive_ns[seq] = now
                v_last = v_cmd
                newest = max(newest, seq)

    start = time.perf_counter_ns() + 50_000_000
    for k in range(n):
        deadline = start + k * period_ns
        # Wait for the tick. In continuous mode keep reading while we wait.
        while time.perf_counter_ns() < deadline:
            if continuous:
                drain()
        tick_read_ns[k] = time.perf_counter_ns()
        drain()  # tick start: what the plant does
        if newest >= 0:
            seen_age[k] = k - newest
        i_a = (v_last - KE * OMEGA) / R_OHM  # consistent with the last command
        frame = encode_frame(SER_SENSOR.pack(MSG_SENSOR, k, k * period_ns / 1e9, OMEGA, i_a, V_BUS))
        send_ns[k] = time.perf_counter_ns()
        port.write(frame)
    # let the last replies arrive
    end = time.perf_counter_ns() + 20_000_000
    while time.perf_counter_ns() < end:
        drain()
    return send_ns, arrive_ns, tick_read_ns, seen_age, reader


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", required=True, help="board's serial port, e.g. COM4")
    ap.add_argument("--baud", type=int, default=DEFAULT_BAUD)
    ap.add_argument("--poll", choices=["continuous", "tick"], default="continuous")
    ap.add_argument("--seconds", type=float, default=10.0)
    ap.add_argument("--hz", type=float, default=1000.0)
    ap.add_argument("--no-plot", action="store_true")
    args = ap.parse_args()

    n = int(args.seconds * args.hz)
    period_ns = int(round(1e9 / args.hz))
    port = open_serial_port(args.port, args.baud)
    time.sleep(0.7)  # > 500 ms of silence: the board starts a fresh session
    port.reset_input_buffer()
    print(f"driving {args.port} at {args.hz:g} Hz for {args.seconds:g} s, polling {args.poll} ...")
    send_ns, arrive_ns, tick_read_ns, seen_age, reader = run(
        port, n, period_ns, args.poll == "continuous"
    )
    port.close()

    got = arrive_ns > 0
    rtt_ms = (arrive_ns[got] - send_ns[got]) / 1e6
    lost = int(np.sum(~got))
    print(
        f"  frames: {reader.good_frames} good, {reader.bad_frames} bad; {lost} replies never seen"
    )

    if not got.any():
        print(
            "  No replies at all. Is pil_controller on the board, and is this its UART port "
            "(CH343 / CP210x, not the native USB port)? Check with "
            "measure_serial_latency.py --list."
        )
        return
    if args.poll == "continuous":
        p50, p90, p99 = np.percentile(rtt_ms, [50, 90, 99])
        print(
            f"  true round trip (SENSOR sent -> COMMAND seen): median {p50:.3f} ms  "
            f"p90 {p90:.3f}  p99 {p99:.3f}  max {rtt_ms.max():.3f} ms"
        )
        # Would the plant have had it at the start of the next tick?
        k = np.nonzero(got[:-1])[0]
        late = int(np.sum(arrive_ns[k] > tick_read_ns[k + 1]))
        print(
            f"  replies arriving after the next tick's read: {late} of {len(k)} "
            f"({100 * late / len(k):.1f}%)"
        )
        slack_ms = (tick_read_ns[k + 1] - arrive_ns[k]) / 1e6
        print(
            f"  spare time before the next read: median {np.median(slack_ms):.3f} ms, "
            f"min {slack_ms.min():.3f} ms"
        )
    valid = seen_age[seen_age >= 0]
    older = np.sum(valid > 1)
    print(
        f"  age seen at the start of each tick: median {np.median(valid):.0f}, "
        f"max {valid.max()}, older than 1 tick: {older} of {len(valid)} "
        f"({100 * older / len(valid):.1f}%)"
    )

    if args.no_plot:
        return
    import matplotlib.pyplot as plt

    fig, axs = plt.subplots(2, 1, figsize=(9, 6))
    seq = np.nonzero(got)[0]
    axs[0].plot(seq, rtt_ms, linewidth=0.5)
    axs[0].axhline(1.0, color="r", linewidth=0.8, label="1 ms tick")
    axs[0].set_xlabel("SENSOR seq")
    axs[0].set_ylabel("sent -> reply seen [ms]")
    axs[0].legend()
    axs[1].hist(rtt_ms, bins=100, log=True)
    axs[1].axvline(1.0, color="r", linewidth=0.8)
    axs[1].set_xlabel("sent -> reply seen [ms]")
    axs[1].set_ylabel("count (log)")
    fig.suptitle(f"PIL reply timing: {args.port}, poll {args.poll}")
    plt.tight_layout()
    plt.show()


if __name__ == "__main__":
    main()
