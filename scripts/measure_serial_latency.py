"""Milestone 4, step 1: how fast can the PC and the board talk over USB serial?

Upload firmware/serial_echo first. This script sends small "ping" messages and
times how long until the board echoes them back: the round-trip time (RTT).
That's the floor on how quickly a controller on the board can ever answer the
plant, before it does any math.

Each ping carries a sequence number, so a lost or garbled reply is counted
rather than silently mistimed.

Usage:
    python scripts/measure_serial_latency.py --list                # find the board's COM port
    python scripts/measure_serial_latency.py --port COM5
    python scripts/measure_serial_latency.py --port COM5 --size 64
    python scripts/measure_serial_latency.py --port loop://         # self-test, no board

Compare the RTT with the 1 ms control tick: the plant applies the board's
answer at the first tick after it arrives, so an RTT of 1.3 ms means
"command age 2 ticks".
"""

import argparse
import struct
import time

import numpy as np

from hil_sim.io.serial_link import DEFAULT_BAUD, open_serial_port

HEADER = struct.Struct("<HI")  # magic, sequence number
MAGIC = 0xA55A


def ping(port, count: int, size: int) -> tuple[np.ndarray, int, int]:
    """Send `count` pings of `size` bytes; return (rtt_ms per ping, NaN if lost; lost; garbled)."""
    size = max(size, HEADER.size)
    padding = bytes(range(1, size - HEADER.size + 1))
    rtt_ms = np.full(count, np.nan)
    lost = garbled = 0
    for seq in range(count):
        msg = HEADER.pack(MAGIC, seq) + padding
        port.reset_input_buffer()
        t0 = time.perf_counter()
        port.write(msg)
        reply = bytearray()
        deadline = t0 + 0.5
        while len(reply) < size and time.perf_counter() < deadline:
            reply += port.read(size - len(reply))  # non-blocking: returns what's there
        t1 = time.perf_counter()
        if len(reply) < size:
            lost += 1
        elif bytes(reply) != msg:
            garbled += 1
        else:
            rtt_ms[seq] = (t1 - t0) * 1000
    return rtt_ms, lost, garbled


def list_serial_ports() -> None:
    from serial.tools import list_ports

    ports = list(list_ports.comports())
    if not ports:
        print("No serial ports found. Is the board plugged in (with a data cable)?")
    for p in ports:
        print(f"  {p.device:10s} {p.description}  [{p.hwid}]")


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", help="serial port, e.g. COM5 (or loop:// to self-test)")
    ap.add_argument("--baud", type=int, default=DEFAULT_BAUD)
    ap.add_argument("--count", type=int, default=2000, help="number of pings")
    ap.add_argument(
        "--size", type=int, default=25, help="bytes per ping (25 = one framed SENSOR message)"
    )
    ap.add_argument("--list", action="store_true", help="list serial ports and exit")
    ap.add_argument("--no-plot", action="store_true")
    args = ap.parse_args()

    if args.list or not args.port:
        list_serial_ports()
        return
    size = max(args.size, HEADER.size)

    port = open_serial_port(args.port, args.baud)  # DTR/RTS held low: no board reset
    time.sleep(0.5)
    port.reset_input_buffer()

    wire_ms = 2 * size * 10 / args.baud * 1000  # 10 bits per byte, there and back
    print(
        f"pinging {args.port} at {args.baud} baud, {size}-byte messages, {args.count} times "
        f"(time on the wire alone: {wire_ms:.3f} ms round trip) ..."
    )
    rtt_ms, lost, garbled = ping(port, args.count, size)
    port.close()

    ok = rtt_ms[~np.isnan(rtt_ms)]
    if len(ok) == 0:
        print("No echoes came back. Check the port, the baud rate, and that serial_echo is on.")
        return
    p50, p90, p99 = np.percentile(ok, [50, 90, 99])
    print(
        f"  round trip: median {p50:.3f} ms   p90 {p90:.3f}   p99 {p99:.3f}   "
        f"min {ok.min():.3f}   max {ok.max():.3f} ms"
    )
    print(f"  lost {lost}, garbled {garbled} of {args.count}")
    print(
        f"  at a 1 ms tick: median reply is {int(np.ceil(p50))} tick(s) late, "
        f"p99 {int(np.ceil(p99))} tick(s)"
    )

    if args.no_plot:
        return
    import matplotlib.pyplot as plt

    fig, (ax_t, ax_h) = plt.subplots(2, 1, figsize=(9, 6))
    ax_t.plot(rtt_ms, linewidth=0.6)
    ax_t.axhline(1.0, color="r", linewidth=0.8, label="1 ms control tick")
    ax_t.set_xlabel("ping #")
    ax_t.set_ylabel("round trip [ms]")
    ax_t.legend()
    ax_h.hist(ok, bins=100, log=True)
    ax_h.axvline(1.0, color="r", linewidth=0.8)
    ax_h.set_xlabel("round trip [ms]")
    ax_h.set_ylabel("count (log)")
    fig.suptitle(f"Serial round trip: {args.port}, {args.baud} baud, {size} bytes")
    plt.tight_layout()
    plt.show()


if __name__ == "__main__":
    main()
