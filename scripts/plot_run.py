"""Replot and compare saved runs from logs/.

With no arguments, plots the most recent run. Pass several run folders to
overlay them on the same axes (e.g. two gain settings, or with and without
the watchdog). The legend uses each run's tag, or its folder name.

Usage:
    python scripts/plot_run.py                      # latest run
    python scripts/plot_run.py --last 2             # overlay the two most recent runs
    python scripts/plot_run.py logs/<run1> logs/<run2>
    python scripts/plot_run.py --channels omega_rad_s i_a
    python scripts/plot_run.py --info               # print each run's settings and summary
"""

import argparse
import json
from pathlib import Path

import matplotlib.pyplot as plt

from hil_sim.runlog import latest_runs, load_run

DEFAULT_CHANNELS = ["omega_rad_s", "v_applied", "cmd_age_ticks"]


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("runs", nargs="*", help="run folders (default: the latest run)")
    ap.add_argument("--last", type=int, default=1, help="use the N most recent runs")
    ap.add_argument("--channels", nargs="+", default=DEFAULT_CHANNELS, help="channels to plot")
    ap.add_argument("--info", action="store_true", help="print settings and summary")
    args = ap.parse_args()

    folders = [Path(r) for r in args.runs] or latest_runs(args.last)
    if not folders:
        print("no runs found in logs/ yet: run scripts/sil_plant.py first")
        return

    runs = [(f, *load_run(f)) for f in folders]

    if args.info:
        for folder, meta, _ in runs:
            print(f"\n{folder}")
            print(f"  git: {meta['git']}")
            print(f"  args: {json.dumps(meta['args'])}")
            print(f"  summary: {json.dumps(meta['summary'])}")

    fig, axs = plt.subplots(
        len(args.channels), 1, sharex=True, squeeze=False, figsize=(9, 2.3 * len(args.channels))
    )
    for folder, meta, ch in runs:
        label = meta["tag"] or folder.name
        for ax, name in zip(axs[:, 0], args.channels, strict=True):
            if name not in ch:
                print(f"  {folder.name}: no channel '{name}' (has: {', '.join(ch)})")
                continue
            ax.plot(ch["t_s"], ch[name], label=label, linewidth=1)
            ax.set_ylabel(name)
    axs[-1, 0].set_xlabel("time [s]")
    axs[0, 0].legend()
    fig.suptitle("Saved run" if len(runs) == 1 else f"{len(runs)} runs compared")
    plt.tight_layout()
    plt.show()


if __name__ == "__main__":
    main()
