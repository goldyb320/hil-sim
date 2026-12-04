"""Run logging: save every run to disk so it can be replotted and compared later.

Each run gets its own folder under logs/ (git-ignored):

    logs/20261203-213500_sil_kp0.05/
        meta.json   what produced the data: script, all arguments, git commit,
                    start time, summary numbers
        data.csv    one row per tick, one column per channel (SI units in the names)

Real-time rule: nothing here runs inside the real-time loop. The loop records
into preallocated numpy arrays, and save_run() writes them once the run is over.
File I/O can block for milliseconds, which would cause overruns.
"""

import json
import subprocess
from datetime import datetime
from pathlib import Path

import numpy as np

LOG_ROOT = Path("logs")


def _git_info() -> dict:
    """Commit hash and whether there were uncommitted changes, if git is available."""
    try:
        commit = subprocess.run(
            ["git", "rev-parse", "--short", "HEAD"], capture_output=True, text=True, check=True
        ).stdout.strip()
        dirty = bool(
            subprocess.run(
                ["git", "status", "--porcelain"], capture_output=True, text=True, check=True
            ).stdout.strip()
        )
        return {"commit": commit, "uncommitted_changes": dirty}
    except (OSError, subprocess.CalledProcessError):
        return {"commit": None, "uncommitted_changes": None}


def save_run(
    script: str,
    args: dict,
    channels: dict[str, np.ndarray],
    summary: dict | None = None,
    tag: str = "",
) -> Path:
    """Write one run to logs/<timestamp>_<script>[_<tag>]/ and return the folder."""
    lengths = {len(v) for v in channels.values()}
    if len(lengths) != 1:
        raise ValueError(f"all channels must have the same length, got {lengths}")

    started = datetime.now()
    name = f"{started:%Y%m%d-%H%M%S}_{script}" + (f"_{tag}" if tag else "")
    folder = LOG_ROOT / name
    folder.mkdir(parents=True, exist_ok=False)

    meta = {
        "script": script,
        "tag": tag,
        "saved_at": started.isoformat(timespec="seconds"),
        "git": _git_info(),
        "args": args,
        "channels": list(channels),
        "samples": lengths.pop(),
        "summary": summary or {},
    }
    (folder / "meta.json").write_text(json.dumps(meta, indent=2, default=float))

    data = np.column_stack([np.asarray(v, dtype=float) for v in channels.values()])
    np.savetxt(
        folder / "data.csv",
        data,
        delimiter=",",
        header=",".join(channels),
        comments="",
        fmt="%.9g",
    )
    return folder


def load_run(folder: str | Path) -> tuple[dict, dict[str, np.ndarray]]:
    """Read a run folder back: (meta, {channel name: array})."""
    folder = Path(folder)
    meta = json.loads((folder / "meta.json").read_text())
    data = np.genfromtxt(folder / "data.csv", delimiter=",", names=True)
    channels = {name: np.atleast_1d(data[name]) for name in data.dtype.names}
    return meta, channels


def latest_runs(count: int = 1) -> list[Path]:
    """The most recent run folders, newest last."""
    if not LOG_ROOT.exists():
        return []
    runs = sorted(p for p in LOG_ROOT.iterdir() if (p / "meta.json").exists())
    return runs[-count:]
