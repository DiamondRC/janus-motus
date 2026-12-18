"""
The NN against the PID loops on one drive trajectory, scored alike.

An NN run made from a drive config (nn run, "drive": "drive.json") plays
that config's own PGEN table, at the same 10 kHz, so its capture and a drive
capture (PID1, SERVO_PID1) follow the identical setpoint. Each is reduced to
a FollowingError (nm) and scored the same way: the drive report's window
stats over the config's window, the whole-run RMS and peak, the mean error
at constant velocity each way (the lead), and the mean over the final hold.

The NN capture is sampled on the NN's tick (10 kHz), a drive capture on the
capture clock (20 kHz); the stats are distributions over the same seconds,
so the rates do not bias them, and the end hold and lead are means.
"""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
from typing import Any

import numpy as np

from janus_motus.config import ExperimentConfig
from janus_motus.following import (
    FollowingError,
    following_error,
    load_drive_capture,
)
from janus_motus.nn_shadow import load_columns, load_outputs

# Constant velocity: where the setpoint moves at this fraction of its peak.
CRUISE_FRACTION = 0.9
END_HOLD_S = 1.0


@dataclass(frozen=True)
class Scored:
    label: str
    error: FollowingError
    metrics: dict[str, float]


# The |error| percentile sweep every run reports, with the worst case.
SWEEP = (50.0, 95.0, 99.0)


def sweep(prefix: str, error_nm: np.ndarray) -> dict[str, float]:
    e = np.abs(np.asarray(error_nm, np.float64))
    out = {f"{prefix} |e| p{p:g}": float(np.percentile(e, p)) for p in SWEEP}
    out[f"{prefix} |e| worst"] = float(e.max())
    return out


def window_error(
    error: FollowingError, window: tuple[float, float] | None
) -> np.ndarray:
    stats = error.window_stats(*(window or (None, None)))
    lo, hi = error.window(stats.start, stats.end)
    return error.error[lo:hi]


def metrics(
    error: FollowingError, window: tuple[float, float] | None
) -> dict[str, float]:
    stats = error.window_stats(*(window or (None, None)))
    out: dict[str, float] = {
        "window mean": stats.mean,
        "window std": stats.std,
        **{f"window {span:g}% range": w for span, w in stats.ranges.items()},
        "window max range": stats.max_range,
        **sweep("window", window_error(error, window)),
        "run RMS": error.rms,
        **sweep("run", error.error),
        "run peak": error.peak,
    }
    velocity = np.gradient(error.setpoint) * error.sample_rate
    peak_v = float(np.max(np.abs(velocity)))
    if peak_v > 0:
        cruise = np.abs(velocity) >= CRUISE_FRACTION * peak_v
        for name, sign in (("lead moving +", 1.0), ("lead moving -", -1.0)):
            mask = cruise & (np.sign(velocity) == sign)
            if mask.any():
                out[name] = float(np.mean(error.error[mask]))
    tail = max(1, round(END_HOLD_S * error.sample_rate))
    out["end hold mean"] = float(np.mean(error.error[-tail:]))
    return out


def nn_following(
    h5: str | Path, rig: Any, axis_index: int, axis: str, block: str, pgen: str
) -> FollowingError:
    """
    The NN capture's following error on one axis: its PGEN reference against
    its encoder, both counts, the first sample dropped as drive drops it.
    """

    encoder = rig.axis(axis).encoder
    cols = load_columns(h5, [f"{pgen}.OUT", encoder])
    out = load_outputs(h5, block, axis_index + 1)[:, axis_index]
    ts = load_columns(h5, ["PCAP.TS_START"], np.float64)[1:, 0]
    rate = 1.0 / float(np.median(np.diff(ts))) if len(ts) > 1 else float("nan")
    return following_error(
        cols[1:, 0],
        cols[1:, 1],
        rate,
        axis,
        out[1:],
        nm_per_setpoint=rig.nm_per_count,
        nm_per_count=rig.nm_per_count,
    )


def pid_following(drive: ExperimentConfig, run: Path, axis: str) -> FollowingError:
    """
    A drive run's following error, as drive's own analysis makes it (its
    loop output left out: the rig may now name another loop).
    """

    from janus_motus.experiment import capture_scale

    h5 = run / f"{axis}_trajectory.h5"
    if not h5.exists():
        raise FileNotFoundError(f"{run} has no {h5.name}")
    rig = drive.rig
    setpoint, position, _, rate = load_drive_capture(
        str(h5),
        command_field=rig.command_source,
        encoder_field=rig.axis(axis).encoder,
        time_field="PCAP.TS_START",
    )
    return following_error(
        setpoint,
        position,
        rate,
        axis,
        nm_per_setpoint=rig.require_pid().nm_per_setpoint,
        nm_per_count=rig.nm_per_count / capture_scale(drive, axis, str(h5)),
    )


def run_label(run: Path) -> str:
    """'SERVO_PID1 20261208-154144' from a drive run's manifest."""

    import json

    try:
        block = json.loads((run / "manifest.json").read_text())["pid"]["block"]
    except (OSError, KeyError, ValueError):
        block = "drive"
    return f"{block} {run.name}"


def table(rows: list[Scored]) -> list[str]:
    """
    A markdown table, one column per run, nm.
    """

    names: list[str] = []
    for r in rows:
        names += [n for n in r.metrics if n not in names]
    head = "| nm | " + " | ".join(r.label for r in rows) + " |"
    lines = [head, "|---|" + "---:|" * len(rows)]
    for n in names:
        cells = [f"{r.metrics[n]:,.1f}" if n in r.metrics else "-" for r in rows]
        lines.append(f"| {n} | " + " | ".join(cells) + " |")
    return lines
