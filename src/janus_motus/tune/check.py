"""
`tune check-sim`: does the simulated PID loop reproduce the stage? Each
recorded SERVO_PID run in a session is replayed (its own setpoint table and
measured rest, the given gains) and compared: RMS error, where it tripped
(the run's own watchdog limit) and the error's dominant 10-80 Hz line.
"""

from __future__ import annotations

import json
import re
from dataclasses import dataclass
from pathlib import Path

import h5py
import numpy as np

from janus_motus.pid_sim import simulate_pid
from janus_motus.stage_sim import StageModel


@dataclass
class Check:
    run: str
    hw_rms: float
    sim_rms: float
    limit_nm: float | None
    hw_trip: int | None
    sim_trip: int | None
    hw_peak_hz: float
    sim_peak_hz: float


def _peak_hz(e: np.ndarray, lo: float = 10.0, hi: float = 80.0) -> float:
    if len(e) < 100:
        return float("nan")
    e = e - e.mean()
    spec = np.abs(np.fft.rfft(e * np.hanning(len(e))))
    f = np.fft.rfftfreq(len(e), 1e-4)
    m = (f >= lo) & (f <= hi)
    return float(f[m][np.argmax(spec[m])])


def _limit(trip: str | None) -> float | None:
    if not trip:
        return None
    m = re.search(r"past the ([\d,]+) nm limit", trip)
    return float(m.group(1).replace(",", "")) if m else None


def check_run(
    model: StageModel,
    gains: dict[str, float],
    run: Path,
    encoder: str = "INENC1.VAL",
) -> Check:
    """One run against the sim: 'model' reordered for the run's axis
    (StageModel.for_axis), 'encoder' that axis's."""

    meta = json.loads((run / "result.json").read_text())
    with h5py.File(run / "nn_run.h5") as f:
        sp = np.asarray(f["PGEN1.OUT.Value"][:], float)  # pyright: ignore
        pos = np.asarray(f[f"{encoder}.Value"][:], float)  # pyright: ignore
    e_hw = sp - pos * 0.256
    limit = _limit(meta["watch"].get("trip"))
    sim = simulate_pid(model, gains, sp, int(meta["rest_counts"][0]))
    e_sim = sim.error_nm
    n = len(e_hw)
    hw_trip = sim_trip = None
    if limit is not None:
        over = np.flatnonzero(np.abs(e_hw) > limit)
        hw_trip = int(over[0]) if len(over) else None
        over = np.flatnonzero(np.abs(e_sim) > limit)
        sim_trip = int(over[0]) if len(over) else None
        n = hw_trip or n
    return Check(
        run=str(run),
        hw_rms=float(np.sqrt(np.mean(e_hw[:n] ** 2))),
        sim_rms=float(np.sqrt(np.mean(e_sim[:n] ** 2))),
        limit_nm=limit,
        hw_trip=hw_trip,
        sim_trip=sim_trip,
        hw_peak_hz=_peak_hz(e_hw[:n]),
        sim_peak_hz=_peak_hz(e_sim[:n]),
    )


def servo_runs(session: Path, select: str = "") -> list[Path]:
    runs = sorted(p.parent for p in session.rglob("servo_*/*/result.json"))
    return [
        r
        for r in runs
        if r.name != "latest" and select in str(r) and (r / "nn_run.h5").exists()
    ]


def table(checks: list[Check], root: Path) -> str:
    lines = [
        "| run | HW RMS nm | sim RMS nm | ratio | HW trip | sim trip "
        "| HW peak Hz | sim peak Hz |",
        "|---|---|---|---|---|---|---|---|",
    ]
    for c in checks:
        name = str(Path(c.run).relative_to(root))
        lines.append(
            f"| {name} | {c.hw_rms:.0f} | {c.sim_rms:.0f} | {c.sim_rms / c.hw_rms:.2f} "
            f"| {c.hw_trip if c.hw_trip is not None else '-'} "
            f"| {c.sim_trip if c.sim_trip is not None else '-'} "
            f"| {c.hw_peak_hz:.1f} | {c.sim_peak_hz:.1f} |"
        )
    agree = sum((c.hw_trip is None) == (c.sim_trip is None) for c in checks)
    ratios = np.array([c.sim_rms / c.hw_rms for c in checks])
    lines += [
        "",
        f"Trips agree in {agree}/{len(checks)} runs. sim/HW RMS: median "
        f"{np.median(ratios):.2f}, range {ratios.min():.2f}-{ratios.max():.2f}.",
    ]
    return "\n".join(lines) + "\n"


__all__ = ["Check", "check_run", "servo_runs", "table"]
