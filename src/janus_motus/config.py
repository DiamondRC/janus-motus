"""
Per-experiment configuration.
"""

from __future__ import annotations

import dataclasses
import json
import os
from dataclasses import dataclass
from datetime import datetime
from pathlib import Path
from typing import Any

import numpy as np
from numpy.typing import NDArray

from janus_motus import excitation as ex
from janus_motus.ck3m import Ck3mSpec
from janus_motus.rig import RigSpec
from janus_motus.trajectory import MoveSpec, TrajectorySpec, TrapezoidSpec

# Run directories are named by local start time, sortable and filename-safe.
RUN_STAMP = "%Y%m%d-%H%M%S"

# Symlink inside an experiment's record directory to its newest run.
LATEST = "latest"


@dataclass(frozen=True)
class ChirpSpec:
    """
    First-light log sweep parameters.
    """

    f_start: float
    f_end: float
    duration: float
    amplitude_fraction: float


@dataclass(frozen=True)
class MultisineSpec:
    """
    Definitive periodic multisine parameters.
    """

    f_start: float
    f_end: float
    lines: int
    period: float
    amplitude_fraction: float
    periods: int
    settle_periods: int
    pre_emphasis_db_oct: float
    pre_emphasis_pivot: float
    # Instead of 'lines': this many per octave on the grid every band shares
    # (excitation.octave_grid_lines), so overlapping bands share lines.
    lines_per_octave: float = 0.0
    # Peak counts for this band in place of the axis's safe_amplitude; only
    # where the rig allows a raised envelope (RigSpec.multisine_envelope).
    envelope_counts: float = 0.0
    # Independent random-phase multisines with the same lines and amplitudes,
    # each played for settle_periods + periods in its own capture. Their
    # spread tells nonlinear distortion from noise (frf.best_linear_
    # approximation). One keeps the deterministic swept-sine phases.
    phase_sets: int = 1
    phase_seed: int = 0

    def __post_init__(self) -> None:
        if (self.lines > 0) == (self.lines_per_octave > 0):
            raise ValueError(
                "A multisine takes 'lines' or 'lines_per_octave', exactly one"
            )
        if self.phase_sets < 1:
            raise ValueError(f"phase_sets must be at least 1, got {self.phase_sets}")

    def line_freqs(self) -> NDArray[np.float64]:
        """
        The excited frequencies, on the DFT grid of one period.
        """

        resolution = 1.0 / self.period
        if self.lines_per_octave > 0:
            return ex.octave_grid_lines(
                self.f_start, self.f_end, self.lines_per_octave, resolution
            )

        return ex.log_spaced_lines(self.f_start, self.f_end, self.lines, resolution)


def _chirp(raw: dict[str, Any]) -> ChirpSpec:
    return ChirpSpec(
        f_start=float(raw["f_start"]),
        f_end=float(raw["f_end"]),
        duration=float(raw["duration"]),
        amplitude_fraction=float(raw["amplitude_fraction"]),
    )


def _multisine(raw: dict[str, Any]) -> MultisineSpec:
    return MultisineSpec(
        f_start=float(raw["f_start"]),
        f_end=float(raw["f_end"]),
        lines=int(raw.get("lines", 0)),
        period=float(raw["period"]),
        amplitude_fraction=float(raw["amplitude_fraction"]),
        periods=int(raw["periods"]),
        settle_periods=int(raw.get("settle_periods", 1)),
        pre_emphasis_db_oct=float(raw.get("pre_emphasis_db_oct", 0.0)),
        pre_emphasis_pivot=float(raw.get("pre_emphasis_pivot", 1.0)),
        lines_per_octave=float(raw.get("lines_per_octave", 0.0)),
        envelope_counts=float(raw.get("envelope_counts", 0.0)),
        phase_sets=int(raw.get("phase_sets", 1)),
        phase_seed=int(raw.get("phase_seed", 0)),
    )


def _trajectory(raw: dict[str, Any]) -> TrajectorySpec:
    shape = str(raw.get("shape", "trapezoid"))
    if shape == "moves":
        return MoveSpec(
            waypoints=tuple(float(w) for w in raw["waypoints"]),
            velocity=float(raw["velocity"]),
            acceleration=float(raw["acceleration"]),
            dwell=float(raw.get("dwell", 0.0)),
            zero_pad=float(raw.get("zero_pad", 0.0)),
            invert=bool(raw.get("invert", False)),
        )
    if shape != "trapezoid":
        raise ValueError(
            f"Unknown trajectory shape {shape!r}; expected 'trapezoid' or 'moves'"
        )

    return TrapezoidSpec(
        duration=float(raw["duration"]),
        zero_pad=float(raw["zero_pad"]),
        slope=float(raw["slope"]),
        amplitude=float(raw["amplitude"]),
        smoothing=float(raw.get("smoothing", 0.0)),
        invert=bool(raw.get("invert", True)),
        points=int(raw["points"]) if "points" in raw else None,
    )


def _window(raw: Any) -> tuple[float, float]:
    start, end = (float(v) for v in raw)
    if end <= start:
        raise ValueError(f"Window {start:g}..{end:g} ends before it starts")

    return start, end


def new_run_dir(root: Path, now: datetime | None = None) -> Path:
    """
    Create a fresh directory for one run under 'root' and point 'latest' at it.

    Named by local start time, so a run can be matched against the lab
    logbook; a second run inside the same second gets a suffix rather
    than sharing, so no run can ever overwrite another's files.
    """

    root.mkdir(parents=True, exist_ok=True)
    stamp = (now or datetime.now()).strftime(RUN_STAMP)

    run = root / stamp
    suffix = 1
    while True:
        try:
            run.mkdir()
            break
        except FileExistsError:
            suffix += 1
            run = root / f"{stamp}-{suffix}"

    # Swapped in with a rename so 'latest' is never briefly missing.
    tmp = root / f".latest-{run.name}"
    tmp.symlink_to(run.name)
    os.replace(tmp, root / LATEST)

    return run


def latest_run_dir(root: Path) -> Path:
    """
    The most recent run's directory under 'root'.
    """

    link = root / LATEST
    if not link.is_symlink():
        raise FileNotFoundError(f"No runs recorded under {root}")

    return link.resolve()


@dataclass(frozen=True)
class ExperimentConfig:
    """
    A parsed experiment: the rig, the excitations, the axes and outputs.

    A recon config carries 'chirp' and 'multisine'; a drive config carries
    'trajectory'. Both are optional so a config need only describe the run it
    is for, and the require_* accessors name what is missing.
    """

    name: str
    rig: RigSpec
    axes: tuple[str, ...]
    out_dir: Path
    chirp: ChirpSpec | None = None
    multisine: MultisineSpec | None = None
    trajectory: TrajectorySpec | None = None
    # Seconds into the run to summarise, or None for the settled middle 80%.
    window: tuple[float, float] | None = None
    # The CK3M between the PandA and the amplifiers: when named, a closed-loop
    # LQR run kills its motors on a watchdog trip.
    ck3m: Ck3mSpec | None = None

    def record_dir(self) -> Path:
        """
        Output directory owned by this experiment; each run gets its own
        timestamped directory inside it.
        """

        return self.out_dir / self.name

    def new_run_dir(self, now: datetime | None = None) -> Path:
        """
        Create a fresh directory for one run and point 'latest' at it.
        """

        return new_run_dir(self.record_dir(), now)

    def latest_run_dir(self) -> Path:
        """
        The most recent run's directory.
        """

        return latest_run_dir(self.record_dir())

    def require_chirp(self) -> ChirpSpec:
        if self.chirp is None:
            raise ValueError(
                f"Experiment {self.name!r} has no 'chirp' section; "
                "a recon run needs one."
            )

        return self.chirp

    def require_multisine(self) -> MultisineSpec:
        if self.multisine is None:
            raise ValueError(
                f"Experiment {self.name!r} has no 'multisine' section; "
                "a recon run needs one."
            )

        return self.multisine

    def with_capture_rate(self, rate_hz: float) -> ExperimentConfig:
        """
        This experiment captured at 'rate_hz' instead of the rig's rate.
        """

        if rate_hz <= 0.0:
            raise ValueError(f"Capture rate must be positive, got {rate_hz:g} Hz")

        return dataclasses.replace(
            self, rig=dataclasses.replace(self.rig, sample_rate_hz=rate_hz)
        )

    def require_trajectory(self) -> TrajectorySpec:
        if self.trajectory is None:
            raise ValueError(
                f"Experiment {self.name!r} has no 'trajectory' section; "
                "a drive run needs one."
            )

        return self.trajectory

    @classmethod
    def from_json(cls, path: str | Path) -> ExperimentConfig:
        config_path = Path(path).resolve()
        if not config_path.is_file():
            raise FileNotFoundError(f"No experiment config at {path}")
        base = config_path.parent
        raw: dict[str, Any] = json.loads(config_path.read_text())

        def _resolve(rel: str) -> Path:
            candidate = Path(rel)
            return candidate if candidate.is_absolute() else (base / candidate)

        rig = RigSpec.from_toml(_resolve(str(raw["rig"])))
        axes = tuple(str(a) for a in raw.get("axes", rig.axis_names))
        unknown = set(axes) - set(rig.axis_names)
        if unknown:
            raise ValueError(f"Config names axes not in the rig: {sorted(unknown)}")

        return cls(
            name=str(raw["name"]),
            rig=rig,
            axes=axes,
            out_dir=_resolve(str(raw.get("out_dir", "runs"))),
            chirp=_chirp(raw["chirp"]) if "chirp" in raw else None,
            multisine=_multisine(raw["multisine"]) if "multisine" in raw else None,
            trajectory=(
                _trajectory(raw["trajectory"]) if "trajectory" in raw else None
            ),
            window=_window(raw["window"]) if "window" in raw else None,
            ck3m=Ck3mSpec.from_toml(_resolve(str(raw["ck3m"])))
            if "ck3m" in raw
            else None,
        )
