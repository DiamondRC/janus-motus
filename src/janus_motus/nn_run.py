"""
The NN controller closed on the stage, under the watchdog: its configs
(waypoint moves, a drive config's own table, or a given reference) and the
comparison with drive runs. The run itself is closed_run.run_closed with an
NnLoop (loops.py): the rest measured, the reference around it, the NN
tracking disabled until its outputs are switched to it under the watchdog,
then enabled; a trip kills the CK3M's motors and hands back.
"""

from __future__ import annotations

import dataclasses
import json
from collections.abc import Callable, Sequence
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

import numpy as np

from janus_motus.ck3m import Ck3mSpec
from janus_motus.closed_run import (
    AFTER_S,
    SETTLE_S,
    ClosedResult,
    GuardSettings,
    move_problems,
    run_closed,
)
from janus_motus.closed_run import window_counts as _window_counts
from janus_motus.config import ExperimentConfig
from janus_motus.loops import NN_STATUS_OK, NnLoop
from janus_motus.nn_model import NnConstants
from janus_motus.nn_shadow import CONTROLLERS
from janus_motus.panda import Connection, drive_pgens
from janus_motus.rig import RigSpec
from janus_motus.trajectory import MoveSpec, moves

__all__ = ["AFTER_S", "NN_STATUS_OK", "SETTLE_S", "NnRunResult"]


@dataclass(frozen=True)
class NnRunConfig:
    name: str
    rig: RigSpec
    controller: str
    out_dir: Path
    ck3m: Ck3mSpec | None = None
    block: str = "NN1"
    rate_hz: float = 10_000.0
    # Per axis, positions (um from rest) visited in order, starting and
    # ending at 0. An axis not named holds at rest.
    waypoints_um: dict[str, tuple[float, ...]] = field(default_factory=lambda: {})
    velocity_um_s: float = 50.0
    acceleration_um_s2: float = 500.0
    dwell_s: float = 0.5
    hold_s: float = 1.0  # at rest, before the first move and after the last
    # Instead of waypoints: a drive config whose own PGEN table each of its
    # axes plays (the trajectory PID1/SERVO_PID1 were measured on), with no
    # hold added, so its window means the same seconds. Other axes hold.
    drive: ExperimentConfig | None = None
    # Or the reference itself, [N, A] um from rest one row per tick (nn
    # suite builds these); played as given, no hold added.
    reference_um: Any = field(default=None, compare=False, repr=False)
    # Watchdog.
    max_error_um: float = 5.0
    max_output: float = 200.0  # DAC counts
    window_margin_um: float = 20.0  # past the moves, either way
    armed: bool = True

    @classmethod
    def from_json(cls, path: str | Path) -> NnRunConfig:
        path = Path(path)
        raw: dict[str, Any] = json.loads(path.read_text())

        def rel(p: str) -> Path:
            q = Path(p)
            return q if q.is_absolute() else path.parent / q

        known = set(cls.__dataclass_fields__)
        unknown = sorted(set(raw) - known)
        if unknown:
            raise ValueError(f"{path}: unknown fields {unknown}")
        kwargs: dict[str, Any] = {}
        for key, value in raw.items():
            if key in ("rig", "out_dir", "ck3m", "drive"):
                continue
            if key == "waypoints_um":
                kwargs[key] = {
                    str(a): tuple(float(v) for v in w)  # pyright: ignore[reportUnknownArgumentType, reportUnknownVariableType]
                    for a, w in value.items()  # pyright: ignore[reportUnknownVariableType]
                }
            else:
                kwargs[key] = value
        return cls(
            rig=RigSpec.from_toml(rel(raw["rig"])),
            out_dir=rel(raw.get("out_dir", "runs")),
            ck3m=Ck3mSpec.from_toml(rel(raw["ck3m"])) if "ck3m" in raw else None,
            drive=ExperimentConfig.from_json(rel(raw["drive"]))
            if "drive" in raw
            else None,
            **kwargs,
        )

    def __post_init__(self) -> None:
        axes = {a.name for a in self.rig.axes}
        if self.reference_um is not None and (self.waypoints_um or self.drive):
            raise ValueError("Give reference_um alone, not with waypoints or a drive")
        if self.drive is not None:
            if self.waypoints_um:
                raise ValueError("Give waypoints_um or a drive config, not both")
            if self.drive.rig.pgen_rate_hz != self.rate_hz:
                raise ValueError(
                    f"The drive table plays at {self.drive.rig.pgen_rate_hz:g} Hz, "
                    f"the NN ticks at {self.rate_hz:g} Hz: they must match"
                )
        for axis, points in self.waypoints_um.items():
            if axis not in axes:
                raise ValueError(f"waypoints_um names {axis!r}, not a rig axis")
            if len(points) < 2 or points[0] != 0 or points[-1] != 0:
                raise ValueError(
                    f"{axis}: waypoints_um must start and end at 0 (the rest), "
                    f"not {list(points)}"
                )

    @property
    def controller_dir(self) -> Path:
        return CONTROLLERS / self.controller

    def record_dir(self) -> Path:
        return self.out_dir / self.name

    def axes(self, n_axes: int) -> list[str]:
        return [a.name for a in self.rig.axes][:n_axes]


def motion_um(cfg: NnRunConfig, n_axes: int) -> np.ndarray:
    """
    The reference's motion [N, A] in um from rest, one row per tick: a hold,
    each axis's moves (shorter ones held at 0 after), a hold.
    """

    axes = cfg.axes(n_axes)
    if cfg.reference_um is not None:
        ref = np.asarray(cfg.reference_um, np.float64)
        if ref.ndim != 2 or ref.shape[1] != len(axes):
            raise ValueError(f"reference_um must be [N, {len(axes)}], not {ref.shape}")
        return ref
    if cfg.drive is not None:
        return drive_motion_um(cfg.drive, axes)
    per_axis: list[np.ndarray] = []
    for axis in axes:
        points = cfg.waypoints_um.get(axis)
        if points is None or not any(points):
            per_axis.append(np.zeros(0))
            continue
        spec = MoveSpec(
            waypoints=points,
            velocity=cfg.velocity_um_s,
            acceleration=cfg.acceleration_um_s2,
            dwell=cfg.dwell_s,
        )
        n = int(np.ceil(spec.duration * cfg.rate_hz)) + 1
        per_axis.append(moves(spec, n, cfg.rate_hz))
    longest = max((len(m) for m in per_axis), default=0)
    hold = round(cfg.hold_s * cfg.rate_hz)
    total = hold + longest + hold
    out = np.zeros((max(total, 2), len(axes)))
    for i, m in enumerate(per_axis):
        out[hold : hold + len(m), i] = m
    return out


def drive_motion_um(drive: ExperimentConfig, axes: list[str]) -> np.ndarray:
    """
    The drive config's own PGEN table for each of its axes, in um (setpoint
    units x nm_per_setpoint); the NN's other axes hold at 0.
    """

    from janus_motus.preview import build_drive

    nm_per_setpoint = drive.rig.require_pid().nm_per_setpoint
    driven: dict[str, np.ndarray] = {}
    for axis in drive.axes:
        if axis not in axes:
            raise ValueError(f"The drive config drives {axis!r}, not an NN axis")
        built = build_drive(drive, axis)
        driven[axis] = np.asarray(built.table, np.float64) * nm_per_setpoint / 1000.0
    n = max(len(v) for v in driven.values())
    out = np.zeros((n, len(axes)))
    for i, axis in enumerate(axes):
        if axis in driven:
            out[: len(driven[axis]), i] = driven[axis]
    return out


def window_counts(
    cfg: NnRunConfig, axis: str, rest: float, span_um: tuple[float, float]
) -> tuple[float, float]:
    """
    The watchdog's window (closed_run.window_counts) with this config's margin.
    """

    return _window_counts(cfg.rig, axis, rest, span_um, cfg.window_margin_um)


def check_moves(cfg: NnRunConfig, n_axes: int) -> list[str]:
    """
    Why the moves cannot run: an axis asked past the stage's allowed travel.
    """

    return move_problems(cfg.rig, cfg.axes(n_axes), motion_um(cfg, n_axes))


NnRunResult = ClosedResult


async def run_nn(
    panda: Connection,
    cfg: NnRunConfig,
    echo: Callable[[str], None] = print,
    kill: Callable[[str], Any] | None = None,
) -> NnRunResult:
    """
    The closed-loop run (closed_run.run_closed) of the NN on this config's
    motion. 'kill' kills the CK3M's motors (a Ck3mKill), called on a trip
    and on a failure while engaged.
    """

    k = NnConstants.from_export(cfg.controller_dir)
    loop = NnLoop(cfg.rig, k.n_axes, cfg.block)
    return await run_closed(
        panda,
        cfg.rig,
        loop,
        motion_um(cfg, k.n_axes),
        cfg.record_dir(),
        cfg.rate_hz,
        GuardSettings(
            max_error_um=cfg.max_error_um,
            max_output=cfg.max_output,
            window_margin_um=cfg.window_margin_um,
            armed=cfg.armed,
        ),
        echo=echo,
        kill=kill,
        extra={
            "controller": cfg.controller,
            "drive": cfg.drive.name if cfg.drive is not None else None,
            "config": {
                f.name: getattr(cfg, f.name)
                for f in dataclasses.fields(cfg)
                if f.name not in ("rig", "ck3m", "out_dir", "drive", "reference_um")
            },
        },
    )


def compare_runs(
    cfg: NnRunConfig, record: Path, against: Sequence[Path] = ()
) -> tuple[list[str], Path]:
    """
    Score an NN drive-trajectory run and the drive runs 'against' alike, per
    driven axis (nn_compare); write comparison.md and a following plot into
    the NN run. Returns (the table's lines, comparison.md).
    """

    from janus_motus import plotting
    from janus_motus.nn_compare import (
        Scored,
        metrics,
        nn_following,
        pid_following,
        run_label,
        table,
    )

    drive = cfg.drive
    if drive is None:
        raise ValueError(
            "Only an NN run made from a drive config compares with drive runs"
        )
    h5 = record / "nn_run.h5"
    names = [a.name for a in cfg.rig.axes]
    pgens = drive_pgens(cfg.rig, names)
    window = (
        f"Window {drive.window[0]:g} to {drive.window[1]:g} s"
        if drive.window is not None
        else "Window: the middle 80%"
    )
    lines = [
        f"# NN {cfg.controller} against the PID loops on {drive.name}",
        "",
        f"{window}; every figure in nm, error = setpoint - position.",
        "",
    ]
    for axis in drive.axes:
        i = names.index(axis)
        nn_err = nn_following(h5, cfg.rig, i, axis, cfg.block, pgens[axis])
        plot = record / f"{axis}_following.svg"
        plotting.save_following(
            str(plot),
            nn_err.setpoint,
            nn_err.position,
            nn_err.error,
            nn_err.sample_rate,
            f"{axis} NN trajectory following",
            output=nn_err.output,
        )
        rows = [Scored(f"NN {record.name}", nn_err, metrics(nn_err, drive.window))]
        for run in against:
            err = pid_following(drive, run, axis)
            rows.append(Scored(run_label(run), err, metrics(err, drive.window)))
        lines += [f"## {axis}", "", *table(rows), ""]
    path = record / "comparison.md"
    path.write_text("\n".join(lines) + "\n")
    return lines, path
