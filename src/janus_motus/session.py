"""
A comparison session: the controllers run the
same references, interleaved, repeated, under the watchdog, with noise
floors at the start and the end, into one report.

Items, each a set of references:
  - drive: a drive config's own PGEN table (its window, lead, end hold too);
  - moves: waypoint moves (nn_run's MoveSpec profile);
  - hold: the stage held at rest for hold_s;
  - suite: workspace-suite cases (nn_suite: drawn paths, faded to rest);
  - shape: a demonstration path (shapes.py: planar spirals, a conical
    helix), only the shape itself scored; or an injection item (shape
    "inject": passes at speed with a multisine on one axis's reference,
    analysed by injection.py). An inject shape sets every axis's reference
    itself (the multisine can be on an axis the item does not move).
Each item names the axes it moves: x alone for a comparison with the PID
(which drives x only; the NN then holds y and z at rest), or x, y, z for an
NN-only item.

Order: per repeat, per item, per case, every controller in turn, the order
reversed on alternate repeats (A B, B A, ...), so slow drift (the stage's
rest creeps by a µm an hour) and any order effect fall on both alike.

Every run is one closed_run.run_closed: the rest measured, the reference
offset by it for every controller, the watchdog, kill on trip. After a trip,
with continue_on_trip, the motors are re-armed (every arm check) after
SETTLE_AFTER_TRIP_S and the session goes on; if arming is refused it stops.

Noise floors: 'idle' (no controller: the outputs at their idle sources, the
stage on its springs) and a hold under each controller, at the start and at
the end.

Scores per run, per moved axis: RMS and the |error| sweep (p50, p95, p99,
worst); drive items add the drive window's stats, the lead and the end hold;
the 3D norm for items moving more than one axis; the outputs' range. The
summary: per item, case and controller, the mean and spread over repeats,
and the trips.
"""

from __future__ import annotations

import asyncio
import csv
import json
import subprocess
import time
import tomllib
from collections.abc import Awaitable, Callable, Sequence
from dataclasses import dataclass, field, replace
from pathlib import Path
from typing import Any

import numpy as np

from janus_motus.ck3m import Ck3mSpec
from janus_motus.closed_run import (
    PERCENTILES,
    ClosedResult,
    GuardSettings,
    following_stats,
    run_closed,
)
from janus_motus.config import ExperimentConfig, new_run_dir
from janus_motus.following import following_error
from janus_motus.loops import Loop, NnLoop, ServoLoop
from janus_motus.nn_compare import metrics as drive_metrics
from janus_motus.nn_run import NnRunConfig, drive_motion_um, motion_um
from janus_motus.nn_shadow import CONTROLLERS, load_columns
from janus_motus.nn_suite import NnSuiteConfig, load_suite, reference
from janus_motus.panda import (
    Connection,
    Steps,
    configure_clock,
    configure_pid,
    drive_pgens,
    put_mux,
    reset_board,
)
from janus_motus.rig import RigSpec

CONTROLLER_KINDS = ("nn", "servo")
ITEM_KINDS = ("drive", "moves", "hold", "suite", "shape")
# Default watchdog per controller: the NN's output is clamped to its safe
# range in the network; the PID's at MAX_OUTPUT_I (3932).
DEFAULT_GUARD: dict[str, dict[str, float]] = {
    "nn": {"max_error_um": 20.0, "max_output": 2100.0, "window_margin_um": 30.0},
    "servo": {"max_error_um": 20.0, "max_output": 4000.0, "window_margin_um": 30.0},
}
SETTLE_AFTER_TRIP_S = 2.0
BETWEEN_RUNS_S = 0.3
OVERHEAD_S = 3.0  # per run, for the estimate: puts, the rest, settle, hold


@dataclass(frozen=True)
class Item:
    name: str
    kind: str
    axes: tuple[str, ...] = ("x",)
    controllers: tuple[str, ...] | None = None  # None: the session's
    repeats: int | None = None
    guard: dict[str, float] = field(default_factory=lambda: {})
    drive: ExperimentConfig | None = None
    moves: dict[str, Any] = field(default_factory=lambda: {})
    hold_s: float = 0.0
    suite: dict[str, Any] = field(default_factory=lambda: {})
    shape: dict[str, Any] = field(default_factory=lambda: {})


@dataclass(frozen=True)
class SessionConfig:
    name: str
    rig: RigSpec
    out_dir: Path
    ck3m: Ck3mSpec | None
    items: tuple[Item, ...]
    controllers: tuple[str, ...] = ("nn", "servo")
    nn_controller: str = "v13t-stage46"
    nn_block: str = "NN1"
    repeats: int = 5
    noise_floor_s: float = 30.0
    rate_hz: float = 10_000.0
    continue_on_trip: bool = True
    # Named SERVO_PID gain sets, run as controllers of their own beside the
    # rig's ("servo"): name -> the gains that differ from the rig's.
    pid_gains: dict[str, dict[str, float]] = field(default_factory=lambda: {})
    # The axis the servo PID closes ("x", "y", "z"); None: the rig's own
    # (its [pid] feedback_source). Another axis is wired for the session and
    # the rig's idle wiring put back after it.
    pid_axis: str | None = None

    @classmethod
    def from_json(cls, path: str | Path) -> SessionConfig:
        path = Path(path)
        raw: dict[str, Any] = json.loads(path.read_text())

        def rel(p: str) -> Path:
            q = Path(p)
            return q if q.is_absolute() else path.parent / q

        known = {
            "name", "rig", "out_dir", "ck3m", "items", "controllers",
            "nn_controller", "nn_block", "repeats", "noise_floor_s", "rate_hz",
            "continue_on_trip", "pid_gains", "pid_axis",
        }  # fmt: skip
        unknown = sorted(set(raw) - known)
        if unknown:
            raise ValueError(f"{path}: unknown fields {unknown}")
        items: list[Item] = []
        for spec in raw["items"]:
            spec = dict(spec)
            drive = spec.pop("drive", None)
            kind = str(spec.pop("kind", "drive" if drive else ""))
            items.append(
                Item(
                    name=str(spec.pop("name")),
                    kind=kind,
                    axes=tuple(spec.pop("axes", ("x",))),
                    controllers=tuple(spec.pop("controllers"))
                    if "controllers" in spec
                    else None,
                    repeats=spec.pop("repeats", None),
                    guard=dict(spec.pop("guard", {})),
                    drive=ExperimentConfig.from_json(rel(drive)) if drive else None,
                    moves=dict(spec.pop("moves", {})),
                    hold_s=float(spec.pop("hold_s", 0.0)),
                    suite=dict(spec.pop("suite", {})),
                    shape=dict(spec.pop("shape", {})),
                )
            )
            if spec:
                raise ValueError(
                    f"item {items[-1].name}: unknown fields {sorted(spec)}"
                )
        return cls(
            name=str(raw["name"]),
            rig=RigSpec.from_toml(rel(raw["rig"])),
            out_dir=rel(raw.get("out_dir", "runs")),
            ck3m=Ck3mSpec.from_toml(rel(raw["ck3m"])) if "ck3m" in raw else None,
            items=tuple(items),
            controllers=tuple(raw.get("controllers", ("nn", "servo"))),
            nn_controller=str(raw.get("nn_controller", "v13t-stage46")),
            nn_block=str(raw.get("nn_block", "NN1")),
            repeats=int(raw.get("repeats", 5)),
            noise_floor_s=float(raw.get("noise_floor_s", 30.0)),
            rate_hz=float(raw.get("rate_hz", 10_000.0)),
            continue_on_trip=bool(raw.get("continue_on_trip", True)),
            pid_gains={
                str(k): load_pid_gains(v, rel)
                for k, v in raw.get("pid_gains", {}).items()
            },
            pid_axis=str(raw["pid_axis"]) if "pid_axis" in raw else None,
        )

    def __post_init__(self) -> None:
        if self.rewires:
            used_servo = "servo" in self.controllers or any(
                "servo" in (i.controllers or ()) for i in self.items
            )
            if used_servo:
                raise ValueError(
                    f"pid_axis {self.pid_axis}: the rig's own PID gains are for "
                    f"{self.rig.pid_axis().name}; run named pid_gains on "
                    f"{self.pid_axis}, not 'servo'"
                )
        for name, gains in self.pid_gains.items():
            if name in CONTROLLER_KINDS:
                raise ValueError(f"pid_gains: {name!r} is a controller kind")
            unknown = sorted(set(gains) - set(self.rig.require_pid().gains))
            if unknown:
                raise ValueError(f"pid_gains {name}: not rig PID gains: {unknown}")
        used = set(self.controllers) | {
            c for i in self.items for c in (i.controllers or ())
        }
        for c in sorted(used):
            if c not in CONTROLLER_KINDS and c not in self.pid_gains:
                raise ValueError(
                    f"controller {c!r} is not one of {CONTROLLER_KINDS} "
                    f"or a pid_gains name {sorted(self.pid_gains)}"
                )
        names = [i.name for i in self.items]
        if len(set(names)) != len(names):
            raise ValueError(f"item names must be unique: {names}")
        for item in self.items:
            if item.kind not in ITEM_KINDS:
                raise ValueError(
                    f"item {item.name}: kind {item.kind!r} not in {ITEM_KINDS}"
                )
            servo = [
                c for c in self.controllers_for(item) if self.kind_of(c) == "servo"
            ]
            if servo and tuple(item.axes) != (self.servo_axis,):
                raise ValueError(
                    f"item {item.name}: the servo PID closes one axis, "
                    f"{self.servo_axis} here (pid_axis), so an item it runs must "
                    f"move {self.servo_axis} alone, not {list(item.axes)}"
                )
            if item.kind == "drive" and item.drive is None:
                raise ValueError(f"item {item.name}: a drive item needs 'drive'")
            if item.kind == "drive" and item.drive is not None:
                if tuple(item.drive.axes) != tuple(item.axes):
                    raise ValueError(
                        f"item {item.name}: the drive config moves "
                        f"{list(item.drive.axes)}, the item says {list(item.axes)}"
                    )

    def controllers_for(self, item: Item) -> tuple[str, ...]:
        return item.controllers or self.controllers

    def kind_of(self, controller: str) -> str:
        """nn or servo: a pid_gains name is the servo PID with its gains."""

        return "servo" if controller in self.pid_gains else controller

    @property
    def servo_axis(self) -> str:
        """The axis the servo PID closes: pid_axis, or the rig's own."""

        if self.pid_axis is not None:
            return self.pid_axis
        return self.rig.pid_axis().name if self.rig.pid is not None else "x"

    @property
    def axis_rig(self) -> RigSpec:
        """The rig with its PID on servo_axis (the rig itself by default)."""

        if self.pid_axis is None or self.rig.pid is None:
            return self.rig
        return self.rig.with_pid_axis(self.pid_axis)

    @property
    def rewires(self) -> bool:
        """True when the session moves the PID off the rig's own axis."""

        return self.axis_rig is not self.rig

    def rig_for(self, controller: str) -> RigSpec:
        """
        The rig with the PID on servo_axis, its gains replaced by the
        controller's pid_gains.
        """

        rig = self.axis_rig
        if controller not in self.pid_gains:
            return rig
        pid = rig.require_pid()
        gains = {**pid.gains, **self.pid_gains[controller]}
        return replace(rig, pid=replace(pid, gains=gains))

    def repeats_for(self, item: Item) -> int:
        return self.repeats if item.repeats is None else int(item.repeats)

    def guard_for(self, item: Item, controller: str) -> GuardSettings:
        g = {**DEFAULT_GUARD[self.kind_of(controller)], **item.guard}
        return GuardSettings(
            max_error_um=float(g["max_error_um"]),
            max_output=float(g["max_output"]),
            window_margin_um=float(g["window_margin_um"]),
        )


@dataclass(frozen=True)
class Case:
    """One reference of an item: [N, 3] um from rest (all rig axes), and
    the samples scored (the path; for drive/moves/hold, all of it)."""

    name: str
    motion_um: np.ndarray
    scored: slice
    # The scored stretches (first row, end row); () for scored alone. An
    # arcs shape scores each arc, not the hops between.
    segments: tuple[tuple[int, int], ...] = ()
    # An inject shape's multisine and windows (shapes._inject), else {}.
    inject: dict[str, Any] = field(default_factory=lambda: {})

    def spans(self) -> tuple[tuple[int, int], ...]:
        return self.segments or ((self.scored.start, self.scored.stop),)

    def samples(self) -> np.ndarray:
        """
        The capture samples scored: table row r is sample r + 1.
        """

        return np.concatenate([np.arange(a + 1, b + 1) for a, b in self.spans()])


def item_cases(cfg: SessionConfig, item: Item) -> list[Case]:
    """
    Every reference an item plays, as all three axes' motion (the axes the
    item does not move held at 0).
    """

    axes = [a.name for a in cfg.rig.axes][:3]
    keep = [axes.index(a) for a in item.axes]

    def only(m: np.ndarray) -> np.ndarray:
        out = np.zeros((len(m), 3))
        out[:, keep] = m[:, keep]
        return out

    if item.kind == "drive":
        assert item.drive is not None
        m = drive_motion_um(item.drive, axes)
        return [Case(item.name, only(m), slice(0, len(m)))]
    if item.kind == "shape":
        from janus_motus.shapes import build

        built = build(item.shape, cfg.rig, cfg.rate_hz)
        inject: dict[str, Any] = dict(built.info.get("inject", {}))  # type: ignore[arg-type]
        return [
            Case(
                item.name,
                only(built.motion_um) if not inject else built.motion_um,
                built.scored,
                built.spans(),
                inject,
            )
        ]
    if item.kind == "hold":
        n = round(item.hold_s * cfg.rate_hz)
        return [Case(item.name, np.zeros((n, 3)), slice(0, n))]
    if item.kind == "moves":
        moves = {**item.moves}
        nn_cfg = NnRunConfig(
            name=item.name,
            rig=cfg.rig,
            controller=cfg.nn_controller,
            out_dir=cfg.out_dir,
            rate_hz=cfg.rate_hz,
            waypoints_um={
                a: tuple(map(float, w)) for a, w in moves.pop("waypoints_um").items()
            },
            **moves,
        )
        m = motion_um(nn_cfg, 3)
        return [Case(item.name, only(m), slice(0, len(m)))]
    # suite
    suite_cfg = NnSuiteConfig(
        name=item.name,
        rig=cfg.rig,
        controller=cfg.nn_controller,
        out_dir=cfg.out_dir,
        rate_hz=cfg.rate_hz,
        **suite_kwargs(item.suite),
    )
    suite = load_suite(suite_cfg)
    cases: list[Case] = []
    for c in suite.cases:
        ref, path = reference(c, cfg.rate_hz)
        m = only(ref)
        if np.abs(m).max() == 0 and np.abs(ref).max() > 0:
            continue  # nothing on the item's axes
        cases.append(Case(c.name, m, path))
    return cases


def capture_columns(cfg: SessionConfig, loop: Loop) -> dict[str, Any]:
    """The capture's reference and position columns per axis, and the units."""

    pgens = drive_pgens(cfg.rig, loop.axes)
    return {
        "axes": list(loop.axes),
        "ref": [f"{pgens[a]}.OUT" for a in loop.axes],
        "pos": [cfg.rig.axis(a).encoder for a in loop.axes],
        "counts_per_unit": loop.counts_per_unit,
        "nm_per_count": cfg.rig.nm_per_count,
        "rate_hz": cfg.rate_hz,
    }


def suite_kwargs(raw: dict[str, Any]) -> dict[str, Any]:
    out: dict[str, Any] = {}
    for key, value in raw.items():
        out[key] = tuple(value) if isinstance(value, list) else value  # pyright: ignore[reportUnknownArgumentType]
    return out


def load_pid_gains(
    spec: str | dict[str, Any], rel: Callable[[str], Path]
) -> dict[str, float]:
    """A pid_gains entry: {gain: value}, or a TOML file's [pid.gains] (as
    tune's gains.toml)."""

    if isinstance(spec, dict):  # keys starting "_" are notes
        return {str(k): float(v) for k, v in spec.items() if not str(k).startswith("_")}
    raw = tomllib.loads(rel(spec).read_text())
    return {str(k): float(v) for k, v in raw["pid"]["gains"].items()}


def make_loop(cfg: SessionConfig, controller: str) -> Loop:
    if controller == "nn":
        return NnLoop(cfg.rig, 3, cfg.nn_block)
    return ServoLoop(cfg.rig_for(controller))


@dataclass
class RunRow:
    item: str
    case: str
    controller: str
    repeat: int
    record: str
    tripped: str | None
    rest: list[int]
    scores: dict[str, float]


def score_run(
    cfg: SessionConfig, item: Item, case: Case, loop: Loop, result: ClosedResult
) -> dict[str, float]:
    """
    The run's scores (module docstring) over the case's scored samples.
    """

    if not result.h5.exists():
        return {}
    rig = cfg.rig
    moved: list[str] = list(item.axes)
    first = moved[0]
    pgens = list(drive_pgens(rig, loop.axes).values())
    # Capture sample s holds table row s - 1.
    sl = case.samples()
    stats = following_stats(result.h5, rig, loop, pgens, loop.counts_per_unit, sl)
    scores: dict[str, float] = {}
    for axis in loop.axes:
        if axis not in stats:
            continue
        tag = axis if axis in moved else f"{axis} (held)"
        for key, value in stats[axis].items():
            scores[f"{tag} {key}"] = value
    if len(moved) > 1:
        encoders = [rig.axis(a).encoder for a in loop.axes]
        pos = load_columns(result.h5, encoders).astype(np.float64)
        ref = load_columns(result.h5, [f"{p}.OUT" for p in pgens]).astype(np.float64)
        idx = [loop.axes.index(a) for a in moved]
        diff = (
            ref[sl[sl < len(pos)]][:, idx] * loop.counts_per_unit
            - pos[sl[sl < len(pos)]][:, idx]
        ) * rig.nm_per_count
        norm: np.ndarray = np.sqrt((diff**2).sum(axis=1))
        if norm.size:
            scores["3D rms_nm"] = float(np.sqrt(np.mean(norm**2)))
            for p in PERCENTILES:
                scores[f"3D p{p:g}_nm"] = float(np.percentile(norm, p))
            scores["3D max_nm"] = float(norm.max())
    if item.kind == "drive" and item.drive is not None:
        i = loop.axes.index(first)
        pos = load_columns(result.h5, [rig.axis(first).encoder])[:, 0]
        ref = load_columns(result.h5, [f"{pgens[i]}.OUT"])[:, 0]
        ts = load_columns(result.h5, ["PCAP.TS_START"], np.float64)[:, 0]
        rate = 1.0 / float(np.median(np.diff(ts[1:]))) if len(ts) > 2 else cfg.rate_hz
        err = following_error(
            ref[1:].astype(float) * loop.counts_per_unit,
            pos[1:].astype(float),
            rate,
            first,
            nm_per_setpoint=rig.nm_per_count,
            nm_per_count=rig.nm_per_count,
        )
        for key, value in drive_metrics(err, item.drive.window).items():
            scores[f"drive {key}"] = value
    return scores


async def idle_floor(
    panda: Connection, cfg: SessionConfig, seconds: float, path: Path
) -> dict[str, dict[str, float]]:
    """
    The stage on its springs, no controller driving (every output at its
    idle source): each axis's position about its mean, nm (std and the
    |deviation| sweep).
    """

    rig = cfg.rig
    axes = [a.name for a in rig.axes][:3]
    encoders = [rig.axis(a).encoder for a in axes]
    pgen = rig.pgen_block
    clock = rig.clock_block
    n = round(seconds * cfg.rate_hz)
    try:
        await panda.put(f"{pgen}.ENABLE", "ZERO")
        await panda.put(f"{pgen}.TRIG", f"{clock}.OUT")
        await configure_clock(panda, clock, cfg.rate_hz, tick=True)
        await panda.put(f"{clock}.ENABLE", "ONE")
        await panda.put(f"{pgen}.TABLE", ["0"] * n)
        await panda.put(f"{pgen}.REPEATS", "1")
        for enc in encoders:
            await panda.put(f"{enc}.CAPTURE", "Value")
        await panda.put("PCAP.TS_START.CAPTURE", "Value")
        await put_mux(panda, "PCAP.ENABLE", f"{pgen}.ACTIVE")
        await panda.put("PCAP.GATE", "ONE")
        await panda.put("PCAP.TRIG", f"{clock}.OUT")
        await panda.put("PCAP.TRIG_EDGE", "Rising")

        async def _start() -> None:
            await panda.put(f"{pgen}.ENABLE", "ONE")

        await panda.capture(str(path), _start)
    finally:
        steps = Steps()
        await steps.put(panda, f"{pgen}.ENABLE", "ZERO")
        await steps.put(panda, f"{clock}.ENABLE", "ZERO")
        await steps.run(panda.disarm())
    pos = load_columns(path, encoders).astype(np.float64)
    out: dict[str, dict[str, float]] = {}
    for i, axis in enumerate(axes):
        dev = (pos[:, i] - pos[:, i].mean()) * rig.nm_per_count
        d = np.abs(dev)
        s = {"std_nm": float(dev.std())}
        for p in PERCENTILES:
            s[f"p{p:g}_nm"] = float(np.percentile(d, p))
        s["max_nm"] = float(d.max())
        out[axis] = s
    return out


@dataclass(frozen=True)
class PlannedRun:
    item: Item
    case: Case
    controller: str
    repeat: int


def plan(cfg: SessionConfig) -> list[PlannedRun]:
    """
    Every run in order: per repeat, item, case, the controllers in turn,
    their order reversed on odd repeats.
    """

    cases = {item.name: item_cases(cfg, item) for item in cfg.items}
    runs: list[PlannedRun] = []
    top = max(cfg.repeats_for(i) for i in cfg.items)
    for rep in range(top):
        for item in cfg.items:
            if rep >= cfg.repeats_for(item):
                continue
            order = list(cfg.controllers_for(item))
            if rep % 2:
                order.reverse()
            for case in cases[item.name]:
                for c in order:
                    runs.append(PlannedRun(item, case, c, rep))
    return runs


def estimate_s(cfg: SessionConfig, runs: Sequence[PlannedRun]) -> float:
    body = sum(len(r.case.motion_um) / cfg.rate_hz + OVERHEAD_S for r in runs)
    floors = 2 * (len(cfg.controllers) + 1) * (cfg.noise_floor_s + OVERHEAD_S)
    return body + floors


def git_state() -> dict[str, str]:
    root = Path(__file__).resolve().parents[2]

    def git(*args: str) -> str:
        try:
            return subprocess.run(
                ["git", *args], cwd=root, capture_output=True, text=True, check=True
            ).stdout.strip()
        except (OSError, subprocess.CalledProcessError):
            return "?"

    return {
        "commit": git("rev-parse", "--short", "HEAD"),
        "dirty": str(bool(git("status", "--porcelain"))),
    }


Rearm = Callable[[Sequence[str]], Awaitable[tuple[list[str], list[str]]]]


async def wire_pid_axis(
    panda: Connection, cfg: SessionConfig, echo: Callable[[str], None] = print
) -> None:
    """
    The servo PID onto the session's pid_axis, when that is not the rig's
    own: the board's idle state for that axis (its amplifier command on the
    PID, every other at ZERO). The PID is held in reset (output 0) while the
    routes change, so every amplifier command goes from 0 to 0.
    """

    if not cfg.rewires:
        return
    rig = cfg.axis_rig
    pid = rig.require_pid()
    await panda.put(f"{pid.block}.INIT", "ONE")
    await reset_board(panda, rig)
    echo(
        f"{pid.block} wired to {cfg.servo_axis} ({pid.feedback_source} -> "
        f"{rig.pid_axis().dac}); the other axes' commands at ZERO."
    )


async def unwire_pid_axis(
    panda: Connection, cfg: SessionConfig, echo: Callable[[str], None] = print
) -> None:
    """The rig's own idle wiring back after wire_pid_axis (same 0-to-0 order)."""

    if not cfg.rewires:
        return
    pid = cfg.rig.require_pid()
    await panda.put(f"{pid.block}.INIT", "ONE")
    await reset_board(panda, cfg.rig)
    await configure_pid(panda, pid)  # its feedback (and gains) the rig's again
    echo(f"{pid.block} wired back to {cfg.rig.pid_axis().name} (the rig's idle).")


async def check_table_lengths(
    panda: Connection, cfg: SessionConfig, runs: Sequence[PlannedRun]
) -> None:
    """
    Refuse the session, before anything moves, if a reference has more points
    than the PandA's PGEN table holds (the server's TABLE.MAX_LENGTH): the
    write would otherwise fail mid-session, at that run. A board that does
    not report the limit is not checked.
    """

    from janus_motus.profile import PreflightError

    try:
        limit = int(await panda.get(f"{cfg.rig.pgen_block}.TABLE.MAX_LENGTH"))
    except Exception:  # noqa: BLE001 - no limit reported, nothing to check
        return
    if limit <= 0:  # not a limit (a board that does not report one)
        return
    longest: dict[str, int] = {}
    for run in runs:
        n = len(run.case.motion_um)
        if n > limit:
            longest[run.case.name] = max(n, longest.get(run.case.name, 0))
    if longest:
        rate = cfg.rate_hz
        raise PreflightError(
            [
                f"{name}: {n:,} points ({n / rate:,.1f} s), over the PGEN table's "
                f"{limit:,} ({limit / rate:,.1f} s): shorten it"
                for name, n in sorted(longest.items())
            ]
        )


async def run_session(
    panda: Connection,
    cfg: SessionConfig,
    echo: Callable[[str], None] = print,
    kill: Callable[[str], Any] | None = None,
    rearm: Rearm | None = None,
) -> tuple[Path, list[RunRow], dict[str, Any]]:
    """
    The whole session (module docstring). Writes session.json, runs.csv and
    summary.md as it goes (rewritten after every run).
    """

    runs = plan(cfg)
    await check_table_lengths(panda, cfg, runs)
    record = new_run_dir(cfg.out_dir / cfg.name)
    idn = ""
    try:
        idn = " ".join(await panda.query("*IDN?"))  # type: ignore[attr-defined]
    except Exception:  # noqa: BLE001 - a record, not a check
        idn = "?"
    meta: dict[str, Any] = {
        "name": cfg.name,
        "idn": idn,
        "git": git_state(),
        "nn_controller": cfg.nn_controller,
        "started": time.strftime("%Y-%m-%dT%H:%M:%S"),
        "planned_runs": len(runs),
        "floors": {},
        "trips": [],
    }
    rows: list[RunRow] = []
    all_axes = [a.name for a in cfg.rig.axes][:3]
    # The stage before each run's reference (the loop holding still, just
    # released) against the start floor's hold: a mode left ringing by the
    # runs before shows here first (y's 122 Hz, 2026-12-15, grew run to run).
    quiet: dict[str, float] = {}
    ringing: list[str] = []

    async def floors(when: str) -> bool:
        echo(f"Noise floor ({when}): idle {cfg.noise_floor_s:g} s")
        meta["floors"][f"{when} idle"] = await idle_floor(
            panda, cfg, cfg.noise_floor_s, record / f"floor_{when}_idle.h5"
        )
        hold = Item(
            name=f"floor_{when}",
            kind="hold",
            hold_s=cfg.noise_floor_s,
            axes=(cfg.servo_axis,),
        )
        case = item_cases(cfg, hold)[0]
        for c in cfg.controllers:
            echo(f"Noise floor ({when}): {c} holding {cfg.noise_floor_s:g} s")
            ok = await one(
                PlannedRun(hold, case, c, 0), record / f"floor_{when}", floor=when
            )
            if not ok:
                return False
        return True

    async def one(run: PlannedRun, root: Path, floor: str | None = None) -> bool:
        loop = make_loop(cfg, run.controller)
        idx = [all_axes.index(a) for a in loop.axes]
        motion = run.case.motion_um[:, idx]
        result = await run_closed(
            panda,
            cfg.rig_for(run.controller),
            loop,
            motion,
            root / run.case.name / f"{run.controller}_{run.repeat}",
            cfg.rate_hz,
            cfg.guard_for(run.item, run.controller),
            echo=lambda _: None,
            kill=kill,
            extra={
                "session": cfg.name,
                "item": run.item.name,
                "case": run.case.name,
                "scored": [list(span) for span in run.case.spans()],
                **(
                    {"inject": run.case.inject, "columns": capture_columns(cfg, loop)}
                    if run.case.inject
                    else {}
                ),
            },
        )
        scores = score_run(cfg, run.item, run.case, loop, result)
        row = RunRow(
            run.item.name if floor is None else f"floor {floor}",
            run.case.name,
            run.controller,
            run.repeat,
            str(result.record),
            result.watch.trip,
            result.rest,
            scores,
        )
        rows.append(row)
        if floor == "start" and not result.tripped:
            # The held floor's worst in its capture (the watch's own max
            # includes the release's pull-in).
            worst = scores.get(f"{run.item.axes[0]} max_error_nm")
            quiet.setdefault(
                run.controller,
                float(worst) if worst is not None else result.watch.max_error,
            )
        still = result.watch.still_max_error
        limit = max(STILL_FACTOR * quiet.get(run.controller, np.inf), STILL_MIN_NM)
        if floor is None and still > limit:
            ringing.append(
                f"{run.item.name} rep {run.repeat + 1}: {still:,.0f} nm still, "
                f"limit {limit:,.0f}"
            )
        elif floor is None:
            ringing.clear()
        key = f"{run.item.axes[0]} rms_error_nm"
        echo(
            f"    {run.controller}: RMS {scores.get(key, float('nan')):,.1f} nm, "
            f"p99 {scores.get(f'{run.item.axes[0]} p99_error_nm', float('nan')):,.1f}, "
            f"worst {scores.get(f'{run.item.axes[0]} max_error_nm', float('nan')):,.1f}"
            + (f"; TRIPPED: {result.watch.trip}" if result.tripped else "")
        )
        write(record, cfg, meta, rows)
        await asyncio.sleep(BETWEEN_RUNS_S)
        if len(ringing) >= STILL_RUNS:
            why = "the stage is ringing before its runs: " + "; ".join(ringing)
            meta["stopped"] = why
            echo(
                f"Stopping the session: {why} (start floor's worst x{STILL_FACTOR:g})."
            )
            return False
        if not result.tripped:
            return True
        meta["trips"].append(
            {
                "item": row.item,
                "case": row.case,
                "controller": row.controller,
                "why": row.tripped,
            }
        )
        if not cfg.continue_on_trip or rearm is None:
            echo("Stopping the session at the trip.")
            return False
        await asyncio.sleep(SETTLE_AFTER_TRIP_S)
        lines, refused = await rearm(all_axes)
        for line in lines:
            echo(f"    {line}")
        if refused:
            echo("Re-arming refused: " + "; ".join(refused) + ". Stopping the session.")
            return False
        return True

    await wire_pid_axis(panda, cfg, echo)
    try:
        ok = await floors("start")
        n = 0
        for run in runs if ok else []:
            n += 1
            echo(
                f"[{n}/{len(runs)}] {run.item.name}/{run.case.name} "
                f"rep {run.repeat + 1}: {run.controller}"
            )
            if not await one(run, record / run.item.name / f"rep{run.repeat + 1}"):
                ok = False
                break
        if ok:
            await floors("end")
        if cfg.pid_gains:
            # The rig's own gains back on the PID (a variant may have run last).
            await configure_pid(panda, cfg.rig.require_pid())
            echo("Rig PID gains restored.")
    finally:
        await unwire_pid_axis(panda, cfg, echo)
    meta["finished"] = time.strftime("%Y-%m-%dT%H:%M:%S")
    meta["completed"] = ok
    write(record, cfg, meta, rows)
    return record, rows, meta


# The stage still before a run's reference may reach STILL_FACTOR x the start
# floor's worst hold error (and STILL_MIN_NM) for fewer than STILL_RUNS runs
# in a row before the session stops.
STILL_FACTOR = 3.0
STILL_MIN_NM = 150.0
STILL_RUNS = 2

# Columns of the summary: per item kind.
SUMMARY_KEYS = (
    "rms_error_nm",
    "p50_error_nm",
    "p95_error_nm",
    "p99_error_nm",
    "max_error_nm",
)
DRIVE_KEYS = (
    "drive window std",
    "drive window 95% range",
    "drive window |e| p99",
    "drive window |e| worst",
    "drive lead moving +",
    "drive lead moving -",
    "drive end hold mean",
)


def summary(
    cfg: SessionConfig, meta: dict[str, Any], rows: Sequence[RunRow]
) -> list[str]:
    """
    Per item, case and controller: mean ± std over the repeats (n), trips.
    """

    lines = [
        f"# Session {cfg.name}",
        "",
        f"Board: {meta.get('idn', '?')}. janus: {meta.get('git', {})}. NN: "
        f"{cfg.nn_controller}. Started {meta.get('started')}, finished "
        f"{meta.get('finished', '(running)')}; "
        f"{sum(1 for r in rows if not r.item.startswith('floor '))} of "
        f"{meta.get('planned_runs')} runs, plus the noise floors; trips: "
        f"{len(meta.get('trips', []))}.",
        "",
        "Every figure in nm: mean ± std over the repeats (n). Errors are "
        "|reference − position| per moved axis, from the measured rest.",
        "",
    ]
    floors = meta.get("floors", {})
    if floors:
        lines += ["## Noise floors (idle: no controller, the stage on its springs)", ""]
        lines += [
            "| when | axis | std | p50 | p95 | p99 | worst |",
            "|---|---|---:|---:|---:|---:|---:|",
        ]
        for when, axes in floors.items():
            for axis, s in axes.items():
                lines.append(
                    f"| {when} | {axis} | {s['std_nm']:.1f} | {s['p50_nm']:.1f} | "
                    f"{s['p95_nm']:.1f} | {s['p99_nm']:.1f} | {s['max_nm']:.1f} |"
                )
        lines.append("")

    groups: dict[tuple[str, str, str], list[RunRow]] = {}
    for r in rows:
        groups.setdefault((r.item, r.case, r.controller), []).append(r)
    items = list(dict.fromkeys(r.item for r in rows))
    for item in items:
        spec = next((i for i in cfg.items if i.name == item), None)
        axis = spec.axes[0] if spec else cfg.servo_axis
        keys = [f"{axis} {k}" for k in SUMMARY_KEYS]
        if spec and len(spec.axes) > 1:
            keys = ["3D rms_nm", "3D p50_nm", "3D p95_nm", "3D p99_nm", "3D max_nm"]
        if spec and spec.kind == "drive":
            keys += list(DRIVE_KEYS)
        heads = [k.replace("_error_nm", "").replace("_nm", "") for k in keys]
        lines += [f"## {item}", ""]
        lines += [
            "| case | controller | n | trips | " + " | ".join(heads) + " |",
            "|---|---|---:|---:|" + "---:|" * len(keys),
        ]
        for (it, case, ctrl), rs in groups.items():
            if it != item:
                continue
            ok = [r for r in rs if not r.tripped]
            cells: list[str] = []
            for k in keys:
                v = np.array([r.scores[k] for r in ok if k in r.scores], float)
                if v.size == 0:
                    cells.append("-")
                elif v.size == 1:
                    cells.append(f"{v[0]:,.1f}")
                else:
                    cells.append(f"{v.mean():,.1f} ± {v.std(ddof=1):,.1f}")
            trips = len(rs) - len(ok)
            lines.append(
                f"| {case} | {ctrl} | {len(ok)} | {trips} | " + " | ".join(cells) + " |"
            )
        lines.append("")
    if meta.get("trips"):
        lines += ["## Trips", ""]
        lines += [
            f"- {t['item']}/{t['case']} {t['controller']}: {t['why']}"
            for t in meta["trips"]
        ]
    return lines


def write(
    record: Path, cfg: SessionConfig, meta: dict[str, Any], rows: Sequence[RunRow]
) -> None:
    (record / "session.json").write_text(
        json.dumps({**meta, "runs": [r.__dict__ for r in rows]}, indent=2, default=str)
    )
    keys = sorted({k for r in rows for k in r.scores})
    with (record / "runs.csv").open("w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["item", "case", "controller", "repeat", "tripped", "record", *keys])
        for r in rows:
            w.writerow(
                [r.item, r.case, r.controller, r.repeat + 1, r.tripped or "", r.record]
                + [r.scores.get(k, "") for k in keys]
            )
    (record / "summary.md").write_text("\n".join(summary(cfg, meta, rows)) + "\n")


__all__ = ["CONTROLLERS", "SessionConfig", "plan", "run_session"]
