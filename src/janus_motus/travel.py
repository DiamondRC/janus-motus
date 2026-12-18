"""
Find the stage's end stops: each axis's end in both directions, then each
corner, two axes driven together.

The stage is a flexure on springs, so a held command is a held position.
A search pushes one way in slow, smooth ramps (out, hold, back to zero),
one capture per level, each level a little further than the last, and
stops at the first level that touches: where the stage stops following the
spring's straight line. The first level is small and sets the spring
constant; the search then jumps to approach_um and steps step_um at a time,
so it overshoots the stop by at most about one step. It never commands
past the axis's travel_search.

A corner search drives two axes together, each from its own PGEN, along
the line to the two ends just found (a fraction s of each end's command),
s rising until either axis touches. A square stop is met near s = 1; a
round one near 0.7.

A run directory:
  report.md     every end and corner, the span per axis, a suggested
                safe_offset
  travel.json   the config as run
  <search>/     <search>_lNN.h5 (each level's capture), <search>_lNN.json
                (what was played, what the stage did) and result.json
"""

from __future__ import annotations

import asyncio
import dataclasses
import itertools
import json
import math
from collections.abc import Awaitable, Callable, Sequence
from dataclasses import dataclass
from datetime import UTC, datetime
from pathlib import Path
from typing import Any

import h5py
import numpy as np
from numpy.typing import NDArray

from janus_motus.ck3m import Ck3mSpec, read_values
from janus_motus.ck3m_motors import ArmAxes
from janus_motus.config import latest_run_dir, new_run_dir
from janus_motus.panda import Connection, Panda, drive_pgens, run_multi_capture
from janus_motus.profile import (
    Checks,
    PreflightError,
    ReadCk3m,
    _set_aside,  # pyright: ignore[reportPrivateUsage]
    check_ck3m,
    check_panda,
)
from janus_motus.rig import RigSpec

Array = NDArray[np.float64]

RESULT = "result.json"


@dataclass(frozen=True)
class TravelConfig:
    name: str
    out_dir: Path
    rig: RigSpec
    axes: tuple[str, ...]
    ck3m: Ck3mSpec | None = None
    corners: bool = True
    start_counts: float = 300.0  # the first level: well inside the travel
    approach_um: float = 600.0  # where the second level jumps to
    # Per end ("x+"), in place of approach_um: e.g. where a run before was free.
    approach_um_by_end: dict[str, float] = dataclasses.field(
        default_factory=dict[str, float]
    )
    ends: tuple[str, ...] = ()  # the end searches to run ("x+", ...); () all
    step_um: float = 40.0  # each level after, and each corner step: the most
    # a search pushes past a stop
    refine: int = 2  # then halve back between free and touched this often
    max_um: float = 1000.0  # give up looking past this displacement
    corner_start: float = 0.6  # first corner level, a fraction of the ends
    corner_max: float = 1.2  # the furthest a corner may go, the same way
    ramp_s: float = 1.5
    hold_s: float = 0.5
    rest_s: float = 0.5
    # Contact: the stage gained under stall_ratio of what its spring gives,
    # from the furthest level that did not touch to this one (so a spring
    # that stiffens gradually never counts), or its slope at the top of the
    # ramp fell under slope_ratio of mid-ramp.
    stall_ratio: float = 0.5
    slope_ratio: float = 0.5
    usable_fraction: float = 0.875  # of the measured end, for safe_offset (1.4/1.6)
    raw: dict[str, Any] = dataclasses.field(default_factory=dict[str, Any])

    def record_dir(self) -> Path:
        return self.out_dir / self.name

    def with_axes(self, axes: Sequence[str]) -> TravelConfig:
        return dataclasses.replace(self, axes=tuple(axes))

    @classmethod
    def from_json(cls, path: str | Path) -> TravelConfig:
        config_path = Path(path).resolve()
        if not config_path.is_file():
            raise FileNotFoundError(f"No travel config at {path}")
        base = config_path.parent
        raw: dict[str, Any] = json.loads(config_path.read_text())

        def _resolve(rel: object) -> Path:
            candidate = Path(str(rel)).expanduser()
            return candidate if candidate.is_absolute() else base / candidate

        rig = RigSpec.from_toml(_resolve(raw["rig"]))
        rate = float(raw.get("capture_rate_hz", 0.0))
        if rate:
            rig = dataclasses.replace(rig, sample_rate_hz=rate)
        known = {f.name for f in dataclasses.fields(cls)} | {"capture_rate_hz"}
        unknown = set(raw) - known
        if unknown:
            raise ValueError(f"Travel config: unknown fields {sorted(unknown)}")
        numbers: dict[str, Any] = {
            f.name: float(raw[f.name]) if f.type == "float" else int(raw[f.name])
            for f in dataclasses.fields(cls)
            if f.type in ("float", "int") and f.name in raw
        }

        return cls(
            name=str(raw["name"]),
            out_dir=_resolve(raw.get("out_dir", "runs")),
            rig=rig,
            axes=tuple(str(a) for a in raw.get("axes", rig.axis_names)),
            ck3m=Ck3mSpec.from_toml(_resolve(raw["ck3m"])) if "ck3m" in raw else None,
            corners=bool(raw.get("corners", True)),
            approach_um_by_end={
                str(k): float(v) for k, v in raw.get("approach_um_by_end", {}).items()
            },
            ends=tuple(str(e) for e in raw.get("ends", ())),
            raw=raw,
            **numbers,
        )


@dataclass(frozen=True)
class Search:
    """
    One way to push: an axis's end ({axis: sign}) or a corner (two axes).
    """

    signs: tuple[tuple[str, int], ...]

    @property
    def name(self) -> str:
        return "".join(f"{a}{'+' if s > 0 else '-'}" for a, s in self.signs)

    @property
    def axes(self) -> tuple[str, ...]:
        return tuple(a for a, _ in self.signs)

    @property
    def corner(self) -> bool:
        return len(self.signs) > 1


def searches(config: TravelConfig) -> list[Search]:
    ends = [Search(((a, s),)) for a in config.axes for s in (1, -1)]
    if config.ends:
        ends = [e for e in ends if e.name in config.ends]
    if not config.corners:
        return ends
    corners = [
        Search(((a, sa), (b, sb)))
        for a, b in itertools.combinations(config.axes, 2)
        for sa, sb in ((1, 1), (1, -1), (-1, 1), (-1, -1))
    ]

    return ends + corners


def check_config(config: TravelConfig) -> list[str]:
    problems: list[str] = []
    rig = config.rig
    for axis in config.axes:
        wiring = rig.axis(axis)
        if wiring.travel_search is None:
            problems.append(
                f"{axis} has no travel_search in the rig: no search allowed"
            )
        elif config.start_counts > wiring.travel_search:
            problems.append(
                f"start_counts {config.start_counts:g} is past {axis}'s "
                f"travel_search {wiring.travel_search:g}"
            )
        if wiring.dac is None:
            problems.append(f"{axis} has no dac (command output)")
    if config.corners and len(config.axes) > 1:
        try:
            drive_pgens(rig, config.axes[:2])
        except ValueError as exc:
            problems.append(f"Corners: {exc}")
    if not 0 < config.stall_ratio < 1 or not 0 < config.slope_ratio < 1:
        problems.append("stall_ratio and slope_ratio must be between 0 and 1")
    every = {f"{a}{s}" for a in config.axes for s in "+-"}
    if set(config.ends) - every:
        problems.append(
            f"ends {sorted(set(config.ends) - every)} are not of {config.axes}"
        )
    if config.ends and config.corners and set(config.ends) != every:
        problems.append("Corners need every end searched: set corners false")
    if config.step_um <= 0 or config.approach_um <= 0 or config.max_um <= 0:
        problems.append("step_um, approach_um and max_um must be positive")

    return problems


# --- The command -------------------------------------------------------------


def shape(config: TravelConfig, rate: float) -> Array:
    """
    0 to 1 and back: rest, a raised-cosine ramp, a hold, the ramp down,
    rest. Smooth, and slow against the 12 Hz suspension.
    """

    def n(seconds: float) -> int:
        return max(1, round(seconds * rate))

    up = 0.5 - 0.5 * np.cos(np.pi * np.arange(n(config.ramp_s)) / n(config.ramp_s))
    rest = np.zeros(n(config.rest_s))

    return np.concatenate([rest, up, np.ones(n(config.hold_s)), 1.0 - up, rest, [0.0]])


def tables(config: TravelConfig, commands: dict[str, float]) -> dict[str, list[str]]:
    r = shape(config, config.rig.drive_rate_hz)
    return {a: [str(int(v)) for v in np.round(c * r)] for a, c in commands.items()}


# --- What the stage did ------------------------------------------------------


@dataclass(frozen=True)
class Level:
    """
    One capture: the commands held, where every axis sat (um from rest),
    and the contact tests.
    """

    commands: dict[str, float]
    held_um: dict[str, float]
    predicted_um: dict[str, float]  # from the spring line; empty on a first level
    slope_ratio: dict[str, float]  # top of the ramp vs the middle, per driven axis
    contact: tuple[str, ...]  # the driven axes that touched
    # Per driven axis: what it gained since the furthest free level, over
    # what its spring gives for the same commands. ~1 free, ~0 on a stop.
    gain: dict[str, float] = dataclasses.field(default_factory=dict[str, float])
    # Axes not driven whose encoder link dropped in the capture: their
    # held_um is NaN (the reading froze), the drive itself is unaffected.
    lost: tuple[str, ...] = ()

    def as_dict(self) -> dict[str, Any]:
        return dataclasses.asdict(self)

    @classmethod
    def from_dict(cls, raw: dict[str, Any]) -> Level:
        return cls(
            commands=dict(raw["commands"]),
            held_um=dict(raw["held_um"]),
            predicted_um=dict(raw["predicted_um"]),
            slope_ratio=dict(raw["slope_ratio"]),
            contact=tuple(raw["contact"]),
            gain=dict(raw.get("gain", {})),
            lost=tuple(raw.get("lost", ())),
        )


class EncoderLostError(RuntimeError):
    """
    An encoder's link dropped in a capture: its position cannot be trusted.
    """


def lost_links(h5: Path, rig: RigSpec) -> list[str]:
    """
    Every axis encoder whose CONN bit was low anywhere in the capture.
    A capture without the bit words says nothing.
    """

    wanted = {f"{a.encoder.split('.', 1)[0]}.CONN" for a in rig.axes}
    dropped: list[str] = []
    with h5py.File(h5, "r") as f:
        attrs: dict[str, Any] = dict(f.attrs.items())
        for key, value in attrs.items():
            if not key.startswith("pcap_bits") or not key.endswith("_names"):
                continue
            word = key.removeprefix("pcap_bits").removesuffix("_names")
            dataset = f"PCAP.BITS{word}.Value"
            if dataset not in f:
                continue
            bits = np.asarray(f[dataset], np.int64)
            names: list[str] = json.loads(str(value))
            for i, name in enumerate(names):
                if name in wanted and np.any(((bits >> i) & 1) == 0):
                    dropped.append(name)

    return sorted(dropped)


def _fit_slope(r: Array, y: Array) -> float:
    if len(r) < 3 or float(np.ptp(r)) == 0.0:
        return float("nan")
    return float(np.polyfit(r, y, 1)[0])


def analyse_level(
    config: TravelConfig,
    h5: Path,
    pgens: dict[str, str],
    commands: dict[str, float],
    predicted: dict[str, float],
) -> Level:
    """
    Where each axis was held, and whether a driven axis's slope at the top
    of the ramp fell under 'slope_ratio' of its slope mid-ramp. The stall
    test, against the levels before, is stalled()'s.
    """

    rig = config.rig
    um = rig.pm_per_count / 1e6
    lead = next(iter(commands))
    source = (
        rig.command_source if pgens[lead] == rig.pgen_block else f"{pgens[lead]}.OUT"
    )
    with h5py.File(h5, "r") as f:
        command = np.asarray(f[f"{source}.Value"], np.float64)
        enc = {
            a.name: np.asarray(f[f"{a.encoder}.Value"], np.float64) * um
            for a in rig.axes
        }

    links = {f"{a.encoder.split('.', 1)[0]}.CONN": a.name for a in rig.axes}
    dropped = [links[name] for name in lost_links(h5, rig)]
    driven = [a for a in dropped if a in commands]
    if driven:
        raise EncoderLostError(
            f"{h5.name}: {', '.join(driven)}'s encoder dropped during the capture "
            "(it stopped answering, so its position froze)"
        )

    peak = commands[lead]
    r = command / peak if peak else np.zeros_like(command)
    at_peak = np.flatnonzero(np.isclose(r, 1.0))
    if len(at_peak) == 0:
        raise ValueError(f"{h5.name}: the command never reached its level {peak:g}")
    first, last = int(at_peak[0]), int(at_peak[-1])
    started = int(np.flatnonzero(r > 0)[0]) if np.any(r > 0) else first
    rest = slice(0, max(1, started - 1))
    hold = slice(first + (last - first) * 2 // 5, last + 1)
    ramp = slice(started, first)

    held = {a: float(np.mean(y[hold]) - np.mean(y[rest])) for a, y in enc.items()}
    held.update({a: float("nan") for a in dropped})
    ratios: dict[str, float] = {}
    for axis in commands:
        y, rr = enc[axis][ramp], r[ramp]
        mid = (rr >= 0.3) & (rr <= 0.7)
        top = rr >= 0.9
        ratios[axis] = _fit_slope(rr[top], y[top]) / _fit_slope(rr[mid], y[mid])

    contact = tuple(a for a in commands if ratios[a] < config.slope_ratio)

    return Level(
        dict(commands), held, dict(predicted), ratios, contact, lost=tuple(dropped)
    )


def stalled(
    config: TravelConfig,
    level: Level,
    free: Level | None,
    columns: dict[str, dict[str, float]],
) -> Level:
    """
    'level' with its gain since 'free' (the furthest level that did not
    touch; None measures from rest), and every driven axis that gained
    under stall_ratio of its spring added to its contacts. 'columns' maps
    each driven axis to {axis: um per count of it}; without them nothing
    is judged.
    """

    if not columns:
        return level
    gain: dict[str, float] = {}
    for axis in level.commands:
        moved = level.held_um[axis] - (free.held_um[axis] if free else 0.0)
        spring = sum(
            columns[b].get(axis, 0.0)
            * (level.commands[b] - (free.commands[b] if free else 0.0))
            for b in level.commands
        )
        if spring != 0.0:
            gain[axis] = moved / spring
    stuck = [a for a, g in gain.items() if g < config.stall_ratio]
    contact = tuple(dict.fromkeys([*level.contact, *stuck]))

    return dataclasses.replace(level, gain=gain, contact=contact)


# --- A search ----------------------------------------------------------------


@dataclass(frozen=True)
class Outcome:
    search: str
    levels: tuple[Level, ...]
    result: str  # "contact", "max_um", "ceiling" or "stopped"
    k_um_per_count: dict[str, float]  # each axis's displacement per count of the drive

    @property
    def done(self) -> bool:
        return self.result != "stopped"

    @property
    def end(self) -> Level | None:
        """
        The level that touched, or the furthest free one if none did.
        """

        if not self.levels:
            return None
        touched = [lv for lv in self.levels if lv.contact]
        if touched:
            return min(touched, key=_size)
        return max(self.levels, key=_size)

    def free(self) -> Level | None:
        """
        The furthest level that did not touch.
        """

        free = [lv for lv in self.levels if not lv.contact]
        return max(free, key=_size) if free else None

    def as_dict(self) -> dict[str, Any]:
        return {
            "search": self.search,
            "result": self.result,
            "k_um_per_count": self.k_um_per_count,
            "levels": [lv.as_dict() for lv in self.levels],
        }

    @classmethod
    def load(cls, path: Path) -> Outcome:
        raw = json.loads(path.read_text())
        return cls(
            raw["search"],
            tuple(Level.from_dict(lv) for lv in raw["levels"]),
            raw["result"],
            dict(raw["k_um_per_count"]),
        )


def _size(level: Level) -> float:
    return sum(abs(c) for c in level.commands.values())


def _furthest_free(levels: Sequence[Level]) -> Level | None:
    free = [lv for lv in levels if not lv.contact]
    return max(free, key=_size) if free else None


def _now() -> str:
    return datetime.now(UTC).isoformat(timespec="seconds")


async def _capture_level(
    config: TravelConfig,
    panda: Connection,
    folder: Path,
    stem: str,
    commands: dict[str, float],
    predicted: dict[str, float],
    echo: Callable[[str], None],
    free: Level | None = None,
    columns: dict[str, dict[str, float]] | None = None,
) -> Level:
    h5 = folder / f"{stem}.h5"
    if h5.exists():
        _set_aside(h5)
    started = _now()
    pgens = await run_multi_capture(
        panda, config.rig, tables(config, commands), str(h5)
    )
    level = analyse_level(config, h5, pgens, commands, predicted)
    level = stalled(config, level, free, columns or {})
    meta = {
        "started": started,
        "ended": _now(),
        "pgens": pgens,
        "ramp_s": config.ramp_s,
        "hold_s": config.hold_s,
        "rest_s": config.rest_s,
        "drive_rate_hz": config.rig.drive_rate_hz,
        **level.as_dict(),
    }
    (folder / f"{stem}.json").write_text(json.dumps(meta, indent=2))
    cmd = ", ".join(f"{a} {c:+,.0f}" for a, c in commands.items())
    held = ", ".join(f"{a} {level.held_um[a]:+.1f}" for a in commands)
    gain = ", ".join(f"{a} {g:.2f}" for a, g in level.gain.items())
    gain = f", gain {gain}" if gain else ""
    touched = f"  CONTACT ({', '.join(level.contact)})" if level.contact else ""
    if level.lost:
        touched += f"  ({', '.join(level.lost)} encoder lost; not driven)"
    echo(f"  {stem}: command {cmd} counts -> held {held} um{gain}{touched}")

    return level


def _clamp(config: TravelConfig, axis: str, command: float) -> float:
    """
    'command' in whole counts (as PGEN plays it), no further than the
    axis's travel_search.
    """

    ceiling = config.rig.axis(axis).travel_search or 0.0
    return float(round(math.copysign(min(abs(command), ceiling), command)))


async def _refine(
    config: TravelConfig,
    capture: Callable[[float], Awaitable[Level]],
    free: float,
    touched: float,
    stop: asyncio.Event | None,
) -> None:
    """
    Halve the gap between the furthest free level and the nearest one that
    touched, 'refine' times. Every level is inside one that already touched.
    """

    for _ in range(config.refine):
        if stop is not None and stop.is_set():
            return
        mid = 0.5 * (free + touched)
        if (await capture(mid)).contact:
            touched = mid
        else:
            free = mid


async def search_end(
    config: TravelConfig,
    panda: Connection,
    record: Path,
    search: Search,
    stop: asyncio.Event | None,
    echo: Callable[[str], None],
) -> Outcome:
    ((axis, sign),) = search.signs
    folder = record / search.name
    folder.mkdir(parents=True, exist_ok=True)
    ceiling = config.rig.axis(axis).travel_search or 0.0
    levels: list[Level] = []
    k: dict[str, float] = {}

    async def capture(size: float) -> Level:
        command = _clamp(config, axis, sign * size)
        level = await _capture_level(
            config,
            panda,
            folder,
            f"{search.name}_l{len(levels) + 1:02d}",
            {axis: command},
            {a: kk * command for a, kk in k.items()},
            echo,
            _furthest_free(levels),
            {axis: k} if k else None,
        )
        levels.append(level)
        return level

    size = config.start_counts
    result = "stopped"
    while stop is None or not stop.is_set():
        level = await capture(size)
        if not k:
            k.update({a: d / level.commands[axis] for a, d in level.held_um.items()})
        if level.contact:
            result = "contact"
            last = _furthest_free(levels)
            free = abs(last.commands[axis]) if last else 0.0
            await _refine(config, capture, free, size, stop)
            break
        if abs(level.held_um[axis]) >= config.max_um:
            result = "max_um"
            break
        if size >= ceiling:
            result = "ceiling"
            break
        per = abs(k[axis])
        step = config.step_um / per
        if len(levels) == 1:
            approach = config.approach_um_by_end.get(search.name, config.approach_um)
            step = max(step, approach / per - size)
        size = min(size + step, ceiling)
    if stop is not None and stop.is_set():
        result = "stopped"

    return Outcome(search.name, tuple(levels), result, dict(k))


def end_command(outcome: Outcome, axis: str) -> float:
    """
    The command at which an end search's axis touched (the held position
    over the spring constant), or its furthest command if it never did.
    """

    end = outcome.end
    assert end is not None
    if outcome.result != "contact":
        return end.commands[axis]
    return end.held_um[axis] / outcome.k_um_per_count[axis]


async def search_corner(
    config: TravelConfig,
    panda: Connection,
    record: Path,
    search: Search,
    ends: dict[str, Outcome],
    stop: asyncio.Event | None,
    echo: Callable[[str], None],
) -> Outcome:
    folder = record / search.name
    folder.mkdir(parents=True, exist_ok=True)
    reach: dict[str, float] = {}
    columns: dict[str, dict[str, float]] = {}
    for axis, sign in search.signs:
        outcome = ends[Search(((axis, sign),)).name]
        reach[axis] = end_command(outcome, axis)
        columns[axis] = outcome.k_um_per_count
    end_um = min(abs(reach[a] * columns[a][a]) for a in reach)
    ds = config.step_um / end_um
    levels: list[Level] = []

    async def capture(s: float) -> Level:
        commands = {a: _clamp(config, a, s * reach[a]) for a in reach}
        predicted = {
            out: sum(columns[a].get(out, 0.0) * commands[a] for a in commands)
            for out in commands
        }
        level = await _capture_level(
            config,
            panda,
            folder,
            f"{search.name}_l{len(levels) + 1:02d}",
            commands,
            predicted,
            echo,
            _furthest_free(levels),
            columns,
        )
        levels.append(level)
        return level

    s = config.corner_start
    free = 0.0
    result = "stopped"
    while stop is None or not stop.is_set():
        level = await capture(s)
        if level.contact:
            result = "contact"
            await _refine(config, capture, free, s, stop)
            break
        free = s
        if any(abs(level.held_um[a]) >= config.max_um for a in reach):
            result = "max_um"
            break
        if s >= config.corner_max or all(
            abs(level.commands[a]) >= (config.rig.axis(a).travel_search or 0.0)
            for a in reach
        ):
            result = "ceiling"
            break
        s = min(s + ds, config.corner_max)
    if stop is not None and stop.is_set():
        result = "stopped"

    k = {f"{a}<-{b}": columns[b][a] for a in reach for b in reach}
    return Outcome(search.name, tuple(levels), result, k)


# --- Running -----------------------------------------------------------------


@dataclass(frozen=True)
class TravelResult:
    record: Path | None
    checks: Checks
    plan: tuple[str, ...]
    stopped: bool = False


def plan_lines(config: TravelConfig) -> list[str]:
    per = len(shape(config, config.rig.drive_rate_hz)) / config.rig.drive_rate_hz
    reach = config.max_um - config.approach_um
    worst = 2 + math.ceil(reach / config.step_um) + config.refine
    found = searches(config)
    lines = [
        f"{len(found)} searches: {', '.join(s.name for s in found)}.",
        f"Each level drives {per:.1f} s (ramp {config.ramp_s:g} s, hold "
        f"{config.hold_s:g} s). An end search plays {config.start_counts:g} counts, "
        f"jumps to ~{config.approach_um:g} um, steps {config.step_um:g} um until "
        f"it touches, then halves back {config.refine} times: at most {worst} "
        f"levels, giving up at {config.max_um:g} um.",
        "Ceilings (travel_search): "
        + ", ".join(f"{a} {config.rig.axis(a).travel_search}" for a in config.axes)
        + " counts.",
    ]
    if config.corners:
        lines.append(
            f"Corners: s from {config.corner_start:g} of each end's command, "
            f"up to {config.corner_max:g}, in {config.step_um:g} um steps."
        )

    return lines


async def run_travel(
    config: TravelConfig,
    *,
    dry_run: bool = False,
    resume: Path | None = None,
    panda: Connection | None = None,
    stop: asyncio.Event | None = None,
    read_ck3m: ReadCk3m = read_values,
    arm: ArmAxes | None = None,
    echo: Callable[[str], None] = lambda _line: None,
) -> TravelResult:
    """
    Check the rig, then every end search, then every corner, and report.
    'stop' ends the run after the current level (which always plays out to
    zero). 'resume' carries on a run, keeping finished searches.
    """

    plan = tuple(plan_lines(config))
    for line in plan:
        echo(line)
    checks = Checks((), tuple(check_config(config)))
    # --arm: close the driven axes' CK3M loops first, every check passing.
    if arm is not None and not dry_run:
        armed, refused = await arm(config.axes)
        for line in armed:
            echo(line)
        if refused:
            raise PreflightError(refused)
    if config.ck3m is not None:
        checks = checks + await check_ck3m(
            config.ck3m, config.axes, config.rig.drive_rate_hz, read_ck3m
        )
    else:
        checks = checks + Checks(("CK3M not checked: the config names no ck3m.",))
    for line in checks.lines:
        echo(line)
    if dry_run:
        return TravelResult(None, checks, plan)
    if checks.problems:
        raise PreflightError(checks.problems)

    owns = panda is None
    connection = panda if panda is not None else Panda(config.rig.panda_address)
    if owns:
        await connection.__aenter__()  # type: ignore[attr-defined]
    try:
        found = await check_panda(connection, config.rig, config.axes)
        if config.corners and len(config.axes) > 1:
            for pgen in config.rig.extra_pgens[:1]:
                try:
                    enable = await connection.get(f"{pgen}.ENABLE")
                except Exception as exc:  # the board has no such block
                    found = found + Checks((), (f"Corners need {pgen}: {exc}",))
                    continue
                found = found + Checks((f"{pgen} found (ENABLE {enable}).",))
        if found.problems:
            raise PreflightError(found.problems)
        for line in found.lines:
            echo(line)

        record = resume if resume is not None else new_run_dir(config.record_dir())
        (record / "travel.json").write_text(json.dumps(config.raw, indent=2))
        outcomes: dict[str, Outcome] = {}
        lost = ""
        for search in searches(config):
            done = record / search.name / RESULT
            if done.exists():
                outcomes[search.name] = Outcome.load(done)
                continue
            if stop is not None and stop.is_set():
                break
            echo(f"{search.name}:")
            try:
                if search.corner:
                    outcome = await search_corner(
                        config, connection, record, search, outcomes, stop, echo
                    )
                else:
                    outcome = await search_end(
                        config, connection, record, search, stop, echo
                    )
            except EncoderLostError as exc:
                lost = str(exc)
                echo(f"  STOPPED: {lost}")
                break
            outcomes[search.name] = outcome
            echo(f"  {search.name}: {outcome.result}")
            if outcome.done:
                done.write_text(json.dumps(outcome.as_dict(), indent=2))
    finally:
        if owns:
            await connection.__aexit__(None, None, None)  # type: ignore[attr-defined]

    stopped = bool(lost) or (stop is not None and stop.is_set())
    write_travel_report(config, record, outcomes, stopped, lost)
    if lost:
        raise EncoderLostError(f"{lost}; report: {record / 'report.md'}")

    return TravelResult(record, checks, plan, stopped)


# --- Report ------------------------------------------------------------------


def render_table(header: Sequence[str], rows: Sequence[Sequence[str]]) -> list[str]:
    """
    A markdown table.
    """

    lines = ["| " + " | ".join(header) + " |", "|" + "---|" * len(header)]
    return lines + ["| " + " | ".join(row) + " |" for row in rows]


def suggested_offsets(
    config: TravelConfig, outcomes: dict[str, Outcome]
) -> dict[str, float]:
    """
    Per axis: usable_fraction of the smaller of its two contact commands,
    rounded down to 10 counts; only where both ends touched.
    """

    out: dict[str, float] = {}
    for axis in config.axes:
        ends = [outcomes.get(f"{axis}{s}") for s in "+-"]
        if all(e is not None and e.result == "contact" for e in ends):
            reach = min(abs(end_command(e, axis)) for e in ends if e is not None)
            out[axis] = math.floor(config.usable_fraction * reach / 10.0) * 10.0

    return out


def write_travel_report(
    config: TravelConfig,
    record: Path,
    outcomes: dict[str, Outcome],
    stopped: bool,
    lost: str = "",
) -> Path:
    lines = [f"# Travel: {record.name}", ""]
    if lost:
        lines += [f"**Stopped: {lost}.** The search it was in is not kept.", ""]
    if stopped:
        lines += ["Stopped early: searches not finished are left out.", ""]
    lines += [
        "Positions are um from where the axis rested before each level. A "
        "level touched when the stage gained under "
        f"{config.stall_ratio:g} of what its spring gives since the furthest "
        "level that did not touch (gain), or its slope at the top of the ramp "
        f"fell under {config.slope_ratio:g} of mid-ramp.",
        "",
        "## Ends",
        "",
    ]
    rows: list[list[str]] = []
    for axis in config.axes:
        for s in "+-":
            o = outcomes.get(f"{axis}{s}")
            if o is None or o.end is None:
                continue
            end = o.end
            others = ", ".join(
                f"{a} {end.held_um[a]:+.1f}" for a in config.axes if a != axis
            )
            rows.append(
                [
                    o.search,
                    o.result,
                    str(len(o.levels)),
                    f"{end.held_um[axis]:+.1f}",
                    f"{end_command(o, axis):+,.0f}",
                    f"{end.commands[axis]:+,.0f}",
                    f"{o.k_um_per_count[axis] * 1000:.0f}",
                    others,
                ]
            )
    lines += render_table(
        [
            "end",
            "result",
            "levels",
            "at stop um",
            "contact cmd",
            "last cmd",
            "nm/count",
            "others um",
        ],
        rows,
    )

    spans: list[list[str]] = []
    offsets = suggested_offsets(config, outcomes)
    for axis in config.axes:
        plus, minus = outcomes.get(f"{axis}+"), outcomes.get(f"{axis}-")
        if plus is None or minus is None or plus.end is None or minus.end is None:
            continue
        hi, lo = plus.end.held_um[axis], minus.end.held_um[axis]
        found = plus.result == minus.result == "contact"
        spans.append(
            [
                axis,
                f"{hi - lo:.0f}" + ("" if found else " (no stop)"),
                f"{(hi + lo) / 2:+.0f}",
                f"{offsets[axis]:,.0f}" if axis in offsets else "-",
            ]
        )
    if spans:
        lines += [
            "",
            f"Suggested safe_offset: {config.usable_fraction:g} of the nearer "
            "contact command, in counts.",
            "",
        ]
        lines += render_table(["axis", "span um", "centre um", "safe_offset"], spans)

    corners = [
        o for o in outcomes.values() if o.levels and len(o.levels[0].commands) > 1
    ]
    if corners:
        lines += ["", "## Corners", ""]
        lines += [
            "s is the fraction of each end's contact command; the two axes'"
            " positions are also given as a fraction of their own ends.",
            "",
        ]
        crow: list[list[str]] = []
        for o in corners:
            end = o.end
            if end is None:
                continue
            axes = list(end.commands)
            fractions: list[str] = []
            for a in axes:
                sign = "+" if end.commands[a] > 0 else "-"
                e = outcomes.get(f"{a}{sign}")
                if e is not None and e.end is not None and e.end.held_um[a]:
                    fractions.append(f"{end.held_um[a] / e.end.held_um[a]:.2f}")
                else:
                    fractions.append("-")
            crow.append(
                [
                    o.search,
                    o.result,
                    str(len(o.levels)),
                    ", ".join(f"{end.commands[a]:+,.0f}" for a in axes),
                    ", ".join(f"{end.held_um[a]:+.1f}" for a in axes),
                    ", ".join(fractions),
                    ", ".join(end.contact) or "-",
                ]
            )
        lines += render_table(
            ["corner", "result", "levels", "cmd", "at stop um", "of ends", "touched"],
            crow,
        )

    lines += ["", "## Every level", ""]
    for o in outcomes.values():
        lines += [f"### {o.search} ({o.result})", ""]
        lrows: list[list[str]] = []
        for i, lv in enumerate(o.levels, 1):
            lrows.append(
                [
                    str(i),
                    ", ".join(f"{a} {c:+,.0f}" for a, c in lv.commands.items()),
                    ", ".join(f"{lv.held_um[a]:+.1f}" for a in lv.commands),
                    ", ".join(
                        f"{lv.predicted_um[a]:+.1f}"
                        for a in lv.commands
                        if a in lv.predicted_um
                    )
                    or "-",
                    ", ".join(f"{lv.slope_ratio[a]:.2f}" for a in lv.commands),
                    ", ".join(f"{g:.2f}" for g in lv.gain.values()) or "-",
                    ", ".join(lv.contact) or "-",
                ]
            )
        lines += render_table(
            [
                "level",
                "cmd",
                "held um",
                "spring line um",
                "slope ratio",
                "gain",
                "touched",
            ],
            lrows,
        )
        lines.append("")

    path = record / "report.md"
    path.write_text("\n".join(lines) + "\n")

    return path


def relabel(config: TravelConfig, outcome: Outcome) -> Outcome:
    """
    An end search judged again with this config's contact tests: its levels
    from the smallest out, each against the furthest free one below it.
    Corners are kept as they are.
    """

    if len(outcome.search) > 2 or not outcome.levels:
        return outcome
    axis = outcome.search[0]
    k = outcome.k_um_per_count
    judged: dict[int, Level] = {}
    free: Level | None = None
    for i in sorted(range(len(outcome.levels)), key=lambda j: _size(outcome.levels[j])):
        lv = outcome.levels[i]
        slope = tuple(a for a in lv.commands if lv.slope_ratio[a] < config.slope_ratio)
        lv = dataclasses.replace(lv, contact=slope, gain={})
        if i > 0:
            lv = stalled(config, lv, free, {axis: k})
        if not lv.contact:
            free = lv
        judged[i] = lv
    levels = tuple(judged[i] for i in range(len(outcome.levels)))
    result = "contact" if any(lv.contact for lv in levels) else outcome.result
    if result == "contact" and not any(lv.contact for lv in levels):
        result = "max_um"

    return dataclasses.replace(outcome, levels=levels, result=result)


def reanalyse_travel(config: TravelConfig, record: Path) -> Path:
    """
    Judge every finished search of a run again and rewrite its report.
    """

    outcomes: dict[str, Outcome] = {}
    for search in searches(config):
        path = record / search.name / RESULT
        if path.exists():
            outcome = relabel(config, Outcome.load(path))
            path.write_text(json.dumps(outcome.as_dict(), indent=2))
            outcomes[search.name] = outcome

    return write_travel_report(config, record, outcomes, False)


def find_run(config: TravelConfig, run: Path) -> Path:
    return latest_run_dir(config.record_dir()) if str(run) == "latest" else run
