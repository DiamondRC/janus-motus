"""
A full open-loop profile: every band on every axis, in one command.

Each axis in turn is driven through each band's multisine, one recon capture
per band, with the other axes' commands held at zero. The bands' responses
are then stitched into one per driven axis, line by line on the grid they
share (excitation.octave_grid_lines). Before anything is driven, the CK3M
(read only) and the PandA are checked for what would spoil the run or stop
it part way: a slow servo, a pass-through that is off or not 1x, a command
output that is not ready.

A run directory:
  report.md          the stitched responses, how the bands agree, the checks
  profile.json       the profile and band configs as run
  progress.json      the captures completed, so a stopped run can resume
  <band>/            a recon run directory per band: every axis's capture,
                     plots, data and report (re-analysable on its own with
                     `analyse <band config> <dir>`)
  <axis>_stitched*   per driven axis: CSV, npz and a plot per output axis
"""

from __future__ import annotations

import asyncio
import csv
import dataclasses
import itertools
import json
from collections.abc import Awaitable, Callable, Sequence
from dataclasses import dataclass
from datetime import UTC, datetime
from pathlib import Path
from typing import Any

import numpy as np
from numpy.typing import NDArray

from janus_motus import excitation as ex
from janus_motus import plotting
from janus_motus.ck3m import Ck3mError, Ck3mSpec, Ck3mValue, read_values
from janus_motus.ck3m_motors import ArmAxes
from janus_motus.ck3m_rate import RATE_SLACK
from janus_motus.config import ExperimentConfig, latest_run_dir, new_run_dir
from janus_motus.experiment import (
    SEEN_SNR_DB,
    analyse_recon_group,
    reanalyse_recon,
    recon_report,
    spans,
)
from janus_motus.panda import Connection, Panda, open_loop_problems, run_axis_capture
from janus_motus.preview import BuiltExcitation, build_multisines, write_preview
from janus_motus.report import write_report
from janus_motus.rig import RigSpec
from janus_motus.tables import render_table

Array = NDArray[np.float64]

PROGRESS = "progress.json"

# Two bands agree on a shared line when the later one's gain is within this
# fraction of the earlier's and its phase within this many degrees (medians
# over the lines both see). Locked-clock runs agree to about 1-4% and 1-4
# degrees (2026-10-15); unlocked clocks were 20 degrees out.
AGREE_GAIN = 0.10
AGREE_PHASE_DEG = 5.0

ReadCk3m = Callable[[Ck3mSpec, Sequence[str]], Awaitable[list[Ck3mValue]]]


class PreflightError(RuntimeError):
    """
    The rig is not ready for the run; nothing was driven.
    """

    def __init__(self, problems: Sequence[str]):
        super().__init__("not ready:\n" + "\n".join(f"- {p}" for p in problems))
        self.problems = tuple(problems)


@dataclass(frozen=True)
class ProfileConfig:
    """
    The bands every axis is driven through, in order, and the CK3M to check.

    Each band is a recon config with a multisine; its own axes and any chirp
    are ignored (the profile's axes are driven, multisine only).
    """

    name: str
    out_dir: Path
    axes: tuple[str, ...]
    bands: tuple[ExperimentConfig, ...]
    ck3m: Ck3mSpec | None = None
    raw: dict[str, Any] = dataclasses.field(default_factory=dict[str, Any])

    def __post_init__(self) -> None:
        if not self.bands:
            raise ValueError(f"Profile {self.name!r} lists no bands")
        names = [b.name for b in self.bands]
        if len(set(names)) != len(names):
            raise ValueError(
                f"Profile {self.name!r} has two bands named alike: {names}"
            )
        for band in self.bands:
            band.require_multisine()
            if band.rig != self.bands[0].rig:
                raise ValueError(
                    f"Band {band.name!r} is on a different rig from "
                    f"{self.bands[0].name!r}; a profile is one rig"
                )
        unknown = set(self.axes) - set(self.rig.axis_names)
        if unknown or not self.axes:
            raise ValueError(
                f"Profile axes {list(self.axes)} must be some of the rig's "
                f"{list(self.rig.axis_names)}"
            )

    @property
    def rig(self) -> RigSpec:
        return self.bands[0].rig

    def record_dir(self) -> Path:
        return self.out_dir / self.name

    def with_axes(self, axes: Sequence[str]) -> ProfileConfig:
        """
        The same profile driving 'axes' instead.
        """

        axes = tuple(axes)
        bands = tuple(dataclasses.replace(b, axes=axes) for b in self.bands)

        return dataclasses.replace(self, axes=axes, bands=bands)

    def with_level(self, level: float) -> ProfileConfig:
        """
        The same profile with every band's multisine at 'level' times its
        amplitude (its amplitude_fraction scaled), for comparing levels.
        """

        if level <= 0.0:
            raise ValueError(f"Level must be positive, got {level:g}")
        bands: list[ExperimentConfig] = []
        for band in self.bands:
            spec = band.require_multisine()
            fraction = spec.amplitude_fraction * level
            if fraction > 1.0:
                raise ValueError(
                    f"Level {level:g} puts {band.name} at {fraction:g} of its "
                    "envelope; it cannot go over 1"
                )
            spec = dataclasses.replace(spec, amplitude_fraction=fraction)
            bands.append(dataclasses.replace(band, multisine=spec))
        raw = {**self.raw, "level": level}

        return dataclasses.replace(self, bands=tuple(bands), raw=raw)

    @property
    def level(self) -> float:
        return float(self.raw.get("level", 1.0))

    @classmethod
    def from_json(cls, path: str | Path) -> ProfileConfig:
        config_path = Path(path).resolve()
        if not config_path.is_file():
            raise FileNotFoundError(f"No profile config at {path}")
        base = config_path.parent
        raw: dict[str, Any] = json.loads(config_path.read_text())

        def _resolve(rel: object) -> Path:
            candidate = Path(str(rel)).expanduser()
            return candidate if candidate.is_absolute() else base / candidate

        bands: list[ExperimentConfig] = []
        for rel in raw["bands"]:
            band_path = _resolve(rel)
            if not band_path.is_file():
                raise FileNotFoundError(
                    f"Profile {config_path.name} names band {rel}, which is not "
                    f"there ({band_path})"
                )
            bands.append(ExperimentConfig.from_json(band_path))
        if not bands:
            raise ValueError(f"Profile {config_path.name} lists no bands")

        axes = tuple(str(a) for a in raw.get("axes", bands[0].axes))
        rate = float(raw.get("capture_rate_hz", 0.0))
        bands = [dataclasses.replace(b, axes=axes, chirp=None) for b in bands]
        if rate:
            bands = [b.with_capture_rate(rate) for b in bands]
        ck3m = Ck3mSpec.from_toml(_resolve(raw["ck3m"])) if "ck3m" in raw else None
        record = {
            "profile": raw,
            "bands": {
                b.name: json.loads(_resolve(rel).read_text())
                for b, rel in zip(bands, raw["bands"], strict=True)
            },
        }

        profile = cls(
            name=str(raw["name"]),
            out_dir=_resolve(raw.get("out_dir", "runs")),
            axes=axes,
            bands=tuple(bands),
            ck3m=ck3m,
            raw=record,
        )

        return profile.with_level(float(raw["level"])) if "level" in raw else profile


@dataclass(frozen=True)
class Checks:
    """
    What a pre-flight check found: lines for the record, and the problems
    that stop the run.
    """

    lines: tuple[str, ...] = ()
    problems: tuple[str, ...] = ()

    def __add__(self, other: Checks) -> Checks:
        return Checks(self.lines + other.lines, self.problems + other.problems)


def ck3m_queries(spec: Ck3mSpec, axes: Sequence[str]) -> list[str]:
    """
    The CK3M elements the pre-flight check reads.
    """

    g = spec.clock_gate
    names = [f"Gate3[{g}].PhaseFreq", f"Gate3[{g}].ServoClockDiv"]
    for axis in axes:
        if axis in spec.axis_motors:
            m = spec.axis_motors[axis]
            names += [
                f"Motor[{m}].ClosedLoop",
                f"Motor[{m}].AmpEna",
                f"Motor[{m}].Servo.Kp",
            ]

    return names


def judge_ck3m(
    spec: Ck3mSpec,
    axes: Sequence[str],
    values: dict[str, float | None],
    drive_rate_hz: float,
) -> Checks:
    """
    Whether the CK3M will carry the drive: its servo at least the command
    rate (or the commands are thinned on the way to the amplifier), and each
    driven axis's pass-through running at 1x (Servo.Kp = 1; a motor left at
    Kp = 0 would record a run of noise without an error).
    """

    lines: list[str] = []
    problems: list[str] = []
    missing = [n for n, v in values.items() if v is None]
    if missing:
        return Checks((), (f"CK3M: could not read {', '.join(missing)}",))

    g = spec.clock_gate
    phase = values[f"Gate3[{g}].PhaseFreq"] or 0.0
    div = int(values[f"Gate3[{g}].ServoClockDiv"] or 0)
    servo = phase / (div + 1)
    lines.append(
        f"CK3M servo {servo:,.0f} Hz (phase clock {phase:,.1f} Hz / {div + 1})."
    )
    if servo < drive_rate_hz * (1 - RATE_SLACK):
        problems.append(
            f"CK3M servo runs at {servo:,.0f} Hz, below the {drive_rate_hz:,.0f} Hz "
            "open-loop command rate (a CK3M reset restores the rate its project "
            "sets): set it "
            f"with 'ck3m servo-rate <ck3m config> {drive_rate_hz:.0f}'"
        )
    for axis in axes:
        m = spec.axis_motors.get(axis)
        if m is None:
            problems.append(
                f"The CK3M config names no motor for {axis} (axis_motors), so "
                "its pass-through cannot be checked"
            )
            continue
        closed = bool(values[f"Motor[{m}].ClosedLoop"])
        amp = bool(values[f"Motor[{m}].AmpEna"])
        kp = values[f"Motor[{m}].Servo.Kp"] or 0.0
        running = "running" if closed and amp else "NOT running"
        lines.append(f"{axis}: Motor[{m}] {running}, Servo.Kp {kp:g}.")
        if not (closed and amp):
            problems.append(
                f"Motor[{m}] ({axis}) is not running (ClosedLoop {closed:d}, "
                f"AmpEna {amp:d}): nothing would reach {axis}'s amplifier"
            )
        if kp != 1.0:
            problems.append(
                f"Motor[{m}] ({axis}) has Servo.Kp {kp:g}, not 1: its "
                "pass-through would not carry the command 1x"
            )

    return Checks(tuple(lines), tuple(problems))


async def check_ck3m(
    spec: Ck3mSpec,
    axes: Sequence[str],
    drive_rate_hz: float,
    read: ReadCk3m = read_values,
) -> Checks:
    """
    Read the CK3M (queries only) and judge it.
    """

    names = ck3m_queries(spec, axes)
    try:
        answers = await read(spec, names)
    except Ck3mError as exc:
        return Checks((), (f"CK3M not reachable: {exc}",))

    return judge_ck3m(spec, axes, {a.name: a.number for a in answers}, drive_rate_hz)


async def check_panda(panda: Connection, rig: RigSpec, axes: Sequence[str]) -> Checks:
    problems = await open_loop_problems(panda, rig, axes)
    # Every axis, driven or not: a dropped encoder records a frozen position,
    # and its OUTENC (enabled by its CONN) stops answering the CK3M.
    for wiring in rig.axes:
        block = wiring.encoder.split(".", 1)[0]
        health = await panda.get(f"{block}.HEALTH")
        if health != "OK":
            problems.append(
                f"{block} ({wiring.name}'s encoder) reports {health!r}: reset it "
                "before driving"
            )
    if problems:
        return Checks((), tuple(problems))

    outputs = ", ".join(str(a.dac) for a in rig.axes if a.dac is not None)

    return Checks((f"PandA: command outputs {outputs} ready to switch.",))


@dataclass(frozen=True)
class Progress:
    """
    A profile run's progress.json: the captures completed, and what each
    session of the run checked before it drove.
    """

    done: tuple[tuple[str, str], ...] = ()
    sessions: tuple[dict[str, Any], ...] = ()
    # Every capture finished, as "<band>/<stem>": a pair of several phase
    # sets resumes from the set it was stopped in.
    captures: tuple[str, ...] = ()

    @classmethod
    def load(cls, record: Path) -> Progress:
        path = record / PROGRESS
        if not path.exists():
            return cls()
        raw = json.loads(path.read_text())

        return cls(
            done=tuple((d["axis"], d["band"]) for d in raw.get("done", [])),
            sessions=tuple(raw.get("sessions", [])),
            captures=tuple(raw.get("captures", [])),
        )

    def save(self, record: Path) -> None:
        raw = {
            "done": [{"axis": a, "band": b} for a, b in self.done],
            "sessions": list(self.sessions),
            "captures": list(self.captures),
        }
        (record / PROGRESS).write_text(json.dumps(raw, indent=2))

    def with_done(self, axis: str, band: str) -> Progress:
        return dataclasses.replace(self, done=(*self.done, (axis, band)))

    def with_capture(self, band: str, stem: str) -> Progress:
        return dataclasses.replace(self, captures=(*self.captures, f"{band}/{stem}"))

    def captured(self, band: str, stem: str) -> bool:
        return f"{band}/{stem}" in self.captures


def _quiet(_line: str) -> None:
    pass


Built = dict[tuple[str, str], list[BuiltExcitation]]


def build_all(profile: ProfileConfig, echo: Callable[[str], None] = _quiet) -> Built:
    """
    Every (axis, band) multisine, each phase set of it, refusing any that
    cannot be played. Phase sets take a while to build the first time (each
    is crest-optimised), so each band says so.
    """

    built: Built = {}
    for axis in profile.axes:
        profile.rig.axis(axis).require_dac()
        for band in profile.bands:
            spec = band.require_multisine()
            if spec.phase_sets > 1 and axis == profile.axes[0]:
                echo(f"Building {band.name}: {spec.phase_sets} phase sets...")
            sets = build_multisines(band, axis)
            for b in sets:
                if len(b.table) > ex.PGEN_TABLE_ROWS:
                    raise ValueError(
                        f"{band.name} {b.stem}: {len(b.table):,} rows is more than "
                        f"one PGEN table holds ({ex.PGEN_TABLE_ROWS:,})"
                    )
            built[axis, band.name] = sets

    return built


def check_unchanged(profile: ProfileConfig, record: Path, built: Built) -> None:
    """
    Refuse to resume a run whose saved waveforms the configs no longer make.
    """

    for (_axis, band), sets in built.items():
        for b in sets:
            saved = record / band / f"{b.stem}_waveform.npy"
            if saved.exists() and not np.array_equal(
                np.load(saved), b.waveform.samples
            ):
                raise ValueError(
                    f"{saved} does not match {band}'s multisine for {b.axis}: "
                    "the config has changed since this run; start a new one"
                )


def plan_lines(profile: ProfileConfig, built: Built, progress: Progress) -> list[str]:
    """
    What the run will drive, and for how long.
    """

    lines: list[str] = []
    left = 0.0
    for axis in profile.axes:
        parts: list[str] = []
        for band in profile.bands:
            sets = built[axis, band.name]
            if (axis, band.name) in progress.done:
                parts.append(f"{band.name} done")
                continue
            todo = [b for b in sets if not progress.captured(band.name, b.stem)]
            seconds = sum(b.duration for b in todo)
            left += seconds
            count = f" ({len(todo)} of {len(sets)} phase sets)" if len(sets) > 1 else ""
            parts.append(f"{band.name} {seconds:,.0f} s{count}")
        lines.append(f"{axis}: " + ", ".join(parts))
    lines.append(f"Driving time left: {left / 60:.1f} min (plus table loads).")

    return lines


def _seen_summary(record: Path, axis: str) -> str:
    npz = record / f"{axis}_multisine_frf.npz"
    if not npz.exists():
        return "no estimate"
    with np.load(npz) as data:
        snr = data[f"snr_db_{axis}"]
        key = f"distortion_detected_{axis}"
        hits = int(data[key].sum()) if key in data.files else None
    seen = int(np.sum(snr >= SEEN_SNR_DB))
    summary = (
        f"{seen}/{snr.size} lines seen on {axis}, median SNR "
        f"{float(np.median(snr)):.0f} dB"
    )
    if hits is not None:
        summary += f", nonlinear distortion above noise on {hits}"

    return summary


def _set_aside(h5: Path) -> Path:
    """
    Move a capture a stopped session left aside, so a resumed run never
    writes over data.
    """

    for n in itertools.count(1):
        target = h5.with_name(f"{h5.stem}.stopped-{n}.h5")
        if not target.exists():
            h5.rename(target)
            return target

    raise AssertionError("unreachable")


@dataclass(frozen=True)
class ProfileResult:
    record: Path | None
    written: tuple[Path, ...]
    checks: Checks
    plan: tuple[str, ...]
    stopped: bool = False


async def run_profile(
    profile: ProfileConfig,
    *,
    dry_run: bool = False,
    resume: Path | None = None,
    panda: Connection | None = None,
    stop: asyncio.Event | None = None,
    read_ck3m: ReadCk3m = read_values,
    arm: ArmAxes | None = None,
    echo: Callable[[str], None] = _quiet,
) -> ProfileResult:
    """
    Check the rig, drive every axis through every band, analyse each
    capture as it lands, then write the band reports and the stitched
    responses.

    'resume' carries on a run directory: captures already completed are
    kept and skipped, one a stop cut short is set aside and driven again.
    A dry run checks the CK3M and writes the previews, and drives nothing.
    Setting 'stop' ends the current capture early (kept, not counted as
    done) and drives nothing more.
    """

    built = build_all(profile, echo)
    progress = Progress.load(resume) if resume is not None else Progress()
    if resume is not None:
        if not (resume / PROGRESS).exists():
            raise FileNotFoundError(f"{resume} is not a profile run (no {PROGRESS})")
        check_unchanged(profile, resume, built)
    plan = tuple(plan_lines(profile, built, progress))
    for line in plan:
        echo(line)

    checks = Checks()
    # --arm: close the driven axes' CK3M loops first, every check passing.
    if arm is not None and not dry_run:
        armed, refused = await arm(profile.axes)
        for line in armed:
            echo(line)
        if refused:
            raise PreflightError(refused)
    if profile.ck3m is not None:
        checks = await check_ck3m(
            profile.ck3m, profile.axes, profile.rig.drive_rate_hz, read_ck3m
        )
    else:
        checks = Checks(("CK3M not checked: the profile names no ck3m config.",))
    for line in checks.lines:
        echo(line)

    if dry_run:
        if resume is not None:  # nothing to preview that is not there already
            return ProfileResult(resume, (), checks, plan)
        record = new_run_dir(profile.record_dir())
        written = _write_setup(profile, record)

        return ProfileResult(record, tuple(written), checks, plan)

    if checks.problems:
        raise PreflightError(checks.problems)

    owns_panda = panda is None
    connection = panda if panda is not None else Panda(profile.rig.panda_address)
    if owns_panda:
        await connection.__aenter__()  # type: ignore[attr-defined]
    try:
        panda_checks = await check_panda(connection, profile.rig, profile.axes)
        if panda_checks.problems:
            raise PreflightError(panda_checks.problems)
        checks = checks + panda_checks
        for line in panda_checks.lines:
            echo(line)

        record = resume if resume is not None else new_run_dir(profile.record_dir())
        written = _write_setup(profile, record)
        progress = dataclasses.replace(
            progress,
            sessions=(
                *progress.sessions,
                {
                    "started": datetime.now(UTC).isoformat(timespec="seconds"),
                    "axes": list(profile.axes),
                    "checks": list(checks.lines),
                },
            ),
        )
        progress.save(record)

        sections: dict[tuple[str, str], dict[str, Any]] = {}
        todo = [
            (axis, band)
            for axis in profile.axes
            for band in profile.bands
            if (axis, band.name) not in progress.done
        ]
        for n, (axis, band) in enumerate(todo, 1):
            if stop is not None and stop.is_set():
                break
            sets = built[axis, band.name]
            band_dir = record / band.name
            h5s: list[Path] = []
            for b in sets:
                h5 = band_dir / f"{b.stem}.h5"
                if progress.captured(band.name, b.stem) and h5.exists():
                    h5s.append(h5)
                    continue
                if stop is not None and stop.is_set():
                    break
                if h5.exists():
                    written.append(_set_aside(h5))
                which = (
                    f" set {b.phase_set + 1}/{b.phase_sets}" if b.phase_sets > 1 else ""
                )
                echo(
                    f"[{n}/{len(todo)}] {axis} {band.name}{which}: driving "
                    f"{b.duration:,.0f} s"
                )
                await run_axis_capture(
                    connection, profile.rig, axis, b.table, b.repeats, str(h5), stop
                )
                written.append(h5)
                h5s.append(h5)
                if stop is None or not stop.is_set():
                    progress = progress.with_capture(band.name, b.stem)
                    progress.save(record)
            if h5s:
                section, files = analyse_recon_group(band, band_dir, sets, h5s)
                sections[axis, band.name] = section
                written.extend(files)
            if stop is not None and stop.is_set():
                echo(f"{axis} {band.name}: stopped early; kept, not counted as done")
                break
            progress = progress.with_done(axis, band.name)
            progress.save(record)
            echo(f"{axis} {band.name}: {_seen_summary(band_dir, axis)}")
    finally:
        if owns_panda:
            await connection.__aexit__(None, None, None)  # type: ignore[attr-defined]

    stopped = stop is not None and stop.is_set()
    written += _band_reports(profile, record, built, sections, stopped)
    written += write_stitched(profile, record, progress, stopped)

    return ProfileResult(record, tuple(written), checks, plan, stopped)


def _write_setup(profile: ProfileConfig, record: Path) -> list[Path]:
    """
    The configs as run, and each band directory's previews and waveforms
    (which a re-analysis or a resume checks the configs against).
    """

    written: list[Path] = []
    config = record / "profile.json"
    config.write_text(json.dumps(profile.raw, indent=2))
    written.append(config)
    for band in profile.bands:
        band_dir = record / band.name
        band_dir.mkdir(exist_ok=True)
        written += write_preview(band, band_dir)

    return written


def _band_reports(
    profile: ProfileConfig,
    record: Path,
    built: Built,
    sections: dict[tuple[str, str], dict[str, Any]],
    stopped: bool,
) -> list[Path]:
    """
    Each band directory's report, over every axis captured there, this
    session or an earlier one.
    """

    written: list[Path] = []
    for band in profile.bands:
        band_dir = record / band.name
        ordered: list[dict[str, Any]] = []
        for axis in profile.rig.axis_names:
            if (axis, band.name) in sections:
                ordered.append(sections[axis, band.name])
                continue
            sets = built.get((axis, band.name), [])
            h5s = [band_dir / f"{b.stem}.h5" for b in sets]
            h5s = [h for h in h5s if h.exists()]
            if h5s:
                section, files = analyse_recon_group(band, band_dir, sets, h5s)
                ordered.append(section)
                written.extend(files)
        if ordered:
            written.append(recon_report(band, band_dir, ordered, stopped))

    return written


@dataclass(frozen=True)
class Levels:
    """
    Noise and nonlinear distortion per line, in dB re the response, and the
    lines where the distortion stands out of the noise.
    """

    noise_db: Array
    distortion_db: Array
    detected: NDArray[np.bool_]

    def take(self, i: int) -> tuple[float, float, bool]:
        return (
            float(self.noise_db[i]),
            float(self.distortion_db[i]),
            bool(self.detected[i]),
        )


@dataclass(frozen=True)
class BandLines:
    """
    One band's multisine lines, as its capture's *_frf.npz holds them.
    """

    band: str
    freqs: Array
    response: dict[str, NDArray[np.complex128]]
    snr_db: dict[str, Array]
    # From phase sets only: per output, the noise and nonlinear distortion
    # levels (dB re the response) and where the distortion was detected.
    levels: dict[str, Levels] = dataclasses.field(default_factory=dict[str, Levels])

    @classmethod
    def load(cls, band: str, npz: Path) -> BandLines:
        with np.load(npz) as data:
            names = [k.removeprefix("H_") for k in data.files if k.startswith("H_")]
            levels = {
                n: Levels(
                    np.asarray(data[f"noise_db_{n}"], np.float64),
                    np.asarray(data[f"distortion_db_{n}"], np.float64),
                    np.asarray(data[f"distortion_detected_{n}"], np.bool_),
                )
                for n in names
                if f"distortion_db_{n}" in data.files
            }
            freqs = np.asarray(data["freqs"], np.float64)
            response = {n: np.asarray(data[f"H_{n}"]) for n in names}
            snr = {n: np.asarray(data[f"snr_db_{n}"], np.float64) for n in names}

        return cls(band, freqs, response, snr, levels)


@dataclass(frozen=True)
class Stitched:
    """
    One driven axis's response into every output, line by line over every
    band: each line taken from the band that saw it with the highest SNR.
    'source' indexes 'bands'.
    """

    bands: tuple[str, ...]
    freqs: Array
    response: dict[str, NDArray[np.complex128]]
    snr_db: dict[str, Array]
    source: dict[str, NDArray[np.int_]]
    # Each line's levels from its source band; NaN (not detected) where that
    # band was played without phase sets. Empty when no band had them.
    levels: dict[str, Levels] = dataclasses.field(default_factory=dict[str, Levels])


@dataclass(frozen=True)
class Overlap:
    """
    Two bands' answers on the lines they share, into one output: the second
    band's response over the first's.
    """

    first: str
    second: str
    output: str
    freqs: Array
    both_seen: NDArray[np.bool_]
    ratio: Array
    phase_deg: Array
    first_snr: Array
    second_snr: Array

    def medians(self) -> tuple[float, float] | None:
        if not self.both_seen.any():
            return None

        return (
            float(np.median(self.ratio[self.both_seen])),
            float(np.median(self.phase_deg[self.both_seen])),
        )

    def agrees(self) -> bool | None:
        m = self.medians()
        if m is None:
            return None

        return abs(m[0] - 1.0) <= AGREE_GAIN and abs(m[1]) <= AGREE_PHASE_DEG


def _key(f: float) -> float:
    # A line's frequency comes back from the estimator as k * fs / N, a few
    # micro-hertz off the design (9533.000002); lines are a whole 1 / period
    # apart, so a milli-hertz key matches them without merging neighbours.
    return round(float(f), 3)


def stitch(
    bands: Sequence[BandLines], seen_db: float = SEEN_SNR_DB
) -> tuple[Stitched, list[Overlap]]:
    """
    Merge the bands' lines into one response per output, and compare every
    pair of bands on the lines they share.
    """

    if not bands:
        raise ValueError("Nothing to stitch")
    outputs = [n for n in bands[0].response if all(n in b.response for b in bands)]
    keys = sorted({_key(f) for b in bands for f in b.freqs})
    where = {k: i for i, k in enumerate(keys)}
    freqs = np.array(keys, np.float64)

    response: dict[str, NDArray[np.complex128]] = {}
    snr: dict[str, Array] = {}
    source: dict[str, NDArray[np.int_]] = {}
    levels: dict[str, Levels] = {}
    for out in outputs:
        best = np.full(freqs.size, -np.inf)
        h = np.zeros(freqs.size, np.complex128)
        src = np.full(freqs.size, -1, np.int_)
        for i, b in enumerate(bands):
            for j, f in enumerate(b.freqs):
                k = where[_key(f)]
                if b.snr_db[out][j] > best[k]:
                    best[k], h[k], src[k] = b.snr_db[out][j], b.response[out][j], i
        response[out], snr[out], source[out] = h, best, src
        if any(out in b.levels for b in bands):
            noise = np.full(freqs.size, np.nan)
            dist = np.full(freqs.size, np.nan)
            hit = np.zeros(freqs.size, np.bool_)
            for i, b in enumerate(bands):
                if out not in b.levels:
                    continue
                for j, f in enumerate(b.freqs):
                    k = where[_key(f)]
                    if src[k] == i:
                        noise[k], dist[k], hit[k] = b.levels[out].take(j)
            levels[out] = Levels(noise, dist, hit)

    overlaps: list[Overlap] = []
    for a, b in itertools.combinations(bands, 2):
        ia = {_key(f): i for i, f in enumerate(a.freqs)}
        ib = {_key(f): i for i, f in enumerate(b.freqs)}
        shared = sorted(set(ia) & set(ib))
        if not shared:
            continue
        pa = np.array([ia[k] for k in shared])
        pb = np.array([ib[k] for k in shared])
        for out in outputs:
            ha, hb = a.response[out][pa], b.response[out][pb]
            sa, sb = a.snr_db[out][pa], b.snr_db[out][pb]
            quotient = hb / np.where(ha == 0, 1.0, ha)
            overlaps.append(
                Overlap(
                    first=a.band,
                    second=b.band,
                    output=out,
                    freqs=np.array(shared, np.float64),
                    both_seen=(sa >= seen_db) & (sb >= seen_db),
                    ratio=np.abs(quotient),
                    phase_deg=np.degrees(np.angle(quotient)),
                    first_snr=sa,
                    second_snr=sb,
                )
            )

    stitched = Stitched(
        tuple(b.band for b in bands), freqs, response, snr, source, levels
    )

    return stitched, overlaps


def overlap_note(o: Overlap, driven: str) -> str:
    role = "driven" if o.output == driven else "cross"
    head = (
        f"{o.first}/{o.second}, {o.output} ({role}): {o.freqs.size} shared lines, "
        f"{int(o.both_seen.sum())} seen in both"
    )
    m = o.medians()
    if m is None:
        return head + "; nothing to compare."
    k = o.both_seen
    verdict = "agree" if o.agrees() else "DISAGREE"

    return (
        f"{head}: gain ratio median {m[0]:.3f} ({o.ratio[k].min():.3f}-"
        f"{o.ratio[k].max():.3f}), phase median {m[1]:+.1f} deg "
        f"({o.phase_deg[k].min():+.1f} to {o.phase_deg[k].max():+.1f}): "
        f"{verdict} (within {AGREE_GAIN:.0%} and {AGREE_PHASE_DEG:g} deg)."
    )


def overlap_table(overlaps: Sequence[Overlap]) -> list[str]:
    """
    The driven axis's shared lines, band against band.
    """

    rows: list[list[float]] = []
    labels: list[str] = []
    for o in overlaps:
        for i, f in enumerate(o.freqs):
            labels.append(f"{f:,.0f} {o.first}/{o.second}")
            rows.append([o.first_snr[i], o.second_snr[i], o.ratio[i], o.phase_deg[i]])

    return render_table(
        labels,
        ["first_snr_db", "second_snr_db", "gain_ratio", "phase_diff_deg"],
        rows,
        corner_label="line",
    )


def stitched_section(
    axis: str,
    stitched: Stitched,
    overlaps: Sequence[Overlap],
    plots: Sequence[str],
    missing: Sequence[str],
) -> dict[str, Any]:
    f = stitched.freqs
    notes = [
        f"{f.size} lines, {f[0]:,.0f}-{f[-1]:,.0f} Hz, from "
        + ", ".join(stitched.bands)
        + "; each line from the band that saw it best."
    ]
    if missing:
        notes.append(
            f"NOT YET CAPTURED: {', '.join(missing)}; this response has gaps "
            "(carry on with --resume)."
        )
    for out, snr in stitched.snr_db.items():
        role = "driven" if out == axis else "cross"
        seen = snr >= SEEN_SNR_DB
        counts = np.bincount(stitched.source[out], minlength=len(stitched.bands))
        taken = ", ".join(
            f"{b} {int(c)}" for b, c in zip(stitched.bands, counts, strict=True)
        )
        below = "" if seen.all() else f"; below: {spans(f, ~seen)}"
        notes.append(
            f"{out} ({role}): {int(seen.sum())}/{f.size} lines seen at >= "
            f"{SEEN_SNR_DB:g} dB{below}. Median SNR {float(np.median(snr)):.0f} dB. "
            f"Lines taken from {taken}."
        )
    for out, lv in stitched.levels.items():
        notes.append(
            distortion_note(out, "driven" if out == axis else "cross", stitched, lv)
        )
    notes += [overlap_note(o, axis) for o in overlaps]
    driven = [o for o in overlaps if o.output == axis]
    section: dict[str, Any] = {
        "title": f"{axis} driven: stitched",
        "notes": [f"- {n}" for n in notes],
        "plots": list(plots),
    }
    if driven:
        section["tables"] = [(f"Shared lines, into {axis}", overlap_table(driven))]

    return section


def distortion_note(out: str, role: str, stitched: Stitched, lv: Levels) -> str:
    """
    How nonlinear the response into one output is, over the lines seen.
    """

    seen = stitched.snr_db[out] >= SEEN_SNR_DB
    measured = seen & ~np.isnan(lv.distortion_db)
    if not measured.any():
        return f"{out} ({role}): no seen line has phase sets to measure distortion."
    hit = measured & lv.detected
    noise = float(np.nanmedian(lv.noise_db[measured]))
    if not hit.any():
        return (
            f"{out} ({role}): nonlinear distortion not above the noise on any of "
            f"{int(measured.sum())} lines measured (noise median {noise:.0f} dB re "
            "the response)."
        )
    f = stitched.freqs
    worst = int(np.nanargmax(np.where(hit, lv.distortion_db, np.nan)))

    return (
        f"{out} ({role}): nonlinear distortion above the noise on "
        f"{int(hit.sum())}/{int(measured.sum())} lines measured "
        f"({spans(f[measured], hit[measured])}): median "
        f"{float(np.median(lv.distortion_db[hit])):.0f} dB re the response, worst "
        f"{lv.distortion_db[worst]:.0f} dB at {f[worst]:,.0f} Hz; noise median "
        f"{noise:.0f} dB."
    )


def write_stitched_files(
    record: Path, axis: str, stitched: Stitched
) -> tuple[list[Path], list[str]]:
    """
    The stitched response as CSV and npz, and a plot per output.
    """

    names = list(stitched.response)
    csv_path = record / f"{axis}_stitched.csv"
    with csv_path.open("w", newline="") as fh:
        out = csv.writer(fh)
        header = ["freq_hz"]
        for n in names:
            header += [
                f"{n}_band",
                f"{n}_nm_per_count",
                f"{n}_phase_deg",
                f"{n}_snr_db",
            ]
            if n in stitched.levels:
                header += [
                    f"{n}_noise_db",
                    f"{n}_distortion_db",
                    f"{n}_distortion_detected",
                ]
        out.writerow(header)
        for i, f in enumerate(stitched.freqs):
            row: list[str] = [f"{f:.6g}"]
            for n in names:
                h = stitched.response[n][i]
                row += [
                    stitched.bands[stitched.source[n][i]],
                    f"{abs(h):.6g}",
                    f"{np.degrees(np.angle(h)):.6g}",
                    f"{stitched.snr_db[n][i]:.6g}",
                ]
                if n in stitched.levels:
                    noise, dist, hit = stitched.levels[n].take(i)
                    row += [f"{noise:.6g}", f"{dist:.6g}", str(int(hit))]
            out.writerow(row)

    arrays: dict[str, Any] = {
        "freqs": stitched.freqs,
        "bands": np.array(stitched.bands),
    }
    for n in names:
        arrays[f"H_{n}"] = stitched.response[n]
        arrays[f"snr_db_{n}"] = stitched.snr_db[n]
        arrays[f"band_{n}"] = stitched.source[n]
        if n in stitched.levels:
            arrays[f"noise_db_{n}"] = stitched.levels[n].noise_db
            arrays[f"distortion_db_{n}"] = stitched.levels[n].distortion_db
            arrays[f"distortion_detected_{n}"] = stitched.levels[n].detected
    npz = record / f"{axis}_stitched.npz"
    np.savez(npz, **arrays)

    plots: list[str] = []
    for n in names:
        h = stitched.response[n]
        svg = record / f"{axis}_stitched_{n}.svg"
        plotting.save_stitched(
            str(svg),
            stitched.freqs,
            np.abs(h),
            np.degrees(np.angle(h)),
            stitched.snr_db[n],
            stitched.source[n],
            list(stitched.bands),
            SEEN_SNR_DB,
            f"{axis} driven: command {axis} -> position {n}",
        )
        plots.append(str(svg))
        if n in stitched.levels:
            lv = stitched.levels[n]
            levels_svg = record / f"{axis}_nonlinear_{n}.svg"
            plotting.save_bla(
                str(levels_svg),
                stitched.freqs,
                np.abs(h),
                lv.noise_db,
                lv.distortion_db,
                lv.detected,
                f"{axis} driven, into {n}: noise and nonlinear distortion",
                stitched.source[n],
                list(stitched.bands),
            )
            plots.append(str(levels_svg))

    return [csv_path, npz, *(Path(p) for p in plots)], plots


def write_stitched(
    profile: ProfileConfig, record: Path, progress: Progress, stopped: bool
) -> list[Path]:
    """
    Stitch each driven axis's completed bands and write the profile report.
    """

    written: list[Path] = []
    sections: list[dict[str, Any]] = []
    for axis in profile.axes:
        lines: list[BandLines] = []
        missing: list[str] = []
        for band in profile.bands:
            npz = record / band.name / f"{axis}_multisine_frf.npz"
            if (axis, band.name) in progress.done and npz.exists():
                lines.append(BandLines.load(band.name, npz))
            else:
                missing.append(band.name)
        if not lines:
            sections.append(
                {"title": f"{axis} driven: stitched", "notes": ["- Not captured yet."]}
            )
            continue
        stitched, overlaps = stitch(lines)
        files, plots = write_stitched_files(record, axis, stitched)
        written += files
        sections.append(stitched_section(axis, stitched, overlaps, plots, missing))

    written.append(profile_report(profile, record, progress, sections, stopped))

    return written


def profile_report(
    profile: ProfileConfig,
    record: Path,
    progress: Progress,
    sections: list[dict[str, Any]],
    stopped: bool,
) -> Path:
    rig = profile.rig
    total = len(profile.axes) * len(profile.bands)
    done = sum(
        (a, b.name) in progress.done for a in profile.axes for b in profile.bands
    )
    header = [
        f"Rig: {rig.name} at {rig.panda_address}",
        f"Command rate: {rig.drive_rate_hz:g} Hz (PGEN); capture rate: "
        f"{rig.sample_rate_hz:g} Hz",
        f"Axes driven, one at a time: {', '.join(profile.axes)}",
        f"Level: {profile.level:g} x each band's configured amplitude "
        f"({20 * np.log10(profile.level):+.1f} dB)",
        "Bands: "
        + "; ".join(
            f"{b.name} {b.require_multisine().f_start:,.0f}-"
            f"{b.require_multisine().f_end:,.0f} Hz ({b.name}/report.md)"
            for b in profile.bands
        ),
        f"Captures complete: {done}/{total}",
        f"Written: {datetime.now(UTC).isoformat(timespec='seconds')}",
    ]
    if stopped:
        header.append("STOPPED early by the operator; carry on with --resume.")
    checks: list[str] = []
    for s in progress.sessions:
        checks.append(
            f"- Session {s.get('started', '?')} ({', '.join(s.get('axes', []))}):"
        )
        checks += [f"  - {line}" for line in s.get("checks", [])]
    if checks:
        sections = [{"title": "Checks before driving", "notes": checks}, *sections]

    return Path(write_report(f"Profile {profile.name}", header, sections, str(record)))


def reanalyse_profile(profile: ProfileConfig, record: Path) -> list[Path]:
    """
    Redo every band's analysis from its captures and stitch again. No
    hardware. Each band's first report is kept as report_original.md.
    """

    progress = Progress.load(record)
    if not (record / PROGRESS).exists():
        raise FileNotFoundError(f"{record} is not a profile run (no {PROGRESS})")
    written: list[Path] = []
    for band in profile.bands:
        band_dir = record / band.name
        if any(band_dir.glob("*_multisine.h5")):
            written += reanalyse_recon(band, band_dir)
    written += write_stitched(profile, record, progress, False)

    return written


def find_run(profile: ProfileConfig, run: Path) -> Path:
    """
    A run directory, 'latest' meaning the newest.
    """

    return latest_run_dir(profile.record_dir()) if str(run) == "latest" else run
