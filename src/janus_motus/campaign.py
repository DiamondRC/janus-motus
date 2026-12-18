"""
A plant-data campaign: raw open-loop records for fitting a plant model.

Segments run in order, each on every axis in turn with the other axes'
commands held at zero:
- a multisine segment plays dense random-phase multisines: every DFT bin
  of a long period (or random-odd bins) across its band, a new phase
  realisation per record, at each of its levels and held offsets. Each
  record repeats its period a few times, so its noise is measurable too;
- a reference segment plays the campaign's reference bands (recon
  multisines, fixed phases) so the plant's drift over a session shows.

The stage is a flexure on springs: an offset held under the excitation
holds the stage away from rest, so offsets cover the travel open loop.

A run directory:
  report.md        every record's checks, and the drift between references
  campaign.json    the campaign and reference band configs as run
  progress.json    the captures completed, so a stopped run can resume
  records.csv      the dataset index: one row per record, in time order
  <segment>/       per record <stem>.h5 (the capture), <stem>.json (what was
                   played and when, and its checks) and <stem>_lines.npz
                   (each line's frequency, amplitude and phase: the command
                   exactly), <stem>_frf.npz (its response, period-averaged)
  <reference>/<band>/  a recon capture per axis, as a profile's bands
"""

from __future__ import annotations

import asyncio
import csv
import dataclasses
import hashlib
import json
import math
import os
from collections.abc import Callable, Sequence
from dataclasses import dataclass
from datetime import UTC, datetime
from pathlib import Path
from typing import Any

import h5py
import numpy as np
from numpy.typing import NDArray

from janus_motus import excitation as ex
from janus_motus import signals
from janus_motus.ck3m import Ck3mSpec, read_values
from janus_motus.ck3m_motors import ArmAxes
from janus_motus.config import ExperimentConfig, latest_run_dir, new_run_dir
from janus_motus.experiment import (
    SEEN_SNR_DB,
    analyse_recon_capture,
    capture_gaps,
    drift_cutoff,
    run_drive,
    save_responses,
)
from janus_motus.frf import FRF, high_passed, load_capture, periodic_frf
from janus_motus.panda import Connection, Panda, run_axis_capture, run_multi_capture
from janus_motus.preview import BuiltExcitation, build_drive, build_multisine
from janus_motus.profile import (
    PROGRESS,
    Checks,
    PreflightError,
    Progress,
    ReadCk3m,
    _set_aside,  # pyright: ignore[reportPrivateUsage]
    check_ck3m,
    check_panda,
)
from janus_motus.report import write_report
from janus_motus.rig import RigSpec
from janus_motus.tables import render_table
from janus_motus.travel import EncoderLostError, lost_links

Array = NDArray[np.float64]
Complex = NDArray[np.complex128]

RECORDS_CSV = "records.csv"

# Frequency regions a record's response and the references' drift are
# summarised over (Hz): the suspension and its coupling, the mid band, the
# upper modes, and the band past the ~5.5 kHz mode that drifts.
REGIONS: tuple[tuple[float, float], ...] = (
    (0.0, 300.0),
    (300.0, 1200.0),
    (1200.0, 5000.0),
    (5000.0, 10000.0),
)
REGION_LABELS = ("<300 Hz", "0.3-1.2k", "1.2-5k", ">5k")

# Before the fade-in has moved anything: the stage's rest position.
REST_S = 0.05


def _quiet(_line: str) -> None:
    pass


@dataclass(frozen=True)
class MultisineSegment:
    """
    Dense random-phase multisines on f_start..f_end: every bin of a 'period'
    long period (or, with odd_group > 1, random-odd bins), one capture per
    record of settle_periods + periods + a fade-out period.

    The peak sits at amplitude_fraction x level of the envelope (the axis's
    safe_amplitude, or envelope_counts where the rig allows a raised one).
    Line amplitudes follow the pre-emphasis and, with inverse_gain > 0, one
    over the baseline run's gain on that axis to that power (1 asks the stage
    to answer evenly across the band); max_boost_db caps their spread. Flat
    is usually best for a dense multisine: its power is spread so thin that
    shaping toward weak high-frequency lines takes from the lines the stage
    answers without bringing those out of the noise (2026-10-15).

    Every record is its own realisation: its seed is 'seed' plus its place in
    the segment, counted over the rig's axes, so a run on fewer axes plays
    the same records for the axes it does drive.
    """

    name: str
    f_start: float
    f_end: float
    period: float = 10.0
    periods: int = 3
    settle_periods: int = 1
    odd_group: int = 0
    amplitude_fraction: float = 0.5
    envelope_counts: float = 0.0
    levels: tuple[float, ...] = (1.0,)
    offsets: tuple[float, ...] = (0.0,)
    # In place of offsets: fractions of each axis's room on that side (its
    # safe_offset less the excitation's peak), so one list suits axes with
    # different, or lopsided, travel. -1 and 1 are the furthest allowed.
    offset_fractions: tuple[float, ...] = ()
    realisations: int = 1
    seed: int = 0
    pre_emphasis_db_oct: float = 0.0
    pre_emphasis_pivot: float = 300.0
    inverse_gain: float = 0.0
    max_boost_db: float = 30.0

    kind = "multisine"

    def __post_init__(self) -> None:
        if self.periods < 2:
            raise ValueError(
                f"Segment {self.name!r}: periods must be at least 2, so each "
                "record's noise can be measured"
            )
        if self.settle_periods < 1:
            raise ValueError(f"Segment {self.name!r}: settle_periods must be >= 1")
        if self.realisations < 1 or not self.levels or not self.offsets:
            raise ValueError(
                f"Segment {self.name!r} needs a level, an offset and a realisation"
            )
        if self.offset_fractions and self.offsets != (0.0,):
            raise ValueError(
                f"Segment {self.name!r}: give offsets or offset_fractions, not both"
            )
        if any(abs(f) > 1.0 for f in self.offset_fractions):
            raise ValueError(
                f"Segment {self.name!r}: offset_fractions must be within [-1, 1]"
            )
        if self.inverse_gain < 0.0:
            raise ValueError(f"Segment {self.name!r}: inverse_gain must be >= 0")
        for level in self.levels:
            if not 0.0 < self.amplitude_fraction * level <= 1.0:
                raise ValueError(
                    f"Segment {self.name!r}: level {level:g} puts the peak at "
                    f"{self.amplitude_fraction * level:g} of the envelope; it "
                    "must be in (0, 1]"
                )

    def line_freqs(self) -> Array:
        return ex.grid_lines(
            self.f_start, self.f_end, self.period, self.odd_group, self.seed
        )

    def axis_offsets(self, rig: RigSpec, axis: str, level: float) -> list[float]:
        """
        The offsets this segment holds 'axis' at, at 'level', in counts.
        """

        if not self.offset_fractions:
            return list(self.offsets)
        try:
            envelope = rig.multisine_envelope(axis, self.f_start, self.envelope_counts)
        except ValueError:
            envelope = 0.0  # check_records reports it
        peak = self.amplitude_fraction * level * envelope
        return [fraction_offset(rig, axis, f, peak) for f in self.offset_fractions]

    def records(self, rig: RigSpec, axes: Sequence[str]) -> list[RecordSpec]:
        out: list[RecordSpec] = []
        count = len(self.offset_fractions) or len(self.offsets)
        per_axis = len(self.levels) * count * self.realisations
        for axis in axes:
            index = rig.axis_names.index(axis) * per_axis
            for level in self.levels:
                for offset in self.axis_offsets(rig, axis, level):
                    for r in range(self.realisations):
                        out.append(
                            RecordSpec(
                                self.name, axis, level, offset, r, self.seed + index
                            )
                        )
                        index += 1

        return out

    def table_rows(self, drive_rate_hz: float) -> int:
        n = int(round(self.period * drive_rate_hz))

        return (self.settle_periods + self.periods + 1) * n + 1


@dataclass(frozen=True)
class ReferenceSegment:
    """
    The campaign's reference bands, once on every axis.
    """

    name: str

    kind = "reference"


SIGNAL_KINDS = ("mimo", "noise", "moves", "sweep", "quiet")


@dataclass(frozen=True)
class SignalSegment:
    """
    Records that are not single-axis multisines, each played through as many
    PGENs as it drives axes at once ('groups'; by default every campaign
    axis together for mimo, each alone otherwise):
    - mimo: random-phase multisines on every axis of a group at once, the
      band's lines dealt out so no two axes share one; every output's
      response to every input comes out of one record;
    - noise: band-limited Gaussian noise, one band per record in turn
      ((f_lo, f_hi, dB/octave) in 'bands'), not periodic;
    - moves: point-to-point moves (steps, S-curves, trapezoids) between
      random targets within target_fraction of the axis's safe_offset;
    - sweep: a slow sine through sweep_fraction of the safe_offset range,
      with band noise riding on it;
    - quiet: no command at all, the amplifiers on: the noise floor.

    Every record's motion is predicted through the baseline's measured
    response before it is driven; a moves, noise or sweep record that would
    leave the allowed range (usable_fraction of the end stops, less
    stop_margin_um) is scaled down to fit, and the factor recorded.
    """

    name: str
    kind: str
    groups: tuple[tuple[str, ...], ...] = ()
    records: int = 1
    seed: int = 0
    seconds: float = 30.0  # noise and quiet
    levels: tuple[float, ...] = (1.0,)  # mimo and noise
    amplitude_fraction: float = 0.5  # of the envelope (safe_amplitude)
    # mimo
    f_start: float = 5.0
    f_end: float = 2000.0
    period: float = 10.0
    periods: int = 3
    settle_periods: int = 1
    envelope_counts: float = 0.0
    # noise, and the noise riding a sweep
    bands: tuple[tuple[float, float, float], ...] = ((5.0, 2000.0, 0.0),)
    # moves
    count: int = 12
    target_fraction: float = 0.8
    move_s: tuple[float, float] = (0.005, 0.4)
    dwell_s: tuple[float, float] = (0.15, 0.6)
    profiles: tuple[str, ...] = signals.PROFILES
    # sweep
    sweep_period_s: float = 20.0
    cycles: int = 2
    sweep_fraction: float = 0.9
    ride_fraction: float = 0.1

    def __post_init__(self) -> None:
        if self.kind not in SIGNAL_KINDS:
            raise ValueError(f"Segment {self.name!r}: unknown kind {self.kind!r}")
        if self.records < 1 or not self.levels:
            raise ValueError(f"Segment {self.name!r} needs a record and a level")
        if self.kind == "mimo" and self.periods < 2:
            raise ValueError(f"Segment {self.name!r}: periods must be at least 2")
        for p in self.profiles:
            signals.move_shape(p, 2)  # raises on an unknown profile
        if not 0.0 < self.target_fraction <= 1.0 or not 0.0 < self.sweep_fraction <= 1:
            raise ValueError(f"Segment {self.name!r}: fractions must be in (0, 1]")

    def axis_groups(self, axes: Sequence[str]) -> list[tuple[str, ...]]:
        groups = [tuple(g) for g in self.groups if all(a in axes for a in g)]
        if self.groups:
            return groups
        return [tuple(axes)] if self.kind == "mimo" else [(a,) for a in axes]

    def signal_records(self, rig: RigSpec, axes: Sequence[str]) -> list[SignalRecord]:
        out: list[SignalRecord] = []
        for group in self.axis_groups(axes):
            # The seed depends on the group's axes, not its place, so a run
            # on fewer axes plays the same records for the groups it keeps.
            base = self.seed + 10_000 * sum(
                (rig.axis_names.index(a) + 1) * 4**i for i, a in enumerate(group)
            )
            index = 0
            for level in self.levels if self.kind in ("mimo", "noise") else (1.0,):
                for r in range(self.records):
                    seed = base + index
                    out.append(
                        SignalRecord(self.name, self.kind, group, level, r, seed)
                    )
                    index += 1

        return out


@dataclass(frozen=True)
class SignalRecord:
    segment: str
    kind: str
    axes: tuple[str, ...]
    level: float
    index: int
    seed: int

    @property
    def stem(self) -> str:
        return f"{''.join(self.axes)}_l{self.level:g}_r{self.index + 1}"

    @property
    def key(self) -> str:
        return f"{self.segment}/{self.stem}"


@dataclass(frozen=True)
class ClosedLoopSegment:
    """
    Trajectories through the PandA PID (the 'drive' command's runs, one per
    drive config), so the dataset has the stage under feedback too. Each run
    keeps its own directory, report and capture under the segment's.
    """

    name: str
    drives: tuple[Path, ...]

    kind = "closed_loop"


Segment = MultisineSegment | ReferenceSegment | SignalSegment | ClosedLoopSegment


@dataclass(frozen=True)
class RecordSpec:
    """
    One multisine record: which segment, axis, level, offset, realisation.
    """

    segment: str
    axis: str
    level: float
    offset: float
    realisation: int
    seed: int

    @property
    def stem(self) -> str:
        return f"{self.axis}_l{self.level:g}_o{self.offset:g}_r{self.realisation + 1}"

    @property
    def key(self) -> str:
        return f"{self.segment}/{self.stem}"


@dataclass(frozen=True)
class CampaignConfig:
    name: str
    out_dir: Path
    rig: RigSpec
    axes: tuple[str, ...]
    segments: tuple[Segment, ...]
    reference_bands: tuple[ExperimentConfig, ...] = ()
    # A profile run directory: each axis's <axis>_stitched.npz shapes the
    # inverse_gain segments and is what every record is compared with.
    baseline: Path | None = None
    ck3m: Ck3mSpec | None = None
    raw: dict[str, Any] = dataclasses.field(default_factory=dict[str, Any])
    # The range any predicted motion must stay in: usable_fraction of each
    # axis's stops_um, less stop_margin_um (how far the other axes moved the
    # stops at the corners).
    usable_fraction: float = 0.875
    stop_margin_um: float = 40.0
    # Travel runs to index alongside the records (travel_index.csv): slow
    # ramps out to the stops, the static map the campaign never drives into.
    travel_runs: tuple[Path, ...] = ()

    def __post_init__(self) -> None:
        names = [s.name for s in self.segments]
        if not names:
            raise ValueError(f"Campaign {self.name!r} lists no segments")
        if len(set(names)) != len(names):
            raise ValueError(f"Campaign {self.name!r} has two segments named alike")
        unknown = set(self.axes) - set(self.rig.axis_names)
        if unknown or not self.axes:
            raise ValueError(
                f"Campaign axes {list(self.axes)} must be some of the rig's "
                f"{list(self.rig.axis_names)}"
            )
        if (
            any(isinstance(s, ReferenceSegment) for s in self.segments)
            and not self.reference_bands
        ):
            raise ValueError(
                f"Campaign {self.name!r} has a reference segment but no reference_bands"
            )
        if self.baseline is None and any(
            isinstance(s, MultisineSegment) and s.inverse_gain for s in self.segments
        ):
            raise ValueError("An inverse_gain segment needs the campaign's baseline")
        if self.baseline is None and any(
            isinstance(s, SignalSegment) and s.kind != "quiet" for s in self.segments
        ):
            raise ValueError(
                "mimo, noise, moves and sweep segments need the campaign's baseline "
                "(their motion is predicted through it before driving)"
            )

    def allowed_um(self, axis: str) -> tuple[float, float]:
        """
        The (low, high) displacement, um from rest, a command may be
        predicted to reach on 'axis'.
        """

        rig = dataclasses.replace(
            self.rig,
            usable_fraction=self.usable_fraction,
            stop_margin_um=self.stop_margin_um,
        )
        return rig.allowed_um(axis)

    def record_dir(self) -> Path:
        return self.out_dir / self.name

    def with_seed_offset(self, offset: int) -> CampaignConfig:
        """
        The campaign with every multisine and signal segment's seed moved by
        'offset': new realisations of the same design. References keep
        theirs, so drift stays comparable. Recorded in the run's
        campaign.json (a resume must give the same offset).
        """

        if offset == 0:
            return self
        segments = tuple(
            dataclasses.replace(s, seed=s.seed + offset)
            if isinstance(s, MultisineSegment | SignalSegment)
            else s
            for s in self.segments
        )
        raw = {**self.raw, "campaign": {**self.raw["campaign"], "seed_offset": offset}}

        return dataclasses.replace(self, segments=segments, raw=raw)

    def with_axes(self, axes: Sequence[str]) -> CampaignConfig:
        axes = tuple(axes)
        bands = tuple(dataclasses.replace(b, axes=axes) for b in self.reference_bands)

        return dataclasses.replace(self, axes=axes, reference_bands=bands)

    @classmethod
    def from_json(cls, path: str | Path) -> CampaignConfig:
        config_path = Path(path).resolve()
        if not config_path.is_file():
            raise FileNotFoundError(f"No campaign config at {path}")
        base = config_path.parent
        raw: dict[str, Any] = json.loads(config_path.read_text())

        def _resolve(rel: object) -> Path:
            candidate = Path(str(rel)).expanduser()
            return candidate if candidate.is_absolute() else base / candidate

        rig = RigSpec.from_toml(_resolve(raw["rig"]))
        rate = float(raw.get("capture_rate_hz", 0.0))
        if rate:
            rig = dataclasses.replace(rig, sample_rate_hz=rate)
        axes = tuple(str(a) for a in raw.get("axes", rig.axis_names))

        bands: list[ExperimentConfig] = []
        band_raw: dict[str, Any] = {}
        for rel in raw.get("reference_bands", []):
            band_path = _resolve(rel)
            if not band_path.is_file():
                raise FileNotFoundError(
                    f"Campaign {config_path.name} names reference band {rel}, "
                    f"which is not there ({band_path})"
                )
            band = ExperimentConfig.from_json(band_path)
            spec = band.require_multisine()
            if spec.phase_sets != 1:
                raise ValueError(f"Reference band {band.name} must be one phase set")
            band = dataclasses.replace(band, rig=rig, axes=axes, chirp=None)
            bands.append(band)
            band_raw[band.name] = json.loads(band_path.read_text())

        segments = tuple(_segment(s, _resolve) for s in raw["segments"])
        baseline = _resolve(raw["baseline"]) if "baseline" in raw else None
        ck3m = Ck3mSpec.from_toml(_resolve(raw["ck3m"])) if "ck3m" in raw else None

        return cls(
            name=str(raw["name"]),
            out_dir=_resolve(raw.get("out_dir", "runs")),
            rig=rig,
            axes=axes,
            segments=segments,
            reference_bands=tuple(bands),
            baseline=baseline,
            ck3m=ck3m,
            raw={"campaign": raw, "reference_bands": band_raw},
            usable_fraction=float(raw.get("usable_fraction", 0.875)),
            stop_margin_um=float(raw.get("stop_margin_um", 40.0)),
            travel_runs=tuple(_resolve(r) for r in raw.get("travel_runs", [])),
        )


_SEGMENT_FIELDS = {f.name for f in dataclasses.fields(MultisineSegment)}


_SIGNAL_FIELDS = {f.name for f in dataclasses.fields(SignalSegment)}


def _signal_segment(raw: dict[str, Any]) -> SignalSegment:
    name = str(raw["name"])
    unknown = set(raw) - _SIGNAL_FIELDS
    if unknown:
        raise ValueError(f"Segment {name!r}: unknown fields {sorted(unknown)}")
    fields: dict[str, Any] = dict(raw)
    if "groups" in fields:
        fields["groups"] = tuple(tuple(str(a) for a in g) for g in fields["groups"])
    if "levels" in fields:
        fields["levels"] = tuple(float(v) for v in fields["levels"])
    if "bands" in fields:
        fields["bands"] = tuple(
            (float(b[0]), float(b[1]), float(b[2]) if len(b) > 2 else 0.0)
            for b in fields["bands"]
        )
    for key in ("move_s", "dwell_s"):
        if key in fields:
            fields[key] = (float(fields[key][0]), float(fields[key][1]))
    if "profiles" in fields:
        fields["profiles"] = tuple(str(p) for p in fields["profiles"])

    return SignalSegment(**fields)


def _segment(raw: dict[str, Any], resolve: Callable[[object], Path]) -> Segment:
    kind = raw.get("kind", "multisine")
    name = str(raw["name"])
    if kind == "reference":
        return ReferenceSegment(name)
    if kind in SIGNAL_KINDS:
        return _signal_segment(raw)
    if kind == "closed_loop":
        unknown = set(raw) - {"name", "kind", "drives"}
        if unknown:
            raise ValueError(f"Segment {name!r}: unknown fields {sorted(unknown)}")
        drives = tuple(resolve(d) for d in raw.get("drives", []))
        missing = [str(d) for d in drives if not d.is_file()]
        if not drives or missing:
            raise ValueError(f"Segment {name!r}: drive configs missing: {missing}")
        return ClosedLoopSegment(name, drives)
    if kind != "multisine":
        raise ValueError(f"Segment {name!r}: unknown kind {kind!r}")
    unknown = set(raw) - _SEGMENT_FIELDS - {"kind"}
    if unknown:
        raise ValueError(f"Segment {name!r}: unknown fields {sorted(unknown)}")
    fields: dict[str, Any] = dict(raw)
    fields.pop("kind", None)
    if "inverse_gain" in fields:
        fields["inverse_gain"] = float(fields["inverse_gain"])
    for key in ("levels", "offsets", "offset_fractions"):
        if key in fields:
            fields[key] = tuple(float(v) for v in fields[key])

    return MultisineSegment(**fields)


# --- Building ----------------------------------------------------------------


def load_baseline(baseline: Path, axis: str) -> tuple[Array, Complex, Array]:
    """
    The baseline run's response of 'axis' to its own drive: (freqs, H in nm
    per count, SNR dB).
    """

    npz = baseline / f"{axis}_stitched.npz"
    if not npz.exists():
        raise FileNotFoundError(f"The baseline has no {npz.name} ({npz})")
    with np.load(npz) as data:
        return (
            np.asarray(data["freqs"], np.float64),
            np.asarray(data[f"H_{axis}"], np.complex128),
            np.asarray(data[f"snr_db_{axis}"], np.float64),
        )


def line_amplitudes(
    campaign: CampaignConfig, segment: MultisineSegment, axis: str, freqs: Array
) -> Array:
    """
    Each line's relative amplitude, largest 1: the pre-emphasis, times the
    baseline's gain to the power -inverse_gain, no line under max_boost_db
    below the largest.
    """

    weights = ex.pre_emphasis(
        freqs, segment.pre_emphasis_db_oct, segment.pre_emphasis_pivot
    )
    if segment.inverse_gain:
        assert campaign.baseline is not None
        f, h, snr = load_baseline(campaign.baseline, axis)
        seen = snr >= SEEN_SNR_DB
        log_gain = np.interp(np.log(freqs), np.log(f[seen]), np.log(np.abs(h[seen])))
        weights = weights * np.exp(-segment.inverse_gain * log_gain)
    weights = weights / np.max(weights)

    return np.maximum(weights, 10.0 ** (-segment.max_boost_db / 20.0))


@dataclass(frozen=True)
class BuiltRecord:
    """
    A record ready to drive: its table, and what is in it.
    """

    spec: RecordSpec
    table: list[str]
    freqs: Array
    amplitudes: Array  # peak counts per line
    phases: Array
    peak: float  # the excitation's peak, offset aside
    envelope: float
    sample_rate: float

    @property
    def duration(self) -> float:
        return len(self.table) / self.sample_rate

    @property
    def sha256(self) -> str:
        return hashlib.sha256("\n".join(self.table).encode()).hexdigest()


def offset_limit(rig: RigSpec, axis: str, offset: float, peak: float) -> str | None:
    """
    Why 'offset' under an excitation peaking at 'peak' may not be driven on
    'axis', or None if it may.
    """

    span = rig.axis(axis).offset_range
    if offset == 0.0:
        return None
    if span is None:
        return f"{axis} has no safe_offset in the rig config, so no offset is allowed"
    side = span[1] if offset > 0 else span[0]
    if abs(offset) > abs(side):
        return f"offset {offset:g} is over {axis}'s safe_offset {side:g}"
    if abs(offset) + peak > abs(side):
        return (
            f"offset {offset:g} plus the excitation's {peak:,.0f} peak is past "
            f"{axis}'s safe_offset {side:g}"
        )

    return None


def fraction_offset(rig: RigSpec, axis: str, fraction: float, peak: float) -> float:
    """
    The offset (whole counts) 'fraction' of the way from rest to the
    furthest an excitation peaking at 'peak' may be held that way: its side
    of safe_offset less the peak. 0 where the axis allows no offset.
    """

    span = rig.axis(axis).offset_range
    if span is None or fraction == 0.0:
        return 0.0
    side = span[1] if fraction > 0 else span[0]
    room = max(abs(side) - peak, 0.0)

    return float(round(math.copysign(abs(fraction) * room, fraction)))


def check_records(campaign: CampaignConfig) -> list[str]:
    """
    Every reason a multisine record could not be driven, found without
    building one.
    """

    problems: list[str] = []
    rig = campaign.rig
    nyquist = rig.drive_rate_hz / 2.0
    for segment in campaign.segments:
        if not isinstance(segment, MultisineSegment):
            continue
        if segment.f_end >= nyquist:
            problems.append(
                f"{segment.name}: f_end {segment.f_end:g} Hz is not below the "
                f"{nyquist:g} Hz Nyquist of the {rig.drive_rate_hz:g} Hz command"
            )
        rows = segment.table_rows(rig.drive_rate_hz)
        if rows > ex.PGEN_TABLE_ROWS:
            problems.append(
                f"{segment.name}: {rows:,} rows is more than one PGEN table holds "
                f"({ex.PGEN_TABLE_ROWS:,}); shorten the period or the periods"
            )
        for axis in campaign.axes:
            try:
                rig.axis(axis).require_dac()
                envelope = rig.multisine_envelope(
                    axis, segment.f_start, segment.envelope_counts
                )
            except ValueError as exc:
                problems.append(f"{segment.name} on {axis}: {exc}")
                continue
            for level in segment.levels:
                peak = segment.amplitude_fraction * level * envelope
                for offset in segment.axis_offsets(rig, axis, level):
                    why = offset_limit(rig, axis, offset, peak)
                    if why is not None:
                        problems.append(f"{segment.name} on {axis}: {why}")
        if segment.inverse_gain and campaign.baseline is not None:
            for axis in campaign.axes:
                if not (campaign.baseline / f"{axis}_stitched.npz").exists():
                    problems.append(
                        f"{segment.name}: the baseline {campaign.baseline} has no "
                        f"{axis}_stitched.npz to shape {axis} by"
                    )

    problems += check_signals(campaign)
    for segment in campaign.segments:
        if isinstance(segment, SignalSegment) and segment.kind != "quiet":
            for axis in campaign.axes:
                if campaign.rig.axis(axis).stops_um is None:
                    problems.append(
                        f"{segment.name}: {axis} has no stops_um in the rig"
                    )

    return list(dict.fromkeys(problems))


def build_record(
    campaign: CampaignConfig, segment: MultisineSegment, spec: RecordSpec
) -> BuiltRecord:
    """
    One record's table: its realisation, scaled, repeated, faded in and
    out, on its held offset.
    """

    rig = campaign.rig
    fs = rig.drive_rate_hz
    freqs = segment.line_freqs()
    weights = line_amplitudes(campaign, segment, spec.axis, freqs)
    phases = ex.random_phases(freqs.size, spec.seed)
    shape = ex.multisine_fft(fs, segment.period, freqs, phases, weights)
    envelope = rig.multisine_envelope(
        spec.axis, segment.f_start, segment.envelope_counts
    )
    scaled = ex.scale_to_envelope(
        shape, envelope, segment.amplitude_fraction * spec.level
    )
    why = offset_limit(rig, spec.axis, spec.offset, scaled.peak)
    if why is not None:
        raise ValueError(f"{spec.key}: {why}")
    played = ex.periodic_record(scaled.samples, segment.settle_periods, segment.periods)
    played = played + ex.held_offset(len(played), len(scaled.samples), spec.offset)
    command = dataclasses.replace(scaled, samples=played)

    return BuiltRecord(
        spec=spec,
        table=ex.to_pgen_table(command),
        freqs=freqs,
        amplitudes=weights * scaled.peak / float(np.max(np.abs(shape))),
        phases=phases,
        peak=scaled.peak,
        envelope=envelope,
        sample_rate=fs,
    )


# The CK3M clamps every amplifier command here (MaxDac); no table goes past
# CK3M_CLAMP_MARGIN counts short of it.
CK3M_MAX_DAC = 3932.0
CK3M_CLAMP_MARGIN = 32.0


@dataclass(frozen=True)
class BuiltSignal:
    """
    A signal record ready to drive: a table per driven axis, what was in
    it, and the motion predicted for it.
    """

    record: SignalRecord
    tables: dict[str, list[str]]
    sample_rate: float
    info: dict[str, Any]
    arrays: dict[str, Array]  # saved as <stem>_signal.npz
    predicted: dict[str, tuple[float, float]]  # (min, max) um per axis
    scaled_by: float = 1.0

    @property
    def duration(self) -> float:
        return len(next(iter(self.tables.values()))) / self.sample_rate


_BUILT: dict[tuple[int, str], BuiltSignal] = {}
_PLANTS: dict[tuple[str, tuple[str, ...]], signals.Plant] = {}


def plant(campaign: CampaignConfig) -> signals.Plant:
    assert campaign.baseline is not None
    key = (str(campaign.baseline), campaign.rig.axis_names)
    if key not in _PLANTS:
        _PLANTS[key] = signals.Plant(campaign.baseline, campaign.rig.axis_names)
    return _PLANTS[key]


def build_signal(campaign: CampaignConfig, rec: SignalRecord) -> BuiltSignal:
    """
    The record's commands, from its seed, checked (and for moves, noise and
    sweeps scaled) so the predicted motion stays in the allowed range.
    Cached: planning and driving build each record once.
    """

    key = (id(campaign), rec.key)
    if key not in _BUILT:
        _BUILT[key] = _build_signal(campaign, rec)
    return _BUILT[key]


def _build_signal(campaign: CampaignConfig, rec: SignalRecord) -> BuiltSignal:
    rig = campaign.rig
    fs = rig.drive_rate_hz
    segment = next(s for s in campaign.segments if s.name == rec.segment)
    assert isinstance(segment, SignalSegment)
    commands: dict[str, Array] = {}
    arrays: dict[str, Array] = {}
    info: dict[str, Any] = {"kind": rec.kind}
    n_fade = int(round(0.25 * fs))

    def room(axis: str, fraction: float) -> tuple[float, float]:
        span = rig.axis(axis).offset_range
        if span is None:
            raise ValueError(f"{axis} has no safe_offset, so it cannot be moved")
        return fraction * span[0], fraction * span[1]

    if rec.kind == "quiet":
        commands[rec.axes[0]] = np.zeros(int(round(segment.seconds * fs)) + 1)
    elif rec.kind == "mimo":
        freqs = ex.grid_lines(segment.f_start, segment.f_end, segment.period)
        split = signals.interleaved(freqs, len(rec.axes), rec.seed)
        for i, axis in enumerate(rec.axes):
            phases = ex.random_phases(split[i].size, rec.seed + i + 1)
            shape = ex.multisine_fft(
                fs, segment.period, split[i], phases, np.ones(split[i].size)
            )
            envelope = rig.multisine_envelope(
                axis, segment.f_start, segment.envelope_counts
            )
            scaled = ex.scale_to_envelope(
                shape, envelope, segment.amplitude_fraction * rec.level
            )
            commands[axis] = ex.periodic_record(
                scaled.samples, segment.settle_periods, segment.periods
            )
            arrays[f"freqs_{axis}"] = split[i]
            arrays[f"phases_{axis}"] = phases
            arrays[f"amplitude_{axis}"] = np.full(
                split[i].size, scaled.peak / float(np.max(np.abs(shape)))
            )
        info.update(
            f_start=segment.f_start,
            f_end=segment.f_end,
            period_s=segment.period,
            settle_periods=segment.settle_periods,
            periods=segment.periods,
            lines=int(freqs.size),
        )
    elif rec.kind == "noise":
        f_lo, f_hi, slope = segment.bands[rec.index % len(segment.bands)]
        n = int(round(segment.seconds * fs))
        for i, axis in enumerate(rec.axes):
            peak = (
                segment.amplitude_fraction * rec.level * rig.axis(axis).safe_amplitude
            )
            x = signals.band_noise(n, fs, f_lo, f_hi, slope, rec.seed + i)
            commands[axis] = ex.tapered(peak * x, n_fade)
        info.update(f_start=f_lo, f_end=f_hi, slope_db_oct=slope)
    elif rec.kind == "moves":
        logs: dict[str, Any] = {}
        for i, axis in enumerate(rec.axes):
            low, high = room(axis, segment.target_fraction)
            cmd, log = signals.moves(
                fs,
                low,
                high,
                segment.count,
                rec.seed + i,
                segment.move_s,
                segment.dwell_s,
                segment.profiles,
            )
            commands[axis] = cmd
            logs[axis] = log
        info["moves"] = logs
    elif rec.kind == "sweep":
        f_lo, f_hi, slope = segment.bands[0]
        for i, axis in enumerate(rec.axes):
            low, high = room(axis, segment.sweep_fraction)
            slow = signals.sweep(fs, segment.sweep_period_s, segment.cycles, low, high)
            ride = signals.band_noise(
                len(slow) - 1, fs, f_lo, f_hi, slope, rec.seed + i
            )
            peak = segment.ride_fraction * rig.axis(axis).safe_amplitude
            commands[axis] = slow + ex.tapered(peak * ride, n_fade)
        info.update(
            sweep_period_s=segment.sweep_period_s,
            cycles=segment.cycles,
            f_start=f_lo,
            f_end=f_hi,
            slope_db_oct=slope,
        )

    length = max(len(c) for c in commands.values())
    commands = {a: np.pad(c, (0, length - len(c))) for a, c in commands.items()}

    factor = 1.0
    predicted: dict[str, tuple[float, float]] = {}
    if rec.kind != "quiet":
        model = plant(campaign)
        limits = {a: campaign.allowed_um(a) for a in rig.axis_names}
        motion = model.predict_um(commands, fs)
        fit = signals.scale_into(commands, motion, limits)
        if fit < 1.0:
            if rec.kind == "mimo":
                raise ValueError(
                    f"{rec.key}: predicted motion leaves the allowed range "
                    f"(would need x{fit:.2f}); lower its amplitude_fraction"
                )
            factor = 0.98 * fit
            commands = {a: factor * c for a, c in commands.items()}
            motion = {a: factor * y for a, y in motion.items()}
        predicted = {a: (float(np.min(y)), float(np.max(y))) for a, y in motion.items()}

    clamp = CK3M_MAX_DAC - CK3M_CLAMP_MARGIN
    for axis, c in commands.items():
        if float(np.max(np.abs(c))) > clamp:
            raise ValueError(
                f"{rec.key}: {axis}'s command reaches {np.max(np.abs(c)):,.0f} "
                f"counts, past the CK3M's {CK3M_MAX_DAC:g} clamp"
            )
    tables = {a: signals.table(c) for a, c in commands.items()}
    rows = max(len(t) for t in tables.values())
    tables = {a: t + ["0"] * (rows - len(t)) for a, t in tables.items()}
    if rows > ex.PGEN_TABLE_ROWS:
        raise ValueError(
            f"{rec.key}: {rows:,} rows is more than one PGEN table holds "
            f"({ex.PGEN_TABLE_ROWS:,})"
        )
    info["peak_counts"] = {a: float(np.max(np.abs(c))) for a, c in commands.items()}

    return BuiltSignal(rec, tables, fs, info, arrays, predicted, factor)


def drive_config(
    campaign: CampaignConfig, path: Path, record: Path
) -> ExperimentConfig:
    """
    A drive config as the campaign runs it: its rig, under the run.
    """

    config = ExperimentConfig.from_json(path)
    return dataclasses.replace(config, rig=campaign.rig, out_dir=record)


def drive_seconds(campaign: CampaignConfig, path: Path) -> float:
    config = drive_config(campaign, path, campaign.out_dir)
    return sum(build_drive(config, axis).duration for axis in config.axes)


def check_signals(campaign: CampaignConfig) -> list[str]:
    """
    Every reason a signal or closed-loop record could not be driven, found
    by building each one.
    """

    problems: list[str] = []
    pgens = 1 + len(campaign.rig.extra_pgens)
    for segment in campaign.segments:
        if isinstance(segment, ClosedLoopSegment):
            for path in segment.drives:
                try:
                    config = drive_config(campaign, path, campaign.out_dir)
                    for axis in config.axes:
                        build_drive(config, axis)
                except (ValueError, KeyError) as exc:
                    problems.append(f"{segment.name}/{path.stem}: {exc}")
            continue
        if not isinstance(segment, SignalSegment):
            continue
        for group in segment.axis_groups(campaign.axes):
            if len(group) > pgens:
                problems.append(
                    f"{segment.name}: {'+'.join(group)} needs {len(group)} PGENs; "
                    f"the rig has {pgens}"
                )
        for rec in segment.signal_records(campaign.rig, campaign.axes):
            if len(rec.axes) > pgens:
                continue
            try:
                build_signal(campaign, rec)
            except (ValueError, FileNotFoundError) as exc:
                problems.append(
                    str(exc) if rec.key in str(exc) else f"{rec.key}: {exc}"
                )

    return list(dict.fromkeys(problems))


# --- Planning ----------------------------------------------------------------


@dataclass(frozen=True)
class Step:
    """
    One capture of the run: a multisine record, or one axis's reference band.
    """

    segment: Segment
    axis: str
    record: RecordSpec | None = None
    band: ExperimentConfig | None = None
    signal: SignalRecord | None = None
    drive: Path | None = None

    @property
    def key(self) -> str:
        if self.record is not None:
            return self.record.key
        if self.signal is not None:
            return self.signal.key
        if self.drive is not None:
            return f"{self.segment.name}/{self.drive.stem}"
        assert self.band is not None

        return f"{self.segment.name}/{self.band.name}/{self.axis}_multisine"

    @property
    def directory(self) -> str:
        if self.band is not None:
            return f"{self.segment.name}/{self.band.name}"

        return self.segment.name

    @property
    def stem(self) -> str:
        return self.key.rsplit("/", 1)[1]


def steps(campaign: CampaignConfig) -> list[Step]:
    """
    Every capture, in the order driven: segment by segment, axis by axis.
    """

    out: list[Step] = []
    for segment in campaign.segments:
        if isinstance(segment, MultisineSegment):
            out += [
                Step(segment, r.axis, record=r)
                for r in segment.records(campaign.rig, campaign.axes)
            ]
            continue
        if isinstance(segment, SignalSegment):
            out += [
                Step(segment, "+".join(r.axes), signal=r)
                for r in segment.signal_records(campaign.rig, campaign.axes)
            ]
            continue
        if isinstance(segment, ClosedLoopSegment):
            out += [Step(segment, "pid", drive=d) for d in segment.drives]
            continue
        for axis in campaign.axes:
            out += [Step(segment, axis, band=b) for b in campaign.reference_bands]

    return out


def step_seconds(campaign: CampaignConfig, step: Step, refs: References) -> float:
    if step.signal is not None:
        return build_signal(campaign, step.signal).duration
    if step.drive is not None:
        return drive_seconds(campaign, step.drive)
    if step.record is not None:
        assert isinstance(step.segment, MultisineSegment)
        rows = step.segment.table_rows(campaign.rig.drive_rate_hz)
        return rows / campaign.rig.drive_rate_hz
    assert step.band is not None

    return refs[step.band.name, step.axis].duration


References = dict[tuple[str, str], BuiltExcitation]


def build_references(campaign: CampaignConfig) -> References:
    """
    Each reference band on each axis: the same multisine every time it runs.
    """

    refs: References = {}
    for band in campaign.reference_bands:
        for axis in campaign.axes:
            refs[band.name, axis] = build_multisine(band, axis)

    return refs


def _offsets_note(campaign: CampaignConfig, segment: MultisineSegment) -> str:
    if not segment.offset_fractions:
        return ", ".join(f"{v:g}" for v in segment.offsets)
    level = max(segment.levels)
    rig = campaign.rig
    per_axis = "; ".join(
        f"{a} " + ", ".join(f"{v:g}" for v in segment.axis_offsets(rig, a, level))
        for a in campaign.axes
    )
    fractions = ", ".join(f"{f:g}" for f in segment.offset_fractions)
    return f"fractions {fractions} of the room (counts at level {level:g}: {per_axis})"


def plan_lines(
    campaign: CampaignConfig, refs: References, progress: Progress
) -> list[str]:
    lines: list[str] = []
    left = 0.0
    for segment in campaign.segments:
        mine = [s for s in steps(campaign) if s.segment is segment]
        todo = [s for s in mine if not _captured(progress, s)]
        seconds = sum(step_seconds(campaign, s, refs) for s in todo)
        left += seconds
        if isinstance(segment, MultisineSegment):
            what = (
                f"{segment.f_start:g}-{segment.f_end:,.0f} Hz, "
                f"{segment.line_freqs().size:,} lines; levels "
                f"{', '.join(f'{v:g}' for v in segment.levels)}; offsets "
                + _offsets_note(campaign, segment)
            )
        elif isinstance(segment, SignalSegment):
            groups = ", ".join("+".join(g) for g in segment.axis_groups(campaign.axes))
            what = f"{segment.kind} on {groups}"
            scaled = [
                build_signal(campaign, s.signal).scaled_by
                for s in mine
                if s.signal is not None
            ]
            if scaled and min(scaled) < 1.0:
                what += f"; scaled to fit the travel, down to x{min(scaled):.2f}"
        elif isinstance(segment, ClosedLoopSegment):
            what = "PID drives " + ", ".join(d.stem for d in segment.drives)
        else:
            what = "reference " + ", ".join(b.name for b in campaign.reference_bands)
        done = f", {len(mine) - len(todo)} done" if len(todo) < len(mine) else ""
        lines.append(
            f"{segment.name}: {len(todo)} captures, {seconds / 60:.1f} min "
            f"({what}{done})"
        )
    lines.append(f"Driving time left: {left / 60:.1f} min (plus table loads).")

    return lines


def _captured(progress: Progress, step: Step) -> bool:
    return progress.captured(step.directory, step.stem)


# --- Analysis ----------------------------------------------------------------


def region_compare(
    freqs: Array, ratio: Complex, keep: NDArray[np.bool_]
) -> list[tuple[float, float, int]]:
    """
    Per REGIONS: the median gain ratio, median phase difference (degrees)
    and how many lines, over the lines kept. NaN where none.
    """

    out: list[tuple[float, float, int]] = []
    for lo, hi in REGIONS:
        m = keep & (freqs >= lo) & (freqs < hi)
        if not m.any():
            out.append((float("nan"), float("nan"), 0))
            continue
        out.append(
            (
                float(np.median(np.abs(ratio[m]))),
                float(np.median(np.degrees(np.angle(ratio[m])))),
                int(m.sum()),
            )
        )

    return out


def binned(
    freqs: Array, response: Complex, centres: Array
) -> tuple[Complex, NDArray[np.int_]]:
    """
    A dense response averaged onto a sparser grid: each centre takes the
    mean of the lines nearer it (in log frequency) than its neighbours.
    """

    logc = np.log(centres)
    edges = np.concatenate(
        (
            [logc[0] - (logc[1] - logc[0]) / 2],
            (logc[1:] + logc[:-1]) / 2,
            [logc[-1] + (logc[-1] - logc[-2]) / 2],
        )
    )
    idx = np.searchsorted(edges, np.log(freqs)) - 1
    ok = (idx >= 0) & (idx < centres.size)
    total = np.zeros(centres.size, np.complex128)
    count = np.zeros(centres.size, np.int_)
    np.add.at(total, idx[ok], response[ok])
    np.add.at(count, idx[ok], 1)

    return np.where(count > 0, total / np.maximum(count, 1), np.nan), count


def analyse_record(
    campaign: CampaignConfig, segment: MultisineSegment, meta: dict[str, Any], h5: Path
) -> tuple[dict[str, Any], Path | None]:
    """
    A record's checks: the response at its lines into every axis (saved as
    <stem>_frf.npz), how much of it stands out of the noise, where the
    offset held each axis, and the driven response against the baseline's.
    """

    rig = campaign.rig
    axis = str(meta["axis"])
    with h5py.File(h5, "r") as f:
        present = [a for a in rig.axes if f"{a.encoder}.Value" in f]
    keys = tuple(f"{a.encoder}.Value" for a in present)
    dac, positions, fs = load_capture(str(h5), keys, f"{rig.command_source}.Value")
    with np.load(h5.with_name(f"{h5.stem}_lines.npz")) as data:
        lines = np.asarray(data["freqs"], np.float64)

    captured, missing = capture_gaps(str(h5))
    result: dict[str, Any] = {"samples": captured, "dropped": missing, "outputs": {}}
    n = int(round(segment.period * fs))
    lo = segment.settle_periods * n
    usable = min(segment.periods, len(dac) // n - segment.settle_periods)
    if usable < 2:
        result["error"] = "too short to analyse (stopped early?)"
        return result, None
    hi = lo + usable * n
    cutoff = drift_cutoff(segment.f_start)

    responses: dict[str, FRF] = {}
    for wiring, counts in zip(present, positions, strict=True):
        position = counts * rig.nm_per_count
        response = periodic_frf(
            dac, position, fs, n, lines, segment.settle_periods, usable, cutoff
        )
        responses[wiring.name] = response
        # One period's broadband SNR: the period-averaged motion against
        # what is left of each period after it.
        moving = high_passed(position, fs, cutoff)[lo:hi].reshape(usable, n)
        mean: Array = moving.mean(axis=0)
        noise = float(np.sum((moving - mean) ** 2) / ((usable - 1) * n))
        signal = float(np.mean(mean**2))
        rest = float(np.mean(position[: max(1, int(REST_S * fs))]))
        result["outputs"][wiring.name] = {
            "lines_seen": int(np.sum(response.snr_db >= SEEN_SNR_DB)),
            "lines": int(response.snr_db.size),
            "median_snr_db": float(np.median(response.snr_db)),
            "time_snr_db": float(10.0 * np.log10(signal / noise))
            if noise > 0
            else float("inf"),
            "held_um": (float(np.mean(position[lo:hi])) - rest) / 1000.0,
            "rms_um": float(np.std(moving)) / 1000.0,
            "pp_um": float(np.ptp(position[lo:hi])) / 1000.0,
        }

    npz = h5.with_name(f"{h5.stem}_frf.npz")
    save_responses(npz, responses)

    if campaign.baseline is not None and axis in responses:
        try:
            f_b, h_b, snr_b = load_baseline(campaign.baseline, axis)
        except FileNotFoundError:
            return result, npz
        r = responses[axis]
        h_r: Complex = (r.gain * np.exp(1j * np.radians(r.phase_deg))).astype(
            np.complex128
        )
        mean_r, count = binned(r.freqs, h_r, f_b)
        keep = (snr_b >= SEEN_SNR_DB) & (count > 0)
        ratio = np.where(keep, mean_r / np.where(keep, h_b, 1.0), np.nan)
        result["vs_baseline"] = [
            {"gain_ratio": g, "phase_deg": p, "lines": k}
            for g, p, k in region_compare(f_b, ratio, keep)
        ]

    return result, npz


def reference_response(record: Path, step: Step) -> tuple[Array, Complex, Array] | None:
    npz = record / step.directory / f"{step.axis}_multisine_frf.npz"
    if not npz.exists():
        return None
    with np.load(npz) as data:
        return (
            np.asarray(data["freqs"], np.float64),
            np.asarray(data[f"H_{step.axis}"], np.complex128),
            np.asarray(data[f"snr_db_{step.axis}"], np.float64),
        )


# --- Records -----------------------------------------------------------------


def _now() -> str:
    return datetime.now(UTC).isoformat(timespec="milliseconds")


def record_meta(
    campaign: CampaignConfig, segment: MultisineSegment, built: BuiltRecord
) -> dict[str, Any]:
    spec = built.spec
    rig = campaign.rig

    return {
        "segment": spec.segment,
        "kind": "multisine",
        "stem": spec.stem,
        "axis": spec.axis,
        "level": spec.level,
        "offset_counts": spec.offset,
        "realisation": spec.realisation + 1,
        "seed": spec.seed,
        "f_start": segment.f_start,
        "f_end": segment.f_end,
        "period_s": segment.period,
        "settle_periods": segment.settle_periods,
        "periods": segment.periods,
        "odd_group": segment.odd_group,
        "lines": int(built.freqs.size),
        "inverse_gain": segment.inverse_gain,
        "peak_counts": built.peak,
        "envelope_counts": built.envelope,
        "command_peak_counts": built.peak + abs(spec.offset),
        "drive_rate_hz": rig.drive_rate_hz,
        "capture_rate_hz": rig.sample_rate_hz,
        "duration_s": built.duration,
        "table_rows": len(built.table),
        "table_sha256": built.sha256,
    }


def reference_meta(
    campaign: CampaignConfig, step: Step, built: BuiltExcitation
) -> dict[str, Any]:
    assert step.band is not None
    spec = step.band.require_multisine()

    return {
        "segment": step.segment.name,
        "kind": "reference",
        "stem": step.stem,
        "band": step.band.name,
        "axis": step.axis,
        "f_start": spec.f_start,
        "f_end": spec.f_end,
        "period_s": spec.period,
        "settle_periods": spec.settle_periods,
        "periods": spec.periods,
        "lines": int(built.freqs.size),
        "peak_counts": built.waveform.peak,
        "drive_rate_hz": campaign.rig.drive_rate_hz,
        "capture_rate_hz": campaign.rig.sample_rate_hz,
        "duration_s": built.duration,
    }


def _set_aside_record(h5: Path) -> list[Path]:
    """
    Move a capture a stopped session left, with its metadata, lines and
    response, to <stem>.stopped-<n>.*: kept in the index, never written over.
    """

    moved = _set_aside(h5)
    out = [moved]
    for old, new in (
        (h5.with_suffix(".json"), moved.with_suffix(".json")),
        (
            h5.with_name(f"{h5.stem}_lines.npz"),
            moved.with_name(f"{moved.stem}_lines.npz"),
        ),
        (h5.with_name(f"{h5.stem}_frf.npz"), moved.with_name(f"{moved.stem}_frf.npz")),
    ):
        if old.exists():
            old.rename(new)
            out.append(new)

    return out


def _write_json(path: Path, data: dict[str, Any]) -> Path:
    path.write_text(json.dumps(data, indent=2))
    return path


def _read_json(path: Path) -> dict[str, Any]:
    return json.loads(path.read_text())


def all_meta(record: Path) -> list[dict[str, Any]]:
    """
    Every capture's metadata in the run, in the order driven.
    """

    metas: list[dict[str, Any]] = []
    for path in record.rglob("*.json"):
        if path.parent == record:
            continue
        data = _read_json(path)
        if "started" in data and "kind" in data:
            data.setdefault("file", str(path.with_suffix(".h5").relative_to(record)))
            metas.append(data)

    return sorted(metas, key=lambda m: str(m["started"]))


CSV_FIELDS: tuple[str, ...] = (
    "file",
    "segment",
    "kind",
    "axis",
    "axes",
    "band",
    "level",
    "offset_counts",
    "realisation",
    "seed",
    "f_start",
    "f_end",
    "period_s",
    "settle_periods",
    "periods",
    "odd_group",
    "lines",
    "inverse_gain",
    "peak_counts",
    "command_peak_counts",
    "drive_rate_hz",
    "capture_rate_hz",
    "duration_s",
    "started",
    "ended",
    "stopped",
    "dropped",
    "links_lost",
    "scaled_by",
)


def write_records_csv(record: Path) -> Path:
    """
    The dataset index: every capture, in time order, with what was played.
    """

    path = record / RECORDS_CSV
    with path.open("w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=CSV_FIELDS, extrasaction="ignore")
        writer.writeheader()
        for meta in all_meta(record):
            row = dict(meta)
            row["dropped"] = meta.get("analysis", {}).get("dropped", "")
            row["axes"] = meta.get("axes", meta.get("axis", ""))
            row["links_lost"] = "+".join(meta.get("links_lost", []))
            writer.writerow(row)

    return path


def links_lost(rig: RigSpec, h5: Path) -> list[str]:
    """
    The axes whose encoder link dropped anywhere in the capture.
    """

    names = {f"{a.encoder.split('.', 1)[0]}.CONN": a.name for a in rig.axes}
    return [names[n] for n in lost_links(h5, rig)]


def signal_meta(campaign: CampaignConfig, built: BuiltSignal) -> dict[str, Any]:
    rec = built.record
    rig = campaign.rig
    return {
        "segment": rec.segment,
        "kind": rec.kind,
        "stem": rec.stem,
        "axis": "+".join(rec.axes),
        "axes": "+".join(rec.axes),
        "level": rec.level,
        "realisation": rec.index + 1,
        "seed": rec.seed,
        **{k: v for k, v in built.info.items() if k != "kind"},
        "scaled_by": built.scaled_by,
        "predicted_um": {a: list(v) for a, v in built.predicted.items()},
        "allowed_um": {a: list(campaign.allowed_um(a)) for a in rig.axis_names}
        if rec.kind != "quiet"
        else {},
        "drive_rate_hz": rig.drive_rate_hz,
        "capture_rate_hz": rig.sample_rate_hz,
        "duration_s": built.duration,
        "table_rows": len(next(iter(built.tables.values()))),
        "table_sha256": {
            a: hashlib.sha256("\n".join(t).encode()).hexdigest()
            for a, t in built.tables.items()
        },
    }


def analyse_signal(
    campaign: CampaignConfig, segment: SignalSegment, meta: dict[str, Any], h5: Path
) -> tuple[dict[str, Any], Path | None]:
    """
    A signal record's checks: per axis its rest reading (counts, so records
    either side of an encoder reset can be put on one scale), how far it
    moved from rest against the prediction, its rms; for mimo, every
    output's response to every input at that input's lines (<stem>_frf.npz).
    """

    rig = campaign.rig
    pgens: dict[str, str] = dict(meta.get("pgens", {}))
    with h5py.File(h5, "r") as f:
        ts = np.asarray(f["PCAP.TS_START.Value"], np.float64)[1:]
        positions = {
            a.name: np.asarray(f[f"{a.encoder}.Value"], np.float64)[1:]
            for a in rig.axes
            if f"{a.encoder}.Value" in f
        }
        commands: dict[str, Array] = {}
        for axis, pgen in pgens.items():
            source = rig.command_source if pgen == rig.pgen_block else f"{pgen}.OUT"
            if f"{source}.Value" in f:
                commands[axis] = np.asarray(f[f"{source}.Value"], np.float64)[1:]
    fs = 1.0 / float(np.median(np.diff(ts)))
    captured, missing = capture_gaps(str(h5))
    result: dict[str, Any] = {"samples": captured, "dropped": missing, "outputs": {}}
    rest_n = max(1, int(REST_S * fs))
    um = rig.nm_per_count / 1000.0
    for axis, counts in positions.items():
        rest = float(np.mean(counts[:rest_n]))
        y = (counts - rest) * um
        result["outputs"][axis] = {
            "rest_counts": rest,
            "min_um": float(np.min(y)),
            "max_um": float(np.max(y)),
            "rms_um": float(np.std(y)),
        }
    if segment.kind != "mimo":
        return result, None

    n = int(round(segment.period * fs))
    usable = min(segment.periods, len(ts) // n - segment.settle_periods)
    if usable < 2:
        result["error"] = "too short to analyse (stopped early?)"
        return result, None
    with np.load(h5.with_name(f"{h5.stem}_signal.npz")) as data:
        lines = {a: np.asarray(data[f"freqs_{a}"], np.float64) for a in commands}
    cutoff = drift_cutoff(segment.f_start)
    arrays: dict[str, NDArray[Any]] = {}
    pairs: dict[str, Any] = {}
    for src, dac in commands.items():
        for out, counts in positions.items():
            r = periodic_frf(
                dac,
                counts * rig.nm_per_count,
                fs,
                n,
                lines[src],
                segment.settle_periods,
                usable,
                cutoff,
            )
            arrays[f"freqs_{src}"] = r.freqs
            arrays[f"H_{out}_from_{src}"] = r.gain * np.exp(
                1j * np.radians(r.phase_deg)
            )
            arrays[f"snr_db_{out}_from_{src}"] = r.snr_db
            pairs[f"{out}<-{src}"] = {
                "lines_seen": int(np.sum(r.snr_db >= SEEN_SNR_DB)),
                "lines": int(r.snr_db.size),
                "median_snr_db": float(np.median(r.snr_db)),
            }
    result["pairs"] = pairs
    npz = h5.with_name(f"{h5.stem}_frf.npz")
    np.savez(npz, **arrays)  # pyright: ignore[reportArgumentType]

    return result, npz


def _signal_line(meta: dict[str, Any]) -> str:
    outputs = meta.get("analysis", {}).get("outputs", {})
    parts: list[str] = []
    for axis in str(meta["axes"]).split("+"):
        out = outputs.get(axis)
        if out is None:
            continue
        pred = meta.get("predicted_um", {}).get(axis)
        part = f"{axis} {out['min_um']:+.0f}..{out['max_um']:+.0f} um"
        if pred:
            part += f" (predicted {pred[0]:+.0f}..{pred[1]:+.0f})"
        parts.append(part)
    pairs = meta.get("analysis", {}).get("pairs")
    if pairs:
        seen = [p["lines_seen"] / max(p["lines"], 1) for p in pairs.values()]
        parts.append(
            f"{len(pairs)} paths, {100 * min(seen):.0f}-{100 * max(seen):.0f}% "
            "of lines seen"
        )
    if meta.get("links_lost"):
        parts.append(f"encoder lost: {', '.join(meta['links_lost'])}")

    return "; ".join(parts) or "no analysis"


async def run_closed_loop(
    campaign: CampaignConfig,
    connection: Connection,
    record: Path,
    step: Step,
    stop: asyncio.Event | None,
    echo: Callable[[str], None],
    i: int,
    total: int,
) -> str:
    """
    One drive config through the PID, its run under the segment; returns
    why the campaign must halt ("" if it need not).
    """

    assert step.drive is not None
    folder = record / step.segment.name
    config = drive_config(campaign, step.drive, folder)
    seconds = drive_seconds(campaign, step.drive)
    echo(
        f"[{i}/{total}] {', '.join(config.axes)} {step.segment.name}: PID drive "
        f"{step.drive.stem}, driving {seconds:,.0f} s"
    )
    started = _now()
    written = await run_drive(config, panda=connection, stop=stop)
    h5s = [p for p in written if p.suffix == ".h5"]
    lost = sorted({a for h in h5s for a in links_lost(campaign.rig, h)})
    run = h5s[0].parent if h5s else folder
    meta = {
        "segment": step.segment.name,
        "kind": "closed_loop",
        "stem": step.drive.stem,
        "axis": "+".join(config.axes),
        "axes": "+".join(config.axes),
        "drive_config": str(step.drive),
        "file": str(h5s[0].relative_to(record)) if h5s else "",
        "run": str(run.relative_to(record)),
        "duration_s": seconds,
        "capture_rate_hz": campaign.rig.sample_rate_hz,
        "started": started,
        "ended": _now(),
        "stopped": stop is not None and stop.is_set(),
        "links_lost": lost,
    }
    _write_json(folder / f"{step.drive.stem}.json", meta)
    echo(f"  {step.drive.stem}: {run.relative_to(record)}/report.md")
    driven = sorted(set(lost) & set(config.axes))
    if driven:
        return f"{step.key}: {', '.join(driven)}'s encoder dropped under the PID"

    return ""


TRAVEL_FIELDS = ("file", "run", "search", "level", "commands", "held_um", "contact")


def write_travel_index(campaign: CampaignConfig, record: Path) -> Path:
    """
    Every level of every travel run named: a slow ramp out, a hold and
    back, with where each axis was held and whether it touched a stop.
    Searches set aside (*.zlost: an encoder froze) are left out.
    """

    path = record / "travel_index.csv"
    with path.open("w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=TRAVEL_FIELDS)
        writer.writeheader()
        for run in campaign.travel_runs:
            for meta_path in sorted(run.glob("*/*_l*.json")):
                if meta_path.parent.name.endswith(".zlost"):
                    continue
                meta = _read_json(meta_path)
                h5 = meta_path.with_suffix(".h5")
                writer.writerow(
                    {
                        "file": os.path.relpath(h5, record),
                        "run": run.name,
                        "search": meta_path.parent.name,
                        "level": meta_path.stem.rsplit("_l", 1)[1],
                        "commands": json.dumps(meta.get("commands", {})),
                        "held_um": json.dumps(meta.get("held_um", {})),
                        "contact": "+".join(meta.get("contact", [])),
                    }
                )

    return path


# --- Running -----------------------------------------------------------------


@dataclass(frozen=True)
class CampaignResult:
    record: Path | None
    written: tuple[Path, ...]
    checks: Checks
    plan: tuple[str, ...]
    stopped: bool = False


def check_unchanged(campaign: CampaignConfig, record: Path) -> None:
    """
    Refuse to resume a run whose campaign the config no longer describes
    (which axes are driven may change).
    """

    path = record / "campaign.json"
    if not path.exists():
        return
    saved = _read_json(path)

    def _strip(raw: dict[str, Any]) -> dict[str, Any]:
        campaign_raw = {k: v for k, v in raw["campaign"].items() if k != "axes"}
        return {**raw, "campaign": campaign_raw}

    if _strip(saved) != _strip(campaign.raw):
        raise ValueError(
            f"{path} does not match the config: the campaign has changed since "
            "this run; start a new one"
        )


def _record_line(meta: dict[str, Any]) -> str:
    analysis = meta.get("analysis", {})
    if "error" in analysis:
        return str(analysis["error"])
    out = analysis.get("outputs", {}).get(meta["axis"])
    if out is None:
        return "no analysis"
    line = (
        f"{out['lines_seen']:,}/{out['lines']:,} lines seen on {meta['axis']}, "
        f"median SNR {out['median_snr_db']:.0f} dB, one period "
        f"{out['time_snr_db']:.0f} dB"
    )
    if meta.get("offset_counts"):
        line += f", held {out['held_um']:+.1f} um"
    vs = analysis.get("vs_baseline")
    if vs:
        ratios = ", ".join(
            f"{lab} {v['gain_ratio']:.2f}"
            for lab, v in zip(REGION_LABELS, vs, strict=True)
            if v["lines"]
        )
        line += f"; gain vs baseline {ratios}"

    return line


async def run_campaign(
    campaign: CampaignConfig,
    *,
    dry_run: bool = False,
    resume: Path | None = None,
    panda: Connection | None = None,
    stop: asyncio.Event | None = None,
    read_ck3m: ReadCk3m = read_values,
    arm: ArmAxes | None = None,
    echo: Callable[[str], None] = _quiet,
) -> CampaignResult:
    """
    Check the rig, drive every segment on every axis, check each record as
    it lands, then write the dataset index and the report.

    'resume' carries on a run directory: completed captures are kept and
    skipped, one a stop cut short is set aside and driven again. A dry run
    checks the CK3M and the records' limits, and drives nothing. Setting
    'stop' ends the current capture early (kept, marked stopped, not counted
    as done) and drives nothing more.
    """

    progress = Progress.load(resume) if resume is not None else Progress()
    if resume is not None:
        if not (resume / PROGRESS).exists():
            raise FileNotFoundError(f"{resume} is not a campaign run (no {PROGRESS})")
        check_unchanged(campaign, resume)
    refs = build_references(campaign)
    plan = tuple(plan_lines(campaign, refs, progress))
    for line in plan:
        echo(line)

    checks = Checks((), tuple(check_records(campaign)))
    # --arm: close the driven axes' CK3M loops first, every check passing.
    if arm is not None and not dry_run:
        armed, refused = await arm(campaign.axes)
        for line in armed:
            echo(line)
        if refused:
            raise PreflightError(refused)
    if campaign.ck3m is not None:
        checks = checks + await check_ck3m(
            campaign.ck3m, campaign.axes, campaign.rig.drive_rate_hz, read_ck3m
        )
    else:
        checks = checks + Checks(("CK3M not checked: the campaign names no ck3m.",))
    for line in checks.lines:
        echo(line)

    if dry_run:
        if resume is not None:
            return CampaignResult(resume, (), checks, plan)
        record = new_run_dir(campaign.record_dir())
        written = [_write_json(record / "campaign.json", campaign.raw)]
        plan_path = record / "plan.md"
        plan_path.write_text(
            "\n".join(
                ["# Plan (dry run; nothing driven)", "", *[f"- {p}" for p in plan]]
                + ["", "## Checks", ""]
                + [f"- {c}" for c in checks.lines]
                + [f"- NOT READY: {p}" for p in checks.problems]
            )
            + "\n"
        )
        written.append(plan_path)
        return CampaignResult(record, tuple(written), checks, plan)

    if checks.problems:
        raise PreflightError(checks.problems)

    owns_panda = panda is None
    connection = panda if panda is not None else Panda(campaign.rig.panda_address)
    if owns_panda:
        await connection.__aenter__()  # type: ignore[attr-defined]
    written: list[Path] = []
    halted_by = ""
    try:
        panda_checks = await check_panda(connection, campaign.rig, campaign.axes)
        if panda_checks.problems:
            raise PreflightError(panda_checks.problems)
        checks = checks + panda_checks
        for line in panda_checks.lines:
            echo(line)

        record = resume if resume is not None else new_run_dir(campaign.record_dir())
        written.append(_write_json(record / "campaign.json", campaign.raw))
        progress = dataclasses.replace(
            progress,
            sessions=(
                *progress.sessions,
                {
                    "started": _now(),
                    "axes": list(campaign.axes),
                    "checks": list(checks.lines),
                },
            ),
        )
        progress.save(record)

        todo = [s for s in steps(campaign) if not _captured(progress, s)]
        for i, step in enumerate(todo, 1):
            if stop is not None and stop.is_set():
                break
            folder = record / step.directory
            folder.mkdir(parents=True, exist_ok=True)
            h5 = folder / f"{step.stem}.h5"
            if h5.exists():
                written += _set_aside_record(h5)

            if step.drive is not None:
                halted_by = await run_closed_loop(
                    campaign, connection, record, step, stop, echo, i, len(todo)
                )
                if halted_by or (stop is not None and stop.is_set()):
                    break
                progress = progress.with_capture(step.directory, step.stem)
                progress.save(record)
                continue

            if step.signal is not None:
                assert isinstance(step.segment, SignalSegment)
                built_signal = build_signal(campaign, step.signal)
                meta = signal_meta(campaign, built_signal)
                npz_in = folder / f"{step.stem}_signal.npz"
                np.savez(npz_in, **built_signal.arrays)  # pyright: ignore[reportArgumentType]
                written.append(npz_in)
                scaled = (
                    f", scaled x{built_signal.scaled_by:.2f}"
                    if built_signal.scaled_by < 1.0
                    else ""
                )
                echo(
                    f"[{i}/{len(todo)}] {step.axis} {step.segment.name}: "
                    f"{step.signal.kind} {step.stem}{scaled}, driving "
                    f"{meta['duration_s']:,.0f} s"
                )
                meta["started"] = _now()
                meta["pgens"] = await run_multi_capture(
                    connection, campaign.rig, built_signal.tables, str(h5)
                )
                meta["ended"] = _now()
                meta["stopped"] = False
                written.append(h5)
                meta["links_lost"] = links_lost(campaign.rig, h5)
                analysis, npz = analyse_signal(campaign, step.segment, meta, h5)
                meta["analysis"] = analysis
                if npz is not None:
                    written.append(npz)
                written.append(_write_json(folder / f"{step.stem}.json", meta))
                echo(f"  {step.stem}: {_signal_line(meta)}")
                lost_driven = sorted(set(meta["links_lost"]) & set(step.signal.axes))
                if lost_driven:
                    halted_by = (
                        f"{step.key}: {', '.join(lost_driven)}'s encoder dropped "
                        "while driven"
                    )
                    echo(f"STOPPED: {halted_by}")
                    break
                progress = progress.with_capture(step.directory, step.stem)
                progress.save(record)
                continue

            if step.record is not None:
                segment = step.segment
                assert isinstance(segment, MultisineSegment)
                built = build_record(campaign, segment, step.record)
                table, repeats = built.table, 1
                meta = record_meta(campaign, segment, built)
                lines = folder / f"{step.stem}_lines.npz"
                np.savez(
                    lines,
                    freqs=built.freqs,
                    amplitudes=built.amplitudes,
                    phases=built.phases,
                )
                written.append(lines)
                what = (
                    f"level {step.record.level:g}, offset {step.record.offset:g}, "
                    f"realisation {step.record.realisation + 1}"
                )
            else:
                assert step.band is not None
                ref = refs[step.band.name, step.axis]
                table, repeats = ref.table, ref.repeats
                meta = reference_meta(campaign, step, ref)
                what = f"reference {step.band.name}"
            echo(
                f"[{i}/{len(todo)}] {step.axis} {step.segment.name}: {what}, "
                f"driving {meta['duration_s']:,.0f} s"
            )
            meta["started"] = _now()
            await run_axis_capture(
                connection, campaign.rig, step.axis, table, repeats, str(h5), stop
            )
            meta["ended"] = _now()
            stopped = stop is not None and stop.is_set()
            meta["stopped"] = stopped
            written.append(h5)
            meta["links_lost"] = links_lost(campaign.rig, h5)

            meta_path = folder / f"{step.stem}.json"
            if step.record is not None:
                assert isinstance(step.segment, MultisineSegment)
                analysis, npz = analyse_record(campaign, step.segment, meta, h5)
                meta["analysis"] = analysis
                if npz is not None:
                    written.append(npz)
            else:
                assert step.band is not None
                ref = refs[step.band.name, step.axis]
                _section, files = analyse_recon_capture(step.band, folder, ref, h5)
                written += files
            written.append(_write_json(meta_path, meta))
            if step.record is not None:
                echo(f"  {step.stem}: {_record_line(meta)}")
            if meta["links_lost"]:
                echo(f"  encoder lost: {', '.join(meta['links_lost'])}")
            if step.axis in meta["links_lost"]:
                halted_by = f"{step.key}: {step.axis}'s encoder dropped while driven"
                echo(f"STOPPED: {halted_by}")
                break
            if stopped:
                echo(f"{step.key}: stopped early; kept, not counted as done")
                break
            progress = progress.with_capture(step.directory, step.stem)
            progress.save(record)
    finally:
        if owns_panda:
            await connection.__aexit__(None, None, None)  # type: ignore[attr-defined]

    stopped = bool(halted_by) or (stop is not None and stop.is_set())
    written.append(write_records_csv(record))
    if campaign.travel_runs:
        written.append(write_travel_index(campaign, record))
    written.append(campaign_report(campaign, record, progress, stopped, halted_by))
    if halted_by:
        raise EncoderLostError(f"{halted_by}; report: {record / 'report.md'}")

    return CampaignResult(record, tuple(written), checks, plan, stopped)


# --- Report ------------------------------------------------------------------


def _fmt_regions(values: list[dict[str, Any]]) -> list[float]:
    return [float(v["gain_ratio"]) if v["lines"] else float("nan") for v in values]


def segment_section(
    campaign: CampaignConfig, segment: MultisineSegment, metas: list[dict[str, Any]]
) -> dict[str, Any]:
    mine = [m for m in metas if m["segment"] == segment.name]
    notes = [
        f"- {segment.f_start:g}-{segment.f_end:,.0f} Hz, "
        + (
            f"random-odd lines (one in {segment.odd_group} odd bins left out)"
            if segment.odd_group > 1
            else "every bin"
        )
        + f" of a {segment.period:g} s period ({segment.line_freqs().size:,} lines), "
        f"{segment.settle_periods} settle + {segment.periods} measured + 1 fade "
        "periods per record, a new random phase realisation per record.",
        "- Line amplitudes: "
        + (
            f"the baseline's gain to the power -{segment.inverse_gain:g}, at most "
            f"{segment.max_boost_db:g} dB apart"
            if segment.inverse_gain
            else "flat"
        )
        + (
            f", with {segment.pre_emphasis_db_oct:g} dB/octave above "
            f"{segment.pre_emphasis_pivot:g} Hz"
            if segment.pre_emphasis_db_oct
            else ""
        )
        + ".",
        "- Per record: lines seen at >= 20 dB on the driven axis, their median "
        "SNR, one period's broadband SNR (the period-averaged motion against "
        "each period's difference from it: what a model fitted to one period "
        "sees), its rms motion and where the offset held it, and the driven "
        "response averaged onto the baseline's lines, over the baseline's.",
    ]
    rows: list[list[float]] = []
    labels: list[str] = []
    for meta in mine:
        analysis = meta.get("analysis", {})
        out = analysis.get("outputs", {}).get(meta["axis"])
        stop = " (stopped)" if meta.get("stopped") else ""
        if out is None:
            notes.append(
                f"- {meta['stem']}{stop}: {analysis.get('error', 'no analysis')}"
            )
            continue
        labels.append(meta["stem"] + stop)
        vs = _fmt_regions(analysis.get("vs_baseline", [])) or [float("nan")] * 4
        rows.append(
            [
                meta["command_peak_counts"],
                100.0 * out["lines_seen"] / max(out["lines"], 1),
                out["median_snr_db"],
                out["time_snr_db"],
                out["rms_um"],
                out["held_um"],
                *vs,
            ]
        )
    section: dict[str, Any] = {"title": f"Segment {segment.name}", "notes": notes}
    if rows:
        section["table"] = render_table(
            labels,
            [
                "peak cmd",
                "% seen",
                "SNR med",
                "1-period SNR",
                "rms um",
                "held um",
                *(f"gain {lab}" for lab in REGION_LABELS),
            ],
            rows,
            corner_label="record",
            value_fmt="{:.3g}",
            min_col_width=7,
        )

    return section


def drift_section(campaign: CampaignConfig, record: Path) -> dict[str, Any] | None:
    """
    How each reference band moved on each axis since its first capture.
    """

    ref_steps = [s for s in steps(campaign) if s.band is not None]
    if not ref_steps:
        return None
    notes = [
        "- Each reference capture's response on the driven axis against the "
        "first one's: median gain ratio and phase (degrees) per region, over "
        "the lines both saw at >= 20 dB, and the line that moved most.",
    ]
    tables: list[tuple[str, list[str]]] = []
    for band in campaign.reference_bands:
        for axis in campaign.axes:
            mine = [s for s in ref_steps if s.band is band and s.axis == axis]
            found = [(s, reference_response(record, s)) for s in mine]
            found = [(s, r) for s, r in found if r is not None]
            if len(found) < 2:
                continue
            (_s0, (f0, h0, snr0)) = found[0]
            labels: list[str] = []
            rows: list[list[float]] = []
            for s, (f, h, snr) in found[1:]:
                if f.size != f0.size or not np.allclose(f, f0):
                    continue
                keep = (snr >= SEEN_SNR_DB) & (snr0 >= SEEN_SNR_DB)
                ratio = h / np.where(h0 != 0, h0, 1.0)
                regions = region_compare(f, ratio, keep)
                rows.append([v for g, p, _k in regions for v in (g, p)])
                labels.append(f"{s.segment.name} / {found[0][0].segment.name}")
                if keep.any():
                    i = int(
                        np.argmax(np.where(keep, np.abs(np.log(np.abs(ratio))), -1.0))
                    )
                    notes.append(
                        f"- {band.name}, {axis}, {s.segment.name}: most moved at "
                        f"{f[i]:,.0f} Hz, gain x{abs(ratio[i]):.3f}, phase "
                        f"{np.degrees(np.angle(ratio[i])):+.1f} deg."
                    )
            if rows:
                cols = [f"{lab} {q}" for lab in REGION_LABELS for q in ("gain", "deg")]
                tables.append(
                    (
                        f"{band.name}, {axis} driven",
                        render_table(
                            labels,
                            cols,
                            rows,
                            corner_label="reference",
                            value_fmt="{:.3g}",
                            min_col_width=6,
                        ),
                    )
                )
    if not tables:
        notes.append("- Fewer than two captures of any reference yet.")

    return {"title": "Drift between references", "notes": notes, "tables": tables}


def signal_section(
    campaign: CampaignConfig, segment: SignalSegment, metas: list[dict[str, Any]]
) -> dict[str, Any]:
    mine = [m for m in metas if m["segment"] == segment.name]
    describe = {
        "mimo": f"{segment.f_start:g}-{segment.f_end:,.0f} Hz multisines on every "
        "axis of a group at once, each axis its own lines",
        "noise": "band-limited Gaussian noise, bands "
        + ", ".join(
            f"{lo:g}-{hi:,.0f} Hz ({sl:+g} dB/oct)" for lo, hi, sl in segment.bands
        ),
        "moves": f"{segment.count} point-to-point moves per record "
        f"({', '.join(segment.profiles)}) within {segment.target_fraction:g} of "
        "safe_offset",
        "sweep": f"a {segment.sweep_period_s:g} s sine through "
        f"{segment.sweep_fraction:g} of safe_offset, {segment.cycles} cycles, "
        "band noise riding on it",
        "quiet": "no command: the noise floor with the amplifiers on",
    }[segment.kind]
    notes = [
        f"- {describe}.",
        "- Per driven axis: the range it moved from rest (measured, then as "
        "predicted through the baseline before driving), its rms, and the factor "
        "the record was scaled by to keep the prediction inside the allowed range.",
    ]
    labels: list[str] = []
    rows: list[list[float]] = []
    pair_labels: list[str] = []
    pair_rows: list[list[float]] = []
    pair_names: list[str] = []
    for meta in mine:
        analysis = meta.get("analysis", {})
        outputs = analysis.get("outputs", {})
        driven = str(meta["axes"]).split("+")
        if meta.get("links_lost"):
            notes.append(
                f"- {meta['stem']}: encoder lost on {', '.join(meta['links_lost'])}"
            )
        shown = campaign.axes if segment.kind == "quiet" else driven
        for axis in shown:
            out = outputs.get(axis)
            if out is None:
                continue
            pred = meta.get("predicted_um", {}).get(axis, [float("nan")] * 2)
            labels.append(f"{meta['stem']} {axis}")
            rows.append(
                [
                    out["min_um"],
                    out["max_um"],
                    pred[0],
                    pred[1],
                    out["rms_um"],
                    float(meta.get("scaled_by", 1.0)),
                ]
            )
        pairs = analysis.get("pairs")
        if pairs:
            pair_names = sorted(pairs)
            pair_labels.append(meta["stem"])
            pair_rows.append(
                [
                    100.0 * pairs[k]["lines_seen"] / max(pairs[k]["lines"], 1)
                    for k in pair_names
                ]
            )
    section: dict[str, Any] = {
        "title": f"Segment {segment.name} ({segment.kind})",
        "notes": notes,
    }
    tables: list[tuple[str, list[str]]] = []
    if rows:
        tables.append(
            (
                "motion, um from rest",
                render_table(
                    labels,
                    ["min", "max", "pred min", "pred max", "rms", "scale"],
                    rows,
                    corner_label="record",
                    value_fmt="{:.4g}",
                    min_col_width=7,
                ),
            )
        )
    if pair_rows:
        tables.append(
            (
                "% of each input's lines seen at >= 20 dB, per output<-input",
                render_table(
                    pair_labels,
                    pair_names,
                    pair_rows,
                    corner_label="record",
                    value_fmt="{:.3g}",
                    min_col_width=6,
                ),
            )
        )
    if tables:
        section["tables"] = tables

    return section


def closed_loop_section(
    segment: ClosedLoopSegment, metas: list[dict[str, Any]]
) -> dict[str, Any]:
    notes = [
        "- Trajectories through the PandA PID; each run's own report has the "
        "following error."
    ]
    for meta in (m for m in metas if m["segment"] == segment.name):
        lost = (
            f"; encoder lost: {', '.join(meta['links_lost'])}"
            if meta.get("links_lost")
            else ""
        )
        stop = " (stopped)" if meta.get("stopped") else ""
        notes.append(f"- {meta['stem']}{stop}: {meta['run']}/report.md{lost}")

    return {"title": f"Segment {segment.name} (closed loop)", "notes": notes}


def campaign_report(
    campaign: CampaignConfig,
    record: Path,
    progress: Progress,
    stopped: bool,
    halted_by: str = "",
) -> Path:
    metas = all_meta(record)
    rig = campaign.rig
    total = len(steps(campaign))
    done = sum(1 for s in steps(campaign) if _captured(progress, s))
    seconds = sum(float(m.get("duration_s", 0.0)) for m in metas)
    header = [
        f"Rig: {rig.name} at {rig.panda_address}",
        f"Command rate: {rig.drive_rate_hz:g} Hz (PGEN); capture rate: "
        f"{rig.sample_rate_hz:g} Hz",
        f"Axes: {', '.join(campaign.axes)}",
        f"Baseline: {campaign.baseline}" if campaign.baseline else "Baseline: none",
        "Segments: " + ", ".join(s.name for s in campaign.segments),
        f"Seed offset: {campaign.raw.get('campaign', {}).get('seed_offset', 0)}",
        f"Captures complete: {done}/{total}" + (" (stopped early)" if stopped else ""),
        f"Recorded: {seconds / 60:.1f} min, indexed in {RECORDS_CSV}",
        f"Written: {datetime.now(UTC).isoformat(timespec='seconds')}",
    ]
    if halted_by:
        header.insert(0, f"STOPPED: {halted_by}")
    lost = [m for m in metas if m.get("links_lost")]
    if lost:
        header.append(
            "Encoder lost in: "
            + ", ".join(
                f"{m['segment']}/{m['stem']} ({'+'.join(m['links_lost'])})"
                for m in lost
            )
        )
    sections: list[dict[str, Any]] = []
    session_notes: list[str] = []
    for session in progress.sessions:
        session_notes.append(
            f"- Session {session['started']} ({', '.join(session['axes'])}):"
        )
        session_notes += [f"  - {c}" for c in session.get("checks", [])]
    if session_notes:
        sections.append({"title": "Checks before driving", "notes": session_notes})
    for segment in campaign.segments:
        if isinstance(segment, MultisineSegment):
            sections.append(segment_section(campaign, segment, metas))
        elif isinstance(segment, SignalSegment):
            sections.append(signal_section(campaign, segment, metas))
        elif isinstance(segment, ClosedLoopSegment):
            sections.append(closed_loop_section(segment, metas))
    drift = drift_section(campaign, record)
    if drift is not None:
        sections.append(drift)

    return Path(
        write_report(f"Campaign {campaign.name}", header, sections, str(record))
    )


def reanalyse_campaign(campaign: CampaignConfig, record: Path) -> list[Path]:
    """
    Check every record again from its capture, and rewrite the index and
    the report. No hardware.
    """

    if not (record / PROGRESS).exists():
        raise FileNotFoundError(f"{record} is not a campaign run (no {PROGRESS})")
    segments = {s.name: s for s in campaign.segments}
    written: list[Path] = []
    for meta_path in sorted(record.rglob("*.json")):
        if meta_path.parent == record:
            continue
        meta = _read_json(meta_path)
        h5 = meta_path.with_suffix(".h5")
        segment = segments.get(str(meta.get("segment")))
        if isinstance(segment, SignalSegment) and h5.exists():
            meta["links_lost"] = links_lost(campaign.rig, h5)
            analysis, npz = analyse_signal(campaign, segment, meta, h5)
            meta["analysis"] = analysis
            written.append(_write_json(meta_path, meta))
            if npz is not None:
                written.append(npz)
            continue
        if meta.get("kind") != "multisine" or not h5.exists():
            continue
        if not isinstance(segment, MultisineSegment):
            continue
        analysis, npz = analyse_record(campaign, segment, meta, h5)
        meta["analysis"] = analysis
        written.append(_write_json(meta_path, meta))
        if npz is not None:
            written.append(npz)
    written.append(write_records_csv(record))
    if campaign.travel_runs:
        written.append(write_travel_index(campaign, record))
    written.append(
        campaign_report(campaign, record, Progress.load(record), stopped=False)
    )

    return written


def find_run(campaign: CampaignConfig, run: Path) -> Path:
    return latest_run_dir(campaign.record_dir()) if str(run) == "latest" else run
