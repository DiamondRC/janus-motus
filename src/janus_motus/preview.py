"""
Build and record excitations from a config, without touching hardware.
"""

from __future__ import annotations

import dataclasses
import functools
import json
from dataclasses import dataclass
from datetime import UTC, datetime
from pathlib import Path
from typing import Any

import numpy as np

from janus_motus import excitation as ex
from janus_motus import plotting
from janus_motus import trajectory as tr
from janus_motus.config import ExperimentConfig, MultisineSpec
from janus_motus.rig import RigSpec

# Crest-optimisation steps for each phase set's random start: the best of
# them is kept, and the worst set's crest factor sets every set's scale.
PHASE_SET_ITERATIONS = 150

# Fade at each end of a chirp: half a cycle at its 5 Hz start.
CHIRP_FADE_S = 0.1


@dataclass(frozen=True)
class BuiltExcitation:
    """
    A ready-to-drive excitation plus the metadata for its record.

    'waveform' is the scaled shape (one period of a multisine); 'table' is
    what PGEN is loaded with, fades and final zero included, and it plays it
    'repeats' times. A multisine too long for one table is one period
    instead, repeated (see build_multisine).
    """

    kind: str
    axis: str
    waveform: ex.ScaledWaveform
    freqs: np.ndarray  # excited lines (empty for a chirp)
    line_amplitudes: np.ndarray  # peak counts per line (empty for a chirp)
    table: list[str]
    sample_rate: float
    duration: float
    repeats: int = 1
    # Which of a multisine's independent phase sets this is (0-based).
    phase_set: int = 0
    phase_sets: int = 1

    @property
    def stem(self) -> str:
        """
        The name its files go under: x_multisine, or x_multisine_p3 for the
        third of several phase sets.
        """

        stem = f"{self.axis}_{self.kind}"

        return stem if self.phase_sets == 1 else f"{stem}_p{self.phase_set + 1}"


def build_chirp(config: ExperimentConfig, axis: str) -> BuiltExcitation:
    # Built at the rate PGEN steps, not the capture rate: a table built at
    # 20 kHz and played at 10 kHz comes out an octave low and twice as long.
    fs = config.rig.drive_rate_hz
    spec = config.require_chirp()
    wiring = config.rig.axis(axis)
    shape = ex.log_chirp(fs, spec.duration, spec.f_start, spec.f_end)
    scaled = ex.scale_to_envelope(shape, wiring.safe_amplitude, spec.amplitude_fraction)
    played = ex.tapered(scaled.samples, int(round(CHIRP_FADE_S * fs)))

    return BuiltExcitation(
        kind="chirp",
        axis=axis,
        waveform=scaled,
        freqs=np.empty(0),
        line_amplitudes=np.empty(0),
        table=ex.to_pgen_table(dataclasses.replace(scaled, samples=played)),
        sample_rate=fs,
        duration=len(played) / fs,
    )


def build_multisine(config: ExperimentConfig, axis: str) -> BuiltExcitation:
    """
    The multisine, or the first of its phase sets.
    """

    return build_multisines(config, axis)[0]


@functools.lru_cache(maxsize=32)
def phase_set_shapes(fs: float, spec: MultisineSpec) -> tuple[np.ndarray, ...]:
    """
    Each phase set's unscaled period. Slow for many sets (each a crest
    optimisation), and the same for every axis, so built once per band.
    Read-only, as they are shared.
    """

    freqs = spec.line_freqs()
    amplitudes = ex.pre_emphasis(
        freqs, spec.pre_emphasis_db_oct, spec.pre_emphasis_pivot
    )
    shapes: list[np.ndarray] = []
    for m in range(spec.phase_sets):
        if spec.phase_sets == 1:
            phases = ex.optimise_phases(fs, spec.period, freqs)
        else:
            start = ex.random_phases(freqs.size, spec.phase_seed + m)
            phases = ex.optimise_phases(
                fs, spec.period, freqs, PHASE_SET_ITERATIONS, start, keep_best=True
            )
        shape = ex.multisine(
            fs, spec.period, freqs, phases=phases, amplitudes=amplitudes
        )
        shape.flags.writeable = False
        shapes.append(shape)

    return tuple(shapes)


def build_multisines(config: ExperimentConfig, axis: str) -> list[BuiltExcitation]:
    """
    Each phase set of the multisine. One set has the swept-sine phases;
    several have independent random starts (from phase_seed), each then
    crest-optimised, and all share one scale, so every set carries exactly
    the same line amplitudes and differs only in phase.
    """

    fs = config.rig.drive_rate_hz
    spec = config.require_multisine()
    freqs = spec.line_freqs()
    envelope = config.rig.multisine_envelope(
        axis, float(freqs[0]), spec.envelope_counts
    )
    amplitudes = ex.pre_emphasis(
        freqs, spec.pre_emphasis_db_oct, spec.pre_emphasis_pivot
    )
    shapes = phase_set_shapes(fs, spec)
    peak = max(float(np.max(np.abs(shape))) for shape in shapes)

    built: list[BuiltExcitation] = []
    for m, shape in enumerate(shapes):
        # The set with the highest peak sits at the asked-for fraction; the
        # others a touch under it, at the same line amplitudes.
        own = float(np.max(np.abs(shape)))
        scaled = ex.scale_to_envelope(
            shape, envelope, spec.amplitude_fraction * own / peak
        )
        played = ex.periodic_record(scaled.samples, spec.settle_periods, spec.periods)
        repeats = 1
        if len(played) > ex.PGEN_TABLE_ROWS:
            # Too long for one table: one period, repeated by PGEN. It cannot
            # fade in, so it starts where it crosses zero most quietly.
            played = ex.from_quietest_crossing(scaled.samples)
            repeats = spec.settle_periods + spec.periods
        built.append(
            BuiltExcitation(
                kind="multisine",
                axis=axis,
                waveform=scaled,
                freqs=freqs,
                line_amplitudes=amplitudes * (scaled.peak / own),
                table=ex.to_pgen_table(dataclasses.replace(scaled, samples=played)),
                sample_rate=fs,
                duration=repeats * len(played) / fs,
                repeats=repeats,
                phase_set=m,
                phase_sets=spec.phase_sets,
            )
        )

    return built


def recon_excitations(config: ExperimentConfig, axis: str) -> list[BuiltExcitation]:
    """
    What recon plays on one axis, in order: the chirp if the config has one
    (it is optional: a quick look, not the measurement), then the multisine.
    """

    return [b for group in recon_groups(config, axis) for b in group]


def recon_groups(config: ExperimentConfig, axis: str) -> list[list[BuiltExcitation]]:
    """
    recon_excitations grouped as they are analysed: the chirp on its own,
    then every phase set of the multisine together.
    """

    chirp = [[build_chirp(config, axis)]] if config.chirp is not None else []

    return [*chirp, build_multisines(config, axis)]


def _summary(built: BuiltExcitation) -> dict[str, Any]:
    return {
        "kind": built.kind,
        "axis": built.axis,
        "sample_rate_hz": built.sample_rate,
        "table_length": len(built.table),
        "repeats": built.repeats,
        "phase_set": built.phase_set + 1,
        "phase_sets": built.phase_sets,
        "duration_s": built.duration,
        "peak_counts": built.waveform.peak,
        "envelope_counts": built.waveform.envelope,
        "headroom_fraction": built.waveform.headroom_fraction,
        "crest_factor": built.waveform.crest_factor,
        "num_lines": int(built.freqs.size),
        "line_counts_min": (
            float(built.line_amplitudes.min()) if built.line_amplitudes.size else 0.0
        ),
        "line_counts_max": (
            float(built.line_amplitudes.max()) if built.line_amplitudes.size else 0.0
        ),
    }


def write_preview(config: ExperimentConfig, record: Path | None = None) -> list[Path]:
    """
    Build every axis's excitations and write the record directory.

    Returns the paths written (manifest, preview SVGs, waveform arrays).
    Does not connect to the PandA.
    """

    if record is None:
        for axis in config.axes:  # refuse before creating the run directory
            recon_excitations(config, axis)
        record = config.new_run_dir()
    written: list[Path] = []
    manifest: dict[str, Any] = {
        "experiment": config.name,
        "rig": config.rig.name,
        "panda_address": config.rig.panda_address,
        "drive_rate_hz": config.rig.drive_rate_hz,
        "capture_rate_hz": config.rig.sample_rate_hz,
        "created": datetime.now(UTC).isoformat(timespec="seconds"),
        "axes": {},
    }

    for axis in config.axes:
        entries: dict[str, Any] = {}

        for built in recon_excitations(config, axis):
            stem = built.stem
            svg = record / f"{stem}_preview.svg"
            plotting.save_excitation_preview(
                str(svg),
                built.waveform.samples,
                built.sample_rate,
                built.freqs,
                built.waveform.peak,
                built.waveform.envelope,
                built.waveform.crest_factor,
                f"{config.name} {axis} {built.kind}",
            )
            npy = record / f"{stem}_waveform.npy"
            np.save(npy, built.waveform.samples)
            written.extend([svg, npy])
            entries[stem.removeprefix(f"{axis}_")] = _summary(built)

        manifest["axes"][axis] = entries

    manifest_path = record / "manifest.json"
    manifest_path.write_text(json.dumps(manifest, indent=2))
    written.append(manifest_path)

    return written


def build_drive(config: ExperimentConfig, axis: str) -> tr.BuiltTrajectory:
    """
    Build one axis's setpoint trajectory at the rate PGEN will play it.
    """

    return tr.build_trajectory(
        config.require_trajectory(),
        axis,
        config.rig.pgen_rate_hz,
        config.rig.axis(axis).travel_limit(),
        config.rig.setpoint_counts(),
    )


def _drive_summary(built: tr.BuiltTrajectory, rig: RigSpec) -> dict[str, Any]:
    nm = rig.require_pid().nm_per_setpoint

    return {
        "axis": built.axis,
        "setpoint_rate_hz": built.sample_rate,
        "table_length": len(built.table),
        "duration_s": built.duration,
        "peak_setpoint_units": built.peak,
        "peak_nm": built.peak * nm,
        "peak_encoder_counts": built.peak * rig.setpoint_counts(),
        "peak_velocity_nm_s": built.peak_velocity * nm,
    }


def write_drive_preview(
    config: ExperimentConfig, record: Path | None = None
) -> list[Path]:
    """
    Build every axis's trajectory and write the record directory.

    Returns the paths written (manifest, preview SVGs, setpoint arrays).
    Does not connect to the PandA.
    """

    if record is None:
        for axis in config.axes:  # refuse before creating the run directory
            build_drive(config, axis)
        record = config.new_run_dir()
    written: list[Path] = []
    pid = config.rig.require_pid()
    manifest: dict[str, Any] = {
        "experiment": config.name,
        "mode": "drive",
        "rig": config.rig.name,
        "panda_address": config.rig.panda_address,
        "created": datetime.now(UTC).isoformat(timespec="seconds"),
        "pid": {
            "block": pid.block,
            "rate_hz": pid.rate_hz,
            "setpoint_source": pid.setpoint_source,
            "feedback_source": pid.feedback_source,
            "gains": pid.all_gains(),
        },
        "capture_rate_hz": config.rig.sample_rate_hz,
        "pm_per_count": config.rig.pm_per_count,
        "setpoint_pm": pid.setpoint_pm,
        "axes": {},
    }

    for axis in config.axes:
        built = build_drive(config, axis)
        stem = f"{axis}_trajectory"
        svg = record / f"{stem}_preview.svg"
        plotting.save_trajectory_preview(
            str(svg),
            built.setpoint * config.rig.require_pid().nm_per_setpoint,
            built.sample_rate,
            config.rig.axis(axis).travel_limit() * config.rig.nm_per_count,
            f"{config.name} {axis} trajectory",
        )
        npy = record / f"{stem}.npy"
        np.save(npy, built.setpoint)
        written.extend([svg, npy])
        manifest["axes"][axis] = _drive_summary(built, config.rig)

    manifest_path = record / "manifest.json"
    manifest_path.write_text(json.dumps(manifest, indent=2))
    written.append(manifest_path)

    return written
