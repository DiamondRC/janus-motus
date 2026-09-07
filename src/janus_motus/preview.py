"""
Build and record excitations from a config, without touching hardware.
"""

from __future__ import annotations

import json
from dataclasses import dataclass
from datetime import UTC, datetime
from pathlib import Path
from typing import Any

import numpy as np

from janus_motus import excitation as ex
from janus_motus import plotting
from janus_motus.config import ExperimentConfig


@dataclass(frozen=True)
class BuiltExcitation:
    """
    A ready-to-drive excitation plus the metadata for its record.
    """

    kind: str
    axis: str
    waveform: ex.ScaledWaveform
    freqs: np.ndarray  # excited lines (empty for a chirp)
    table: list[str]
    sample_rate: float
    duration: float


def build_chirp(config: ExperimentConfig, axis: str) -> BuiltExcitation:
    fs = config.rig.sample_rate_hz
    spec = config.chirp
    wiring = config.rig.axis(axis)
    shape = ex.log_chirp(fs, spec.duration, spec.f_start, spec.f_end)
    scaled = ex.scale_to_envelope(
        shape, wiring.safe_amplitude, spec.amplitude_fraction
    )

    return BuiltExcitation(
        kind="Chirp",
        axis=axis,
        waveform=scaled,
        freqs=np.empty(0),
        table=ex.to_pgen_table(scaled),
        sample_rate=fs,
        duration=spec.duration,
    )


def build_multisine(config: ExperimentConfig, axis: str) -> BuiltExcitation:
    fs = config.rig.sample_rate_hz
    spec = config.multisine
    wiring = config.rig.axis(axis)
    freqs = ex.log_spaced_lines(
        spec.f_start, spec.f_end, spec.lines, 1.0 / spec.period
    )
    phases = ex.optimise_phases(fs, spec.period, freqs)
    amplitudes = ex.pre_emphasis(
        freqs, spec.pre_emphasis_db_oct, spec.pre_emphasis_pivot
    )
    shape = ex.multisine(
        fs, spec.period, freqs, phases=phases, amplitudes=amplitudes
    )
    scaled = ex.scale_to_envelope(
        shape, wiring.safe_amplitude, spec.amplitude_fraction
    )

    return BuiltExcitation(
        kind="Multisine",
        axis=axis,
        waveform=scaled,
        freqs=freqs,
        table=ex.to_pgen_table(scaled),
        sample_rate=fs,
        duration=spec.period * spec.periods,
    )


def _summary(built: BuiltExcitation) -> dict[str, Any]:
    return {
        "kind": built.kind,
        "axis": built.axis,
        "sample_rate_hz": built.sample_rate,
        "table_length": len(built.table),
        "duration_s": built.duration,
        "peak_counts": built.waveform.peak,
        "envelope_counts": built.waveform.envelope,
        "headroom_fraction": built.waveform.headroom_fraction,
        "crest_factor": built.waveform.crest_factor,
        "num_lines": int(built.freqs.size),
    }


def write_preview(config: ExperimentConfig) -> list[Path]:
    """
    Build every axis's excitations and write the record directory.

    Returns the paths written (manifest, preview SVGs, waveform arrays).
    Does not connect to the PandA.
    """

    record = config.record_dir()
    record.mkdir(parents=True, exist_ok=True)
    written: list[Path] = []
    manifest: dict[str, Any] = {
        "experiment": config.name,
        "rig": config.rig.name,
        "panda_address": config.rig.panda_address,
        "created": datetime.now(UTC).isoformat(timespec="seconds"),
        "axes": {},
    }

    for axis in config.axes:
        entries: dict[str, Any] = {}

        for built in (build_chirp(config, axis), build_multisine(config, axis)):
            stem = f"{axis}_{built.kind}"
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
            entries[built.kind] = _summary(built)

        manifest["axes"][axis] = entries

    manifest_path = record / "manifest.json"
    manifest_path.write_text(json.dumps(manifest, indent=2))
    written.append(manifest_path)

    return written
