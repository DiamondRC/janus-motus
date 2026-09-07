"""
Recon orchestration: drive each axis open-loop, capture, estimate the FRF.

Builds the stage excitations, routes PGEN into each axis DAC and captures
with the PandA PCAP block, then estimates the DAC-to-position frequency
response and finally reports the output.
"""

from __future__ import annotations

from datetime import UTC, datetime
from pathlib import Path
from typing import Any

from janus_motus import excitation as ex
from janus_motus import plotting
from janus_motus.config import ExperimentConfig
from janus_motus.frf import FRF, etfe, load_capture, periodic_frf
from janus_motus.panda import Connection, Panda, run_axis_capture
from janus_motus.preview import build_chirp, build_multisine, write_preview
from janus_motus.report import write_report
from janus_motus.tables import render_table


def analyse_capture(
    config: ExperimentConfig, axis: str, kind: str, h5_path: str
) -> FRF:
    """
    Estimate the DAC-to-position FRF of one axis from a capture file.
    """

    rig = config.rig
    encoder_keys = tuple(f"{a.encoder}.Value" for a in rig.axes)
    command_key = f"{rig.command_source}.Value"
    dac, positions, sample_rate = load_capture(
        h5_path, encoder_keys, command_key
    )
    position = positions[rig.axis_names.index(axis)]

    if kind == "chirp":
        return etfe(dac, position, sample_rate)

    spec = config.multisine
    period_samples = int(round(spec.period * sample_rate))
    lines = ex.log_spaced_lines(
        spec.f_start, spec.f_end, spec.lines, 1.0 / spec.period
    )

    return periodic_frf(
        dac,
        position,
        sample_rate,
        period_samples,
        lines,
        settle_periods=spec.settle_periods,
    )


def frf_section(
    axis: str, kind: str, response: FRF, plots: list[str]
) -> dict[str, Any]:
    """
    A report section summarising one axis/excitation FRF.
    """

    notes = [
        f"Mean coherence: {float(response.coherence.mean()):.3f}",
        f"Output noise floor: {response.noise_floor:.3e}",
    ]

    if response.resonances:
        rows = [[f, prom] for f, prom in response.resonances]
        table = render_table(
            [f"{i + 1}" for i in range(len(rows))],
            ["freq_hz", "prominence"],
            rows,
            corner_label="peak",
        )
    else:
        table = ["No resonances above the prominence threshold."]

    return {
        "title": f"{axis} - {kind}",
        "notes": notes,
        "table": table,
        "plots": plots,
    }


def _repeats(config: ExperimentConfig, kind: str) -> int:
    if kind == "chirp":
        return 1

    return config.multisine.settle_periods + config.multisine.periods


async def run_recon(
    config: ExperimentConfig,
    dry_run: bool = False,
    panda: Connection | None = None,
) -> list[Path]:
    """
    Preview, drive and analyse every axis, then write the record.
    """

    record = config.record_dir()
    written = write_preview(config)
    if dry_run:
        return written

    sections: list[dict[str, Any]] = []
    owns_panda = panda is None
    connection = panda if panda is not None else Panda(config.rig.panda_address)

    if owns_panda:
        await connection.__aenter__()  # type: ignore[attr-defined]
    try:
        for axis in config.axes:
            for built in (
                build_chirp(config, axis),
                build_multisine(config, axis),
            ):
                h5 = record / f"{axis}_{built.kind}.h5"
                await run_axis_capture(
                    connection,
                    config.rig,
                    axis,
                    built.table,
                    _repeats(config, built.kind),
                    str(h5),
                )

                response = analyse_capture(config, axis, built.kind, str(h5))
                bode = record / f"{axis}_{built.kind}_frf.svg"

                plotting.save_frf(
                    str(bode),
                    response.freqs,
                    response.gain,
                    response.phase_deg,
                    response.coherence,
                    f"{axis} {built.kind} FRF",
                )
                sections.append(
                    frf_section(
                        axis, built.kind, response, [str(h5), str(bode)]
                    )
                )
                written.extend([h5, bode])
    finally:
        if owns_panda:
            await connection.__aexit__(None, None, None)  # type: ignore[attr-defined]

    header = [
        f"Rig: {config.rig.name} at {config.rig.panda_address}",
        f"Sample rate: {config.rig.sample_rate_hz:g} Hz",
        f"Axes: {', '.join(config.axes)}",
        f"Run: {datetime.now(UTC).isoformat(timespec='seconds')}",
    ]

    written.append(
        Path(
            write_report(f"Recon {config.name}", header, sections, str(record))
        )
    )

    return written
