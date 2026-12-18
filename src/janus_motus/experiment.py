"""
Run orchestration for both modes.

Recon drives each axis open-loop from an excitation, routing PGEN into the
axis's amplifier command output, and estimates the command-to-position
frequency response into every axis. Drive plays a
setpoint trajectory through the PID block and measures how well the closed
loop followed it. Both capture with PCAP and end in a written record.
"""

from __future__ import annotations

import asyncio
import csv
import dataclasses
import itertools
from collections.abc import Callable
from datetime import UTC, datetime
from pathlib import Path
from typing import Any

import h5py
import numpy as np
from numpy.typing import NDArray

from janus_motus import excitation as ex
from janus_motus import noise as nz
from janus_motus import plotting, spectral
from janus_motus.bypass import InjectionSpec, injection, run_injection
from janus_motus.ck3m_motors import ArmAxes
from janus_motus.config import LATEST, ExperimentConfig
from janus_motus.following import (
    FollowingError,
    describe_link,
    following_error,
    infer_capture_scale,
    injection_response,
    load_bits,
    load_capture_scales,
    load_drive_capture,
    load_lqr_shadow,
    load_scales_before,
)
from janus_motus.frf import (
    FRF,
    Bla,
    best_linear_approximation,
    etfe,
    load_capture,
    periodic_frf,
    within,
)
from janus_motus.panda import (
    Connection,
    Panda,
    link_bits,
    run_axis_capture,
    run_trajectory_capture,
)
from janus_motus.preview import (
    BuiltExcitation,
    build_drive,
    recon_excitations,
    recon_groups,
    write_drive_preview,
    write_preview,
)
from janus_motus.report import write_report
from janus_motus.tables import render_table

# Above this the following error describes the output cap, not the loop.
SATURATION_WARN = 0.5

# The CK3M commissioning report sampled at 5 kHz and quoted mean, min, max
# and span over the run; the CK3M servoed at 10 kHz. Fewer samples catch fewer
# extremes, so spans are also given decimated to those rates.
REPORT_RATES_HZ = (10_000.0, 5000.0)


# A line counts as driven and seen when its response stands this far above
# its own period-to-period scatter.
SEEN_SNR_DB = 20.0

# A line's captured command may differ from its design by this fraction
# before the report says the command did not carry it.
COMMAND_TOLERANCE = 0.05

# Coherence a chirp's estimate must reach to count as measured.
CHIRP_COHERENCE = 0.9

# Rows in a report's per-line table; every line is in the CSV.
REPORT_LINES = 16


def analyse_responses(
    config: ExperimentConfig, axis: str, kind: str, h5_path: str
) -> dict[str, FRF]:
    """
    Estimate the command-to-position FRF from one axis's drive into every
    captured axis, in nm per command count.
    """

    rig = config.rig
    with h5py.File(h5_path, "r") as f:
        present = [a for a in rig.axes if f"{a.encoder}.Value" in f]
    encoder_keys = tuple(f"{a.encoder}.Value" for a in present)
    command_key = f"{rig.command_source}.Value"
    dac, positions, sample_rate = load_capture(h5_path, encoder_keys, command_key)

    responses: dict[str, FRF] = {}
    for wiring, counts in zip(present, positions, strict=True):
        position = counts * rig.nm_per_count
        if kind == "chirp":
            chirp = config.require_chirp()
            swept = within(etfe(dac, position, sample_rate), chirp.f_start, chirp.f_end)
            responses[wiring.name] = dataclasses.replace(
                swept, resonances=coherent_peaks(swept)
            )
            continue

        spec = config.require_multisine()
        lines = spec.line_freqs()
        responses[wiring.name] = periodic_frf(
            dac,
            position,
            sample_rate,
            int(round(spec.period * sample_rate)),
            lines,
            settle_periods=spec.settle_periods,
            periods=spec.periods,
            high_pass_hz=drift_cutoff(spec.f_start),
        )

    if axis not in responses:
        raise ValueError(f"{h5_path} holds no {rig.axis(axis).encoder} capture")

    return responses


def coherent_peaks(response: FRF) -> list[tuple[float, float]]:
    """
    A chirp's resonances where its estimate is coherent: a peak in an
    incoherent stretch is noise, not a mode.
    """

    coherent = {
        float(f)
        for f, c in zip(response.freqs, response.coherence, strict=True)
        if c >= CHIRP_COHERENCE
    }

    return [(f, prom) for f, prom in response.resonances if f in coherent]


def drift_cutoff(f_start: float) -> float:
    """
    Below this the multisine estimator drops the response (see
    frf.periodic_frf): half the lowest line, so nothing excited is lost.
    """

    return 0.5 * f_start


def analyse_capture(
    config: ExperimentConfig, axis: str, kind: str, h5_path: str
) -> FRF:
    """
    Estimate the FRF from one axis's drive to its own position.
    """

    return analyse_responses(config, axis, kind, h5_path)[axis]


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


def spans(freqs: NDArray[np.float64], picked: NDArray[np.bool_]) -> str:
    """
    The picked lines of a sorted line grid, as runs of neighbouring lines:
    '5-12, 40, 1,800-2,500 Hz'. A run is broken by any line not picked, so
    it never spans a line that is not in it, however dense the grid.
    """

    if not picked.any():
        return "none"

    runs: list[tuple[float, float]] = []
    previous = False
    for f, on in zip(freqs, picked, strict=True):
        if on and previous:
            runs[-1] = (runs[-1][0], float(f))
        elif on:
            runs.append((float(f), float(f)))
        previous = bool(on)

    parts = [f"{a:,.0f}" if a == b else f"{a:,.0f}-{b:,.0f}" for a, b in runs]

    return ", ".join(parts) + " Hz"


def expected_command(
    built: BuiltExcitation, freqs: NDArray[np.float64], capture_rate: float
) -> NDArray[np.float64]:
    """
    Each line's designed amplitude as the capture should see it: after
    PGEN's hold between steps (see excitation.held_amplitude).
    """

    designed = np.interp(freqs, built.freqs, built.line_amplitudes)

    return designed * ex.held_amplitude(freqs, built.sample_rate, capture_rate)


def line_notes(
    built: BuiltExcitation,
    responses: dict[str, FRF],
    driven: str,
    capture_rate: float,
) -> list[str]:
    """
    Whether every multisine line reached the amplifier and moved the stage.

    The command check reads the captured PGEN output, so a line the table
    or its playback lost shows up there, before any question of the stage.
    """

    own = responses[driven]
    freqs = own.freqs
    designed = expected_command(built, freqs, capture_rate)
    ratio = own.input_amplitude / np.where(designed > 0, designed, 1.0)
    off = np.abs(ratio - 1.0) > COMMAND_TOLERANCE

    notes = [
        f"{freqs.size} lines, {freqs[0]:,.0f}-{freqs[-1]:,.0f} Hz, "
        f"{built.line_amplitudes.min():.1f}-{built.line_amplitudes.max():.1f} "
        "counts each.",
        (
            f"Command: every line present in the captured {driven} command "
            f"within {COMMAND_TOLERANCE:.0%} of its design (after PGEN's hold)."
            if not off.any()
            else f"Command: {int(off.sum())} lines off their design by more than "
            f"{COMMAND_TOLERANCE:.0%}: {spans(freqs, off)}."
        ),
    ]
    for name, response in responses.items():
        seen = response.snr_db >= SEEN_SNR_DB
        role = "driven" if name == driven else "cross"
        if seen.all():
            verdict = "every line"
        else:
            verdict = (
                f"{int(seen.sum())}/{seen.size} lines; below: {spans(freqs, ~seen)}"
            )
        top = f"{freqs[seen][-1]:,.0f} Hz" if seen.any() else "none"
        notes.append(
            f"{name} ({role}): seen at >= {SEEN_SNR_DB:g} dB SNR on {verdict}. "
            f"Highest seen: {top}. "
            f"Median SNR {float(np.median(response.snr_db)):.0f} dB."
        )

    return notes


def line_table(
    built: BuiltExcitation, responses: dict[str, FRF], driven: str
) -> list[str]:
    """
    A sample of the per-line results, spread across the band.
    """

    own = responses[driven]
    picks = np.unique(
        np.round(np.linspace(0, own.freqs.size - 1, REPORT_LINES)).astype(int)
    )
    names = list(responses)
    cols = ["cmd_counts"]
    for name in names:
        cols += [f"{name}_nm", f"{name}_snr_db"]
    cols += [f"{driven}_nm_per_count", f"{driven}_phase_deg"]

    rows: list[list[float]] = []
    for i in picks:
        row = [float(own.input_amplitude[i])]
        for name in names:
            row += [
                float(responses[name].output_amplitude[i]),
                float(responses[name].snr_db[i]),
            ]
        row += [float(own.gain[i]), float(own.phase_deg[i])]
        rows.append(row)

    return render_table(
        [f"{own.freqs[i]:,.0f}" for i in picks],
        cols,
        rows,
        corner_label="freq_hz",
    )


def write_line_csv(
    path: Path, built: BuiltExcitation, responses: dict[str, FRF], capture_rate: float
) -> None:
    """
    Every multisine line: design, captured command, and each axis's answer.
    """

    names = list(responses)
    first = responses[names[0]]
    designed = np.interp(first.freqs, built.freqs, built.line_amplitudes)
    held = expected_command(built, first.freqs, capture_rate)
    header = ["freq_hz", "designed_counts", "held_counts", "command_counts"]
    for name in names:
        header += [
            f"{name}_nm",
            f"{name}_snr_db",
            f"{name}_nm_per_count",
            f"{name}_phase_deg",
            f"{name}_coherence",
        ]

    with path.open("w", newline="") as f:
        out = csv.writer(f)
        out.writerow(header)
        for i, freq in enumerate(first.freqs):
            row = [freq, designed[i], held[i], first.input_amplitude[i]]
            for name in names:
                r = responses[name]
                row += [
                    r.output_amplitude[i],
                    r.snr_db[i],
                    r.gain[i],
                    r.phase_deg[i],
                    r.coherence[i],
                ]
            out.writerow([f"{v:.6g}" for v in row])


def save_responses(
    path: Path,
    responses: dict[str, FRF],
    extra: dict[str, NDArray[Any]] | None = None,
) -> None:
    """
    The complex responses, for fitting a plant: H[name] in nm per count,
    with any 'extra' arrays alongside.
    """

    arrays: dict[str, NDArray[Any]] = {}
    for name, r in responses.items():
        arrays["freqs"] = r.freqs
        arrays[f"H_{name}"] = r.gain * np.exp(1j * np.radians(r.phase_deg))
        arrays[f"coherence_{name}"] = r.coherence
        if r.snr_db.size:
            arrays[f"snr_db_{name}"] = r.snr_db
            arrays["command_counts"] = r.input_amplitude
    arrays.update(extra or {})
    np.savez(path, **arrays)  # pyright: ignore[reportArgumentType]


def band_edges(f_lo: float, f_hi: float) -> list[float]:
    """
    f_lo, the 1-2-5 steps strictly between, and f_hi: 5, 10, 20, 50 ... 2,500.
    """

    steps = [m * 10.0**e for e in range(-2, 7) for m in (1.0, 2.0, 5.0)]

    return [f_lo, *(f for f in steps if f_lo < f < f_hi), f_hi]


def chirp_notes(
    responses: dict[str, FRF], driven: str, sweep: tuple[float, float]
) -> list[str]:
    """
    Where each axis's chirp estimate is coherent: the share of bins at or
    above CHIRP_COHERENCE in each 1-2-5 band of the sweep. A share, not a
    highest coherent bin, as scattered bins high up are chance, not signal.
    """

    notes: list[str] = []
    for name, r in responses.items():
        role = "driven" if name == driven else "cross"
        if r.freqs.size == 0:
            notes.append(f"{name} ({role}): no estimate in the swept band.")
            continue
        edges = band_edges(*sweep)
        shares: list[str] = []
        for i, (a, b) in enumerate(itertools.pairwise(edges)):
            last = i == len(edges) - 2
            k = (r.freqs >= a) & ((r.freqs <= b) if last else (r.freqs < b))
            if k.any():
                good = float(np.mean(r.coherence[k] >= CHIRP_COHERENCE))
                shares.append(f"{a:,.0f}-{b:,.0f} {100 * good:.0f}%")
        notes.append(
            f"{name} ({role}): share of bins with coherence >= "
            f"{CHIRP_COHERENCE:g}: {', '.join(shares)} "
            f"(mean {float(r.coherence.mean()):.2f} over the sweep)."
        )

    return notes


def recon_section(
    built: BuiltExcitation,
    responses: dict[str, FRF],
    plots: list[str],
    capture_rate: float,
    sweep: tuple[float, float] = (0.0, 0.0),
) -> dict[str, Any]:
    """
    A report section for one axis's drive, into every axis. 'sweep' is a
    chirp's start and end frequency.
    """

    driven = built.axis
    section = frf_section(driven, built.kind, responses[driven], plots)
    if built.kind == "multisine":
        notes = line_notes(built, responses, driven, capture_rate)
        section["table"] = line_table(built, responses, driven)
    else:
        notes = chirp_notes(responses, driven, sweep)
    section["notes"] = [f"- {n}" for n in notes + section["notes"]]

    return section


def check_recon(config: ExperimentConfig) -> None:
    """
    Refuse a recon that cannot run, before anything is created.
    """

    for axis in config.axes:
        config.rig.axis(axis).require_dac()
        for built in recon_excitations(config, axis):
            if len(built.table) > ex.PGEN_TABLE_ROWS:
                raise ValueError(
                    f"{axis} {built.kind}: {len(built.table):,} rows is more than "
                    f"one PGEN table holds ({ex.PGEN_TABLE_ROWS:,}); shorten it"
                )


async def run_recon(
    config: ExperimentConfig,
    dry_run: bool = False,
    panda: Connection | None = None,
    stop: asyncio.Event | None = None,
) -> list[Path]:
    """
    Preview, drive and analyse every axis, then write the record.

    Each axis is driven on its own, chirp then multisine, with the other
    axes' commands held at zero. Setting 'stop' ends the current capture
    early, keeps it, and drives nothing more.
    """

    # Build everything first: a config that cannot run must not leave an
    # empty run directory behind with 'latest' pointing at it.
    if not dry_run:
        check_recon(config)
    else:
        for axis in config.axes:
            recon_excitations(config, axis)

    record = config.new_run_dir()
    written = write_preview(config, record)
    if dry_run:
        return written

    sections: list[dict[str, Any]] = []
    owns_panda = panda is None
    connection = panda if panda is not None else Panda(config.rig.panda_address)

    if owns_panda:
        await connection.__aenter__()  # type: ignore[attr-defined]
    try:
        for axis in config.axes:
            for group in recon_groups(config, axis):
                h5s: list[Path] = []
                for built in group:
                    if stop is not None and stop.is_set():
                        break
                    h5 = record / f"{built.stem}.h5"
                    await run_axis_capture(
                        connection,
                        config.rig,
                        axis,
                        built.table,
                        built.repeats,
                        str(h5),
                        stop,
                    )
                    written.append(h5)
                    h5s.append(h5)
                if h5s:
                    section, files = analyse_recon_group(config, record, group, h5s)
                    sections.append(section)
                    written.extend(files)
    finally:
        if owns_panda:
            await connection.__aexit__(None, None, None)  # type: ignore[attr-defined]

    stopped = stop is not None and stop.is_set()
    written.append(recon_report(config, record, sections, stopped))

    return written


def capture_gaps(h5_path: str) -> tuple[int, int]:
    """
    (samples captured, samples missing) from the capture's timestamps: a
    step longer than 1.5 sample periods means PCAP dropped some.
    """

    with h5py.File(h5_path, "r") as f:
        ts = np.asarray(f["PCAP.TS_START.Value"], np.float64)[1:]
    if ts.size < 3:
        return int(ts.size), 0
    steps = np.diff(ts)
    period = float(np.median(steps))
    long = steps[steps > 1.5 * period]

    return int(ts.size), int(np.sum(np.round(long / period) - 1))


def captured_rate(h5_path: str) -> float:
    """
    The rate a capture was taken at, from its timestamps, to the nearest Hz.
    """

    with h5py.File(h5_path, "r") as f:
        ts = np.asarray(f["PCAP.TS_START.Value"], np.float64)[1:]

    return float(round(1.0 / float(np.median(np.diff(ts)))))


def analyse_recon_capture(
    config: ExperimentConfig, record: Path, built: BuiltExcitation, h5: Path
) -> tuple[dict[str, Any], list[Path]]:
    """
    One recon capture's report section, and the plots and data it writes
    beside the capture: Bode plots into every axis, the npz, and for a
    multisine the per-line check and CSV.
    """

    axis, rate = built.axis, config.rig.sample_rate_hz
    stem = f"{axis}_{built.kind}"
    try:
        responses = analyse_responses(config, axis, built.kind, str(h5))
    except ValueError as e:  # a stopped run may be too short
        return {"title": f"{axis} - {built.kind}", "notes": [str(e)]}, []

    written: list[Path] = []
    plots: list[str] = []
    captured, missing = capture_gaps(str(h5))
    capture_note = (
        f"Capture: {captured:,} samples at {rate:g} Hz, none dropped."
        if not missing
        else f"Capture: {missing:,} of {captured + missing:,} samples DROPPED at "
        f"{rate:g} Hz; the estimate is not to be trusted."
    )
    for name, response in responses.items():
        bode = record / f"{stem}_{name}_frf.svg"
        plotting.save_frf(
            str(bode),
            response.freqs,
            response.gain,
            response.phase_deg,
            response.coherence,
            f"{axis} {built.kind}: command {axis} -> position {name}",
        )
        plots.append(str(bode))
    if built.kind == "multisine":
        check = record / f"{stem}_lines.svg"
        plotting.save_line_check(
            str(check),
            built.freqs,
            expected_command(built, built.freqs, rate),
            {n: (r.freqs, r.input_amplitude, r.snr_db) for n, r in responses.items()},
            axis,
            SEEN_SNR_DB,
        )
        lines_csv = record / f"{stem}_lines.csv"
        write_line_csv(lines_csv, built, responses, rate)
        plots.append(str(check))
        written.append(lines_csv)
    npz = record / f"{stem}_frf.npz"
    save_responses(npz, responses)
    written.extend([Path(p) for p in plots] + [npz])

    sweep = (0.0, 0.0)
    if built.kind == "chirp":
        chirp = config.require_chirp()
        sweep = (chirp.f_start, chirp.f_end)

    section = recon_section(built, responses, plots, rate, sweep)
    section["notes"].insert(0, f"- {capture_note}")
    if built.kind == "multisine":
        cutoff = drift_cutoff(config.require_multisine().f_start)
        section["notes"].insert(
            1,
            f"- Responses high-passed at {cutoff:,.4g} Hz before period averaging, "
            "so the stage's slow wander does not leak into the lines.",
        )

    return section, written


def analyse_recon_group(
    config: ExperimentConfig,
    record: Path,
    group: list[BuiltExcitation],
    h5s: list[Path],
) -> tuple[dict[str, Any], list[Path]]:
    """
    One report section for a chirp, a multisine, or a multisine's phase
    sets together (h5s: the captures made, in order, maybe fewer than the
    group if the run was stopped).
    """

    if group[0].phase_sets == 1:
        return analyse_recon_capture(config, record, group[0], h5s[0])

    return analyse_phase_sets(config, record, group, h5s)


def analyse_phase_sets(
    config: ExperimentConfig,
    record: Path,
    sets: list[BuiltExcitation],
    h5s: list[Path],
) -> tuple[dict[str, Any], list[Path]]:
    """
    A multisine played as several independent phase sets, one capture each:
    each set's own estimate (<stem>_p<n>_frf.npz), and their best linear
    approximation with its noise and nonlinear distortion levels, written
    where a single multisine's would be (<axis>_multisine_frf.npz, _lines.csv
    and Bode plots), so a stitch reads either alike.
    """

    first = sets[0]
    axis, rate = first.axis, config.rig.sample_rate_hz
    spec = config.require_multisine()
    stem = f"{axis}_multisine"
    title = f"{axis} - multisine, {first.phase_sets} phase sets"
    problems: list[str] = []
    written: list[Path] = []
    per_set: list[dict[str, FRF]] = []
    commands: list[NDArray[np.float64]] = []
    captured = missing = 0
    off: list[str] = []
    by_stem = {b.stem: b for b in sets}
    for h5 in h5s:
        built = by_stem[h5.stem]
        try:
            responses = analyse_responses(config, axis, "multisine", str(h5))
        except ValueError as e:  # a stopped set may be too short
            problems.append(f"{h5.name}: {e}")
            continue
        c, m = capture_gaps(str(h5))
        captured, missing = captured + c, missing + m
        own = responses[axis]
        designed = expected_command(built, own.freqs, rate)
        ratio = own.input_amplitude / np.where(designed > 0, designed, 1.0)
        bad = np.abs(ratio - 1.0) > COMMAND_TOLERANCE
        if bad.any():
            off.append(f"set {built.phase_set + 1}: {spans(own.freqs, bad)}")
        npz = record / f"{built.stem}_frf.npz"
        save_responses(npz, responses)
        written.append(npz)
        per_set.append(responses)
        commands.append(own.input_amplitude)

    if not per_set:
        notes = problems or ["No phase set captured."]
        return {"title": title, "notes": [f"- {n}" for n in notes]}, written

    names = list(per_set[0])
    blas = {n: best_linear_approximation([r[n] for r in per_set]) for n in names}
    combined = {n: bla_frf(blas[n], [r[n] for r in per_set]) for n in names}
    extra: dict[str, NDArray[Any]] = {"phase_sets": np.array(len(per_set))}
    for n, b in blas.items():
        extra[f"noise_db_{n}"] = b.noise_db
        extra[f"distortion_db_{n}"] = b.distortion_db
        extra[f"distortion_detected_{n}"] = b.distortion_detected
    npz = record / f"{stem}_frf.npz"
    save_responses(npz, combined, extra)
    lines_csv = record / f"{stem}_lines.csv"
    write_bla_csv(lines_csv, blas, np.mean(commands, axis=0))
    written += [npz, lines_csv]

    plots: list[str] = []
    for n, b in blas.items():
        bode = record / f"{stem}_{n}_frf.svg"
        plotting.save_frf(
            str(bode),
            b.freqs,
            b.gain,
            np.degrees(np.angle(b.response)),
            combined[n].coherence,
            f"{axis} multisine, BLA of {len(per_set)} phase sets: "
            f"command {axis} -> position {n}",
        )
        levels = record / f"{stem}_{n}_nonlinear.svg"
        plotting.save_bla(
            str(levels),
            b.freqs,
            b.gain,
            b.noise_db,
            b.distortion_db,
            b.distortion_detected,
            f"{axis} driven, into {n}: noise and nonlinear distortion",
        )
        plots += [str(bode), str(levels)]
    written += [Path(p) for p in plots]

    freqs = blas[axis].freqs
    notes = [
        f"{len(per_set)} of {first.phase_sets} phase sets analysed, each "
        f"{spec.periods} periods after {spec.settle_periods} settling; "
        f"{freqs.size} lines, {freqs[0]:,.0f}-{freqs[-1]:,.0f} Hz, "
        f"{first.line_amplitudes.min():.1f}-{first.line_amplitudes.max():.1f} "
        "counts each, every set alike.",
        (
            f"Capture: {captured:,} samples at {rate:g} Hz, none dropped."
            if not missing
            else f"Capture: {missing:,} of {captured + missing:,} samples DROPPED "
            f"at {rate:g} Hz; the estimate is not to be trusted."
        ),
        (
            f"Command: every line of every set present in the captured {axis} "
            f"command within {COMMAND_TOLERANCE:.0%} of its design."
            if not off
            else "Command: lines off their design by more than "
            f"{COMMAND_TOLERANCE:.0%}: " + "; ".join(off) + "."
        ),
        f"Responses high-passed at {drift_cutoff(spec.f_start):,.4g} Hz before "
        "period averaging.",
        *problems,
    ]
    for n, b in blas.items():
        notes += bla_notes(n, "driven" if n == axis else "cross", b)

    section: dict[str, Any] = {
        "title": title,
        "notes": [f"- {n}" for n in notes],
        "table": bla_table(blas[axis], np.mean(commands, axis=0)),
        "plots": plots,
    }

    return section, written


def bla_frf(bla: Bla, sets: list[FRF]) -> FRF:
    """
    The BLA as an FRF: its SNR against noise and distortion together.
    """

    return FRF(
        bla.freqs,
        bla.gain,
        np.degrees(np.angle(bla.response)).astype(np.float64),
        np.mean([s.coherence for s in sets], axis=0),
        float(np.mean([s.noise_floor for s in sets])),
        spectral.gain_peaks(bla.freqs, bla.gain),
        np.mean([s.input_amplitude for s in sets], axis=0),
        np.mean([s.output_amplitude for s in sets], axis=0),
        bla.snr_db,
    )


def bla_notes(name: str, role: str, bla: Bla) -> list[str]:
    """
    How well the BLA is seen into one output, and how nonlinear it is.
    """

    f = bla.freqs
    seen = bla.snr_db >= SEEN_SNR_DB
    below = (
        "every line"
        if seen.all()
        else (f"{int(seen.sum())}/{f.size} lines; below: {spans(f, ~seen)}")
    )
    notes = [
        f"{name} ({role}): BLA seen at >= {SEEN_SNR_DB:g} dB over noise and "
        f"distortion on {below}. Median SNR {float(np.median(bla.snr_db)):.0f} dB."
    ]
    if bla.sets < 2:
        return [
            *notes,
            f"{name} ({role}): one phase set: distortion cannot be told from noise.",
        ]

    hit = bla.distortion_detected & seen
    noise = float(np.median(bla.noise_db[seen])) if seen.any() else float("nan")
    if not hit.any():
        notes.append(
            f"{name} ({role}): no nonlinear distortion above the noise on any "
            f"seen line (noise median {noise:.0f} dB re the response)."
        )
        return notes
    worst = int(np.argmax(np.where(hit, bla.distortion_db, -np.inf)))
    notes.append(
        f"{name} ({role}): nonlinear distortion above the noise on "
        f"{int(hit.sum())}/{int(seen.sum())} seen lines ({spans(f, hit)}): "
        f"median {float(np.median(bla.distortion_db[hit])):.0f} dB re the "
        f"response there, worst {bla.distortion_db[worst]:.0f} dB at "
        f"{f[worst]:,.0f} Hz; noise median {noise:.0f} dB."
    )

    return notes


def bla_table(bla: Bla, command: NDArray[np.float64]) -> list[str]:
    """
    A sample of the driven axis's lines: the BLA and its levels.
    """

    picks = np.unique(
        np.round(np.linspace(0, bla.freqs.size - 1, REPORT_LINES)).astype(int)
    )
    rows = [
        [
            float(command[i]),
            float(bla.gain[i]),
            float(np.degrees(np.angle(bla.response[i]))),
            float(bla.snr_db[i]),
            float(bla.noise_db[i]),
            float(bla.distortion_db[i]),
            float(bla.distortion_detected[i]),
        ]
        for i in picks
    ]

    return render_table(
        [f"{bla.freqs[i]:,.0f}" for i in picks],
        [
            "cmd_counts",
            "nm_per_count",
            "phase_deg",
            "snr_db",
            "noise_db",
            "distortion_db",
            "detected",
        ],
        rows,
        corner_label="freq_hz",
    )


def write_bla_csv(
    path: Path, blas: dict[str, Bla], command: NDArray[np.float64]
) -> None:
    """
    Every line's BLA into each output, with its noise and distortion levels.
    """

    names = list(blas)
    header = ["freq_hz", "command_counts"]
    for n in names:
        header += [
            f"{n}_nm_per_count",
            f"{n}_phase_deg",
            f"{n}_snr_db",
            f"{n}_noise_db",
            f"{n}_distortion_db",
            f"{n}_distortion_detected",
        ]
    with path.open("w", newline="") as f:
        out = csv.writer(f)
        out.writerow(header)
        for i, freq in enumerate(blas[names[0]].freqs):
            row = [f"{freq:.6g}", f"{command[i]:.6g}"]
            for n in names:
                b = blas[n]
                row += [
                    f"{b.gain[i]:.6g}",
                    f"{np.degrees(np.angle(b.response[i])):.6g}",
                    f"{b.snr_db[i]:.6g}",
                    f"{b.noise_db[i]:.6g}",
                    f"{b.distortion_db[i]:.6g}",
                    str(int(b.distortion_detected[i])),
                ]
            out.writerow(row)


def recon_report(
    config: ExperimentConfig,
    record: Path,
    sections: list[dict[str, Any]],
    stopped: bool,
    reanalysed: bool = False,
) -> Path:
    """
    Write a recon run's report.md from its sections.
    """

    header = [
        f"Rig: {config.rig.name} at {config.rig.panda_address}",
        f"Command rate: {config.rig.drive_rate_hz:g} Hz (PGEN); "
        f"capture rate: {config.rig.sample_rate_hz:g} Hz",
        f"Axes driven, one at a time: {', '.join(config.axes)}",
        "Open loop: PGEN straight to each axis's amplifier command, the other "
        "axes' commands at zero. Responses in nm per command count.",
        f"Run: {datetime.now(UTC).isoformat(timespec='seconds')}",
    ]
    if reanalysed:
        header[-1] = (
            f"Re-analysed from the run's captures: "
            f"{datetime.now(UTC).isoformat(timespec='seconds')} "
            "(the report as first written is report_original.md)"
        )
    if stopped:
        header.append("STOPPED early by the operator; later captures not run.")

    return Path(write_report(f"Recon {config.name}", header, sections, str(record)))


def is_recon_run(record: Path) -> bool:
    """
    Whether a run directory holds recon captures (<axis>_chirp.h5 and the like).
    """

    return bool(recon_captures(record))


def recon_captures(record: Path) -> list[Path]:
    """
    A recon run's captures: <axis>_chirp.h5, <axis>_multisine.h5, and each
    phase set's <axis>_multisine_p<n>.h5.
    """

    return [
        *sorted(record.glob("*_chirp.h5")),
        *sorted(record.glob("*_multisine.h5")),
        *sorted(record.glob("*_multisine_p[0-9]*.h5")),
    ]


def check_saved_waveform(
    config: ExperimentConfig, record: Path, built: BuiltExcitation
) -> None:
    """
    Refuse to analyse a capture as if the config made it when the config,
    rebuilt, no longer gives the waveform the run saved.
    """

    saved = record / f"{built.stem}_waveform.npy"
    if not saved.exists() or not np.array_equal(np.load(saved), built.waveform.samples):
        raise ValueError(
            f"{saved.name} does not match {config.name}'s {built.kind} "
            f"for {built.axis}: the config has changed since this run"
        )


def reanalyse_recon(config: ExperimentConfig, record: Path) -> list[Path]:
    """
    Redo a recon run's analysis from its captures, no hardware, rewriting
    its plots, data and report in place. The report as first written is
    kept once as report_original.md.

    Each excitation is rebuilt from the config and must match the waveform
    the run saved, so a config edited since cannot be analysed as if it
    were the one that ran.
    """

    captures = recon_captures(record)
    if captures:
        # The rate it was captured at (recon --capture-rate), not the rig's.
        config = config.with_capture_rate(captured_rate(str(captures[0])))
    sections: list[dict[str, Any]] = []
    written: list[Path] = []
    for axis in config.rig.axis_names:
        for group in recon_groups(config, axis):
            h5s: list[Path] = []
            for built in group:
                h5 = record / f"{built.stem}.h5"
                if not h5.exists():
                    continue
                check_saved_waveform(config, record, built)
                h5s.append(h5)
            if h5s:
                section, files = analyse_recon_group(config, record, group, h5s)
                sections.append(section)
                written.extend(files)

    if not sections:
        raise FileNotFoundError(f"no recon captures in {record}")

    original = record / "report_original.md"
    if not original.exists() and (record / "report.md").exists():
        (record / "report.md").rename(original)
    written.append(recon_report(config, record, sections, False, reanalysed=True))

    return written


def analyse_drive(config: ExperimentConfig, axis: str, h5_path: str) -> FollowingError:
    """
    Measure how well one axis tracked its trajectory in a drive capture.
    """

    rig = config.rig
    setpoint, position, output, sample_rate = load_drive_capture(
        h5_path,
        command_field=rig.command_source,
        encoder_field=rig.axis(axis).encoder,
        time_field="PCAP.TS_START",
        output_field=drive_output_field(config, h5_path),
    )

    return following_error(
        setpoint,
        position,
        sample_rate,
        axis,
        output,
        nm_per_setpoint=rig.require_pid().nm_per_setpoint,
        # A scaled capture holds count x SCALE, so each captured unit is
        # 1/SCALE counts.
        nm_per_count=rig.nm_per_count / capture_scale(config, axis, h5_path),
    )


def lqr_closed(h5_path: str) -> dict[str, Any] | None:
    """
    The LQR record of a run the LQR drove (drive --lqr), else None.
    """

    record = load_lqr_shadow(h5_path)
    return record if record is not None and record.get("closed") else None


def drive_output_field(config: ExperimentConfig, h5_path: str) -> str | None:
    """
    The controller output that drove the stage: the driven axis's LQR output
    on a closed-loop LQR run, otherwise the PID's.
    """

    rig = config.rig
    record = lqr_closed(h5_path)
    if record is not None:
        return rig.require_lqr().outputs(len(rig.axes))[int(record.get("driven", 0))]

    return None if rig.pid is None else rig.pid.output_field


def drive_output_limit(config: ExperimentConfig, h5_path: str) -> float:
    """
    The limit to mark on that output: the PID's clamp, or the LQR watchdog's.
    """

    if lqr_closed(h5_path) is not None:
        return config.rig.require_lqr().abort_output

    return config.rig.require_pid().all_gains().get("MAX_OUTPUT_I", 0.0)


def capture_scale_info(
    config: ExperimentConfig, axis: str, h5_path: str
) -> tuple[float, str]:
    """
    The SCALE this axis's encoder was captured with, and how that is known:
    "recorded" by janus at capture, "inferred" from the data for captures
    that predate the record, or "assumed" raw when neither settles it.
    """

    rig = config.rig
    field = rig.axis(axis).encoder
    recorded = load_capture_scales(h5_path).get(field)
    if recorded is not None:
        return recorded, "recorded"

    setpoint, position, _, _ = load_drive_capture(
        h5_path, rig.command_source, field, "PCAP.TS_START"
    )
    inferred = infer_capture_scale(
        setpoint, position, rig.setpoint_counts(), rig.encoder_capture_scale()
    )
    if inferred is not None:
        return inferred, "inferred"

    return 1.0, "assumed"


def capture_scale(config: ExperimentConfig, axis: str, h5_path: str) -> float:
    return capture_scale_info(config, axis, h5_path)[0]


def scale_notes(config: ExperimentConfig, axis: str, h5_path: str) -> list[str]:
    """
    What SCALE the encoder was captured at, and whether the board had been
    left set to something else beforehand.
    """

    field = config.rig.axis(axis).encoder
    applied, source = capture_scale_info(config, axis, h5_path)
    if source == "inferred":
        return [
            f"{field} captured at SCALE {applied:g} (inferred from the data: "
            "this capture predates janus recording its scale)"
        ]
    if source == "assumed":
        return [f"{field} captured raw (SCALE 1)"]

    lines = [f"{field} captured at SCALE {applied:g}, in setpoint units"]
    before = load_scales_before(h5_path).get(field)
    if before is not None and before != 1.0:
        lines.append(
            f"WARNING: {field}.SCALE was {before:g} on the board before this run, "
            "not 1. Someone had set it by hand; it has been put back to "
            f"{before:g}."
        )

    return lines


def link_state(
    config: ExperimentConfig, axis: str, h5_path: str, sample_rate: float
) -> tuple[list[str], NDArray[np.bool_] | None]:
    """
    Report lines on the feedback link, and when this axis's encoder was down.
    """

    bits = load_bits(h5_path)
    lines, _ = describe_link(bits, sample_rate, link_bits(config.rig))
    conn = f"{config.rig.axis(axis).encoder.split('.', 1)[0]}.CONN"
    down = bits[conn] == 0 if conn in bits else None

    return [*scale_notes(config, axis, h5_path), *lines], down


# How far the observed counts-per-setpoint may stray from the configured
# scales before the report calls them wrong.
SCALE_TOLERANCE = 0.02

# Below this correlation the stage did not track cleanly enough for the
# fitted ratio to say anything about the scales.
SCALE_MIN_FIT = 0.99


def scale_check(
    error: FollowingError, expected: float | None, capture_scale: float = 1.0
) -> list[str]:
    """
    Check the configured setpoint/encoder scales against what the stage did.

    Setpoint and encoder are in different raw units, and a wrong scale makes
    good tracking look like enormous error. When the stage tracked, the
    fitted counts-per-setpoint must match pm per setpoint / pm per count.
    Reported in true encoder counts, whatever SCALE the capture used.
    """

    observed, fit = error.observed_counts_per_setpoint, error.scale_fit
    if observed is None or fit is None or expected is None:
        return []

    observed /= capture_scale  # captured units back to counts

    line = (
        f"Scale check: stage moved {observed:.4f} encoder counts per setpoint "
        f"unit (configured {expected:.4f}, correlation {fit:.5f})"
    )
    if abs(fit) < SCALE_MIN_FIT:
        return [
            line,
            "  (stage did not track cleanly, so this cannot check the scales)",
        ]

    if abs(observed / expected - 1.0) > SCALE_TOLERANCE:
        return [
            line,
            "WARNING: the configured scales disagree with the stage, so the "
            "nm figures here are wrong. Check pm_per_count and [pid] "
            "setpoint_pm in the rig file.",
        ]

    return [line]


def report_rate_lines(error: FollowingError, start: float, end: float) -> list[str]:
    """
    Mean, min, max and span over a window, as the CK3M report quotes them,
    at the capture rate and decimated to the CK3M's 10 kHz and 5 kHz.
    """

    lo, hi = error.window(start, end)
    values = error.error[lo:hi]
    rows = [(f"{error.sample_rate:.0f} Hz", values)]
    for rate in REPORT_RATES_HZ:
        # The rate is measured from timestamps, so a capture at exactly 'rate'
        # can come out a hair above it: decimate only by a whole step of 2+.
        step = error.sample_rate / rate
        if round(step) >= 2 and abs(step - round(step)) < 1e-3:
            rows.append(
                (f"{rate:.0f} Hz (every {round(step)})", values[:: round(step)])
            )

    lines = [
        f"CK3M-report style, {start:.1f} to {end:.1f} s (mean / min / max / span):"
    ]
    for label, v in rows:
        lo_v, hi_v = float(np.min(v)), float(np.max(v))
        lines.append(
            f"  at {label}: {float(np.mean(v)):.3f} / {lo_v:.3f} / {hi_v:.3f} / "
            f"{hi_v - lo_v:.3f} nm"
        )

    return lines


def following_section(
    axis: str,
    error: FollowingError,
    plots: list[str],
    output_limit: float = 0.0,
    window: tuple[float, float] | None = None,
    link: list[str] | None = None,
    nm_per_count: float = 1.0,
    expected_ratio: float | None = None,
    capture_scale: float = 1.0,
) -> dict[str, Any]:
    """
    A report section summarising one axis's trajectory following.

    Everything is in nanometres; the 'counts' column is the same figure in
    encoder counts, for comparison against raw captures.
    """

    nm = error.summary_nm()
    notes = [
        f"Samples: {len(error.error)} over {error.duration:.3f} s "
        f"at {error.sample_rate:.0f} Hz",
        f"RMS following error: {nm['rms']:.3f} nm "
        f"({nm['rms'] / nm_per_count:,.1f} encoder counts)",
        f"Settled RMS (middle 80%): {nm['settled_rms']:.3f} nm",
        f"Peak: {nm['peak']:.3f} nm, peak-to-peak {nm['peak_to_peak']:.3f} nm",
        *scale_check(error, expected_ratio, capture_scale),
    ]

    saturated = error.saturated_fraction(output_limit)
    if not np.isnan(saturated):
        notes.append(
            f"Output at its {output_limit:.0f} count cap for "
            f"{100 * saturated:.1f}% of the run"
        )
        if saturated > SATURATION_WARN:
            notes.append(
                "WARNING: saturated for most of the run, so the error above "
                "measures the output cap, not tracking. Check the stage is "
                "connected and MAX_OUTPUT_I is large enough."
            )

    if link:
        notes.extend(["", *link])

    stats = error.window_stats(*(window or (None, None)))
    notes.extend(["", *stats.lines(), ""])
    notes.extend([*report_rate_lines(error, stats.start, stats.end), ""])

    table = render_table(
        list(nm),
        ["nm", "counts"],
        [[value, value / nm_per_count] for value in nm.values()],
        corner_label="metric",
    )

    return {
        "title": f"{axis} - trajectory following",
        "notes": notes,
        "table": table,
        "plots": plots,
    }


def reanalyse_drive(
    config: ExperimentConfig,
    axis: str,
    h5_path: str,
    window: tuple[float, float] | None = None,
) -> list[Path]:
    """
    Rebuild one axis's plot and report from a capture already on disk.

    Touches no hardware, so a changed metric or plot can be inspected against
    a run that has already happened.
    """

    # Alongside the capture it read, under names that leave the run's own
    # report (with its gain read-back) untouched.
    record = Path(h5_path).parent
    output_limit = drive_output_limit(config, h5_path)

    error = analyse_drive(config, axis, h5_path)
    link, down = link_state(config, axis, h5_path, error.sample_rate)
    plot = record / f"{axis}_following_reanalysed.svg"
    plotting.save_following(
        str(plot),
        error.setpoint,
        error.position,
        error.error,
        error.sample_rate,
        f"{axis} trajectory following",
        output=error.output,
        output_limit=output_limit,
        link_down=down,
    )

    section = following_section(
        axis,
        error,
        [h5_path, str(plot)],
        output_limit,
        window or config.window,
        link,
        config.rig.nm_per_count,
        config.rig.setpoint_counts(),
        capture_scale(config, axis, h5_path),
    )
    header = [
        f"Rig: {config.rig.name} at {config.rig.panda_address}",
        f"Re-analysed: {h5_path}",
        f"At: {datetime.now(UTC).isoformat(timespec='seconds')}",
    ]
    shadow = lqr_shadow_section(config, h5_path)
    sections = [section] if shadow is None else [section, shadow]
    report = Path(
        write_report(
            f"Drive {config.name}", header, sections, str(record), "reanalysis.md"
        )
    )

    return [plot, report]


async def run_injection_test(
    config: ExperimentConfig,
    axis: str,
    spec: InjectionSpec,
    encoder_sign: int = 1,
    panda: Connection | None = None,
) -> list[Path]:
    """
    Inject a position offset with the loop held in reset, and report whether
    the stage followed it.
    """

    rig = config.rig
    values = injection(spec, rig.pgen_rate_hz)

    limit = rig.axis(axis).travel_limit()
    if abs(spec.amplitude) > limit:
        raise ValueError(
            f"Injection of {spec.amplitude:,.0f} counts exceeds axis "
            f"{axis!r} safe travel of {limit:,.0f}"
        )

    record = config.new_run_dir()
    h5 = record / f"{axis}_injection.h5"
    owns = panda is None
    connection = panda if panda is not None else Panda(rig.panda_address)
    if owns:
        await connection.__aenter__()  # type: ignore[attr-defined]
    try:
        await run_injection(connection, rig, axis, values, str(h5), encoder_sign)
    finally:
        if owns:
            await connection.__aexit__(None, None, None)  # type: ignore[attr-defined]

    return [h5, *report_injection(config, axis, str(h5))]


def find_capture(config: ExperimentConfig, target: Path) -> Path:
    """
    Resolve what was asked for into one capture file.

    Accepts a capture file, a run directory, or 'latest' for the newest run,
    so the usual case needs no timestamp typed.
    """

    if str(target) == LATEST:
        target = config.latest_run_dir()

    if target.is_file():
        return target

    if not target.is_dir():
        raise FileNotFoundError(f"No capture or run directory at {target}")

    captures = sorted(target.glob("*.h5"))
    if len(captures) != 1:
        names = [c.name for c in captures] or "none"
        raise ValueError(
            f"{target} holds {len(captures)} captures ({names}); "
            "name the file to analyse"
        )

    return captures[0]


def is_injection(h5_path: str) -> bool:
    """
    Whether a capture is an injection test rather than a drive run.

    Told apart by the name the runner gave it. Not by its datasets: PCAP's
    capture settings persist on the board between runs, so a drive run taken
    after an injection still records the injection's CALC output.
    """

    stem = Path(h5_path).stem
    if stem.endswith("_injection"):
        return True
    if stem.endswith("_trajectory"):
        return False

    raise ValueError(
        f"Cannot tell what kind of run {Path(h5_path).name} is: drive captures "
        "end '_trajectory.h5' and injection captures '_injection.h5'"
    )


def report_injection(
    config: ExperimentConfig, axis: str, h5_path: str, reanalysis: bool = False
) -> list[Path]:
    """
    Plot and report an injection capture: did the stage follow, and did the
    feedback link hold while it was asked to. Touches no hardware.
    """

    rig = config.rig
    record = Path(h5_path).parent
    tag = "_reanalysed" if reanalysis else ""

    injected, position, _, rate = load_drive_capture(
        h5_path, rig.command_source, rig.axis(axis).encoder, "PCAP.TS_START"
    )
    offset = injected - injected[0]  # the bias only makes the switch seamless
    link, down = link_state(config, axis, h5_path, rate)

    plot = record / f"{axis}_injection{tag}.svg"
    plotting.save_injection(
        str(plot),
        h5_path,
        rig.command_source,
        rig.axis(axis).encoder,
        rig.nm_per_count,
        f"{axis} injection test",
        link_down=down,
    )

    slope, se = injection_response(offset, position, rate)
    peak = float(offset.max())
    notes = [
        f"Injected 0 .. {peak:,.0f} counts ({peak * rig.nm_per_count:,.3f} nm)",
        f"Response slope {slope:+.3f} +/- {se:.3f} (full tracking = -1, none = 0)",
        f"Stage followed about {100 * abs(slope):.0f}% of the injection",
        "",
        *link,
    ]
    section = {
        "title": f"{axis} - injection",
        "notes": notes,
        "table": [],
        "plots": [h5_path, str(plot)],
    }
    header = [
        f"Rig: {rig.name} at {rig.panda_address}",
        f"Capture: {h5_path}",
        f"At: {datetime.now(UTC).isoformat(timespec='seconds')}",
    ]
    report = Path(
        write_report(
            f"Injection {config.name}",
            header,
            [section],
            str(record),
            "reanalysis.md" if reanalysis else "report.md",
        )
    )

    return [plot, report]


async def run_drive(
    config: ExperimentConfig,
    dry_run: bool = False,
    panda: Connection | None = None,
    shadow_lqr: bool = False,
    close_lqr: bool = False,
    lqr_watchdog: bool = True,
    stop: asyncio.Event | None = None,
    arm: ArmAxes | None = None,
    read_ck3m: Any = None,
    echo: Callable[[str], None] = lambda _line: None,
) -> list[Path]:
    """
    Play each axis's trajectory through the PID loop and report the tracking.

    With a CK3M named in the config, a real run first checks it as the other
    runs do (each driven axis's pass-through running at Kp 1, the servo fast
    enough), arming the driven axes first with 'arm' (--arm); a killed motor
    otherwise stops the run before anything is written.

    Unlike a recon, the stage is driven closed-loop: PGEN feeds the setpoint,
    the PID block follows it, and the record is the following error rather
    than a frequency response. With 'close_lqr' the LQR drives instead of the
    PID, on the same trajectory, with the other LQR axes' setpoints at zero.
    """

    if shadow_lqr and close_lqr:
        raise ValueError("Shadow the LQR or close the loop with it, not both")
    if not lqr_watchdog and not close_lqr:
        raise ValueError("Only a closed-loop LQR run has a watchdog to disarm")

    # Build everything first: a config that cannot run must not leave an
    # empty run directory behind with 'latest' pointing at it.
    for axis in config.axes:
        build_drive(config, axis)
    if shadow_lqr or close_lqr:
        config.rig.require_lqr()
    if close_lqr:
        if len(config.axes) != 1:
            raise ValueError(
                "A closed-loop LQR run drives one axis; the config names "
                f"{', '.join(config.axes)}"
            )
        config.rig.axis(config.axes[0]).require_encoder_out()

    if config.ck3m is not None and not dry_run:
        from janus_motus.ck3m import read_values
        from janus_motus.profile import PreflightError, check_ck3m

        if arm is not None:
            armed, refused = await arm(config.axes)
            for line in armed:
                echo(line)
            if refused:
                raise PreflightError(refused)
        checks = await check_ck3m(
            config.ck3m,
            config.axes,
            config.rig.drive_rate_hz,
            read_ck3m if read_ck3m is not None else read_values,
        )
        for line in checks.lines:
            echo(line)
        if checks.problems:
            raise PreflightError(checks.problems)

    record = config.new_run_dir()
    written = write_drive_preview(config, record)
    if dry_run:
        return written

    sections: list[dict[str, Any]] = []
    gains: dict[str, str] = {}
    stopped_after = ""
    owns_panda = panda is None
    connection = panda if panda is not None else Panda(config.rig.panda_address)

    # A closed-loop LQR run with a CK3M named: a watchdog trip (or a failed
    # run) kills its motors first, over a session held open for the run.
    killer = None
    if close_lqr and config.ck3m is not None:
        from janus_motus.ck3m_motors import Ck3mKill

        killer = Ck3mKill(config.ck3m)
    if owns_panda:
        await connection.__aenter__()  # type: ignore[attr-defined]
    try:
        if killer is not None:
            await killer.__aenter__()
        for axis in config.axes:
            built = build_drive(config, axis)
            h5 = record / f"{axis}_trajectory.h5"
            _, gains = await run_trajectory_capture(
                connection,
                config.rig,
                built.table,
                str(h5),
                shadow_lqr=shadow_lqr,
                close_lqr=close_lqr,
                lqr_watchdog=lqr_watchdog,
                stop=stop,
                trip_kill=killer,
            )
            stopped = stop is not None and stop.is_set()
            output_limit = drive_output_limit(config, str(h5))

            error = analyse_drive(config, axis, str(h5))
            link, down = link_state(config, axis, str(h5), error.sample_rate)
            plot = record / f"{axis}_following.svg"
            plotting.save_following(
                str(plot),
                error.setpoint,
                error.position,
                error.error,
                error.sample_rate,
                f"{axis} trajectory following",
                output=error.output,
                output_limit=output_limit,
                link_down=down,
            )
            sections.append(
                following_section(
                    axis,
                    error,
                    [str(h5), str(plot)],
                    output_limit,
                    # A run stopped early may not reach the window: the
                    # whole capture, then.
                    None if stopped else config.window,
                    link,
                    config.rig.nm_per_count,
                    config.rig.setpoint_counts(),
                    capture_scale(config, axis, str(h5)),
                )
            )
            shadow = lqr_shadow_section(config, str(h5))
            if shadow is not None:
                sections.append(shadow)
            written.extend([h5, plot])
            if stopped:
                stopped_after = f"{axis}, {error.duration:.3f} s into its capture"
                break
    finally:
        if killer is not None:
            await killer.__aexit__(None, None, None)
        if owns_panda:
            await connection.__aexit__(None, None, None)  # type: ignore[attr-defined]

    pid = config.rig.require_pid()
    loop = (
        f"Loop: {pid.block} at {pid.rate_hz:g} Hz "
        f"({pid.setpoint_source} -> {pid.feedback_source})"
    )
    if close_lqr:
        loop = (
            f"Loop: {config.rig.require_lqr().block}, closed loop on the same "
            f"trajectory ({pid.block} held in reset; its gains below are unused)"
        )
    header = [
        f"Rig: {config.rig.name} at {config.rig.panda_address}",
        loop,
        f"Capture rate: {config.rig.sample_rate_hz:g} Hz",
        f"Axes: {', '.join(config.axes)}",
        f"Run: {datetime.now(UTC).isoformat(timespec='seconds')}",
        f"Gains as read back: {gains}",
    ]
    if stopped_after:
        header.append(
            f"WARNING: STOPPED BY THE OPERATOR (Ctrl-C) on {stopped_after}; "
            "stats are over the whole capture, not the configured window"
        )

    written.append(
        Path(write_report(f"Drive {config.name}", header, sections, str(record)))
    )

    return written


def lqr_shadow_section(config: ExperimentConfig, h5_path: str) -> dict[str, Any] | None:
    """
    What the LQR did in shadow: whether gains streamed, whether its inputs
    were what was intended, and the range of its outputs.
    """

    import h5py

    from janus_motus.following import dataset_names

    record = load_lqr_shadow(h5_path)
    if record is None:
        return None

    rig = config.rig
    lqr = rig.require_lqr()
    notes = gain_streaming_notes(until_reset(record))

    # Holds were recorded in counts from this version on; earlier shadow runs
    # (the one that fed nm by mistake) recorded nm.
    in_counts = record.get("holds_units") == "counts"
    # Runs before 2026-10-07 referenced the driven axis to its start; the
    # PID's setpoint is absolute, so those saw a constant false error.
    absolute = record.get("setpoint_reference") == "absolute"
    holds = [int(h) for h in record.get("holds", [])]
    names = [a.name for a in rig.axes]
    driven = int(record.get("driven", 0))
    closed = bool(record.get("closed"))
    if closed:
        notes.append(
            f"Setpoints (counts): {names[driven]} the PID's absolute trajectory "
            f"on {lqr.pgen}; "
            + ", ".join(n for i, n in enumerate(names) if i != driven)
            + " ZERO"
        )
        notes.extend(closed_loop_notes(record))
    elif in_counts and absolute:
        notes.append(
            f"Setpoints (counts): {names[driven]} the PID's absolute trajectory "
            f"on {lqr.pgen}; "
            + ", ".join(
                f"{n} held at its start {h:,} ({h * rig.nm_per_count:,.0f} nm)"
                for i, (n, h) in enumerate(zip(names, holds, strict=False))
                if i != driven
            )
        )
    elif in_counts:
        start = holds[driven] if driven < len(holds) else 0
        notes.append(
            f"WARNING: this shadow run referenced {names[driven]}'s setpoint to "
            f"its start ({start:,} counts, {start * rig.nm_per_count:,.0f} nm), "
            "but the PID's is absolute and pulls the stage onto it; the LQR saw "
            "that offset as a constant tracking error."
        )
    else:
        notes.append(
            "WARNING: this shadow run fed the LQR setpoints in nm, which it "
            "scales by 0.256 again; its outputs do not describe tracking."
        )

    def read(f: Any, field: str) -> NDArray[np.float64] | None:
        for name in dataset_names(field):
            if name in f:
                return np.asarray(f[name], np.float64)[1:]
        return None

    with h5py.File(h5_path, "r") as f:
        outputs = [read(f, o) for o in lqr.outputs(len(rig.axes))]
        cmd = read(f, rig.command_source)
        counts = read(f, f"{lqr.pgen}.OUT")

    notes.append("")
    if in_counts and counts is not None and cmd is not None:
        n = min(counts.size, cmd.size)
        expected = np.round(cmd[:n] * rig.setpoint_counts())
        off = int(np.count_nonzero(counts[:n] != expected))
        notes.append(
            f"{lqr.pgen} in lockstep with {rig.pgen_block} (x 1000/256): "
            + ("every sample" if off == 0 else f"WARNING: {off:,} samples differ")
        )

    for i, u in enumerate(outputs):
        if u is None:
            notes.append(f"U{i}: not captured")
            continue
        line = f"U{i}: {u.min():,.0f} .. {u.max():,.0f}"
        if lqr.output_range is not None:
            lo, hi = lqr.output_range
            railed = float(np.mean((u <= lo) | (u >= hi)))
            line += f", at its {lo}/{hi} rails {100 * railed:.1f}% of the run"
        notes.append(line)

    title = "LQR (closed loop)" if closed else "LQR shadow"
    return {"title": title, "notes": notes, "table": [], "plots": []}


def until_reset(record: dict[str, Any]) -> dict[str, Any]:
    """
    A closed-loop record's GEN timeline up to the LQR being reset.

    Handing back resets the LQR, and INIT resets GEN to 0. Records from the
    first closed-loop run kept polling after that, and the drop would read as
    a 16-bit wrap: ~65,000 commits that never happened.
    """

    if not record.get("closed"):
        return record
    gen = record.get("gen", [])
    for i in range(1, len(gen)):
        if int(gen[i][-1]) < int(gen[i - 1][-1]):
            return record | {"gen": gen[:i]}

    return record


def closed_loop_notes(record: dict[str, Any]) -> list[str]:
    """
    How the LQR took over, what the watchdog saw, and how it let go.
    """

    report = record.get("report", "?")
    notes = [f"Drove {report}.VAL (normally {record.get('report_source', '?')})"]
    handover = record.get("handover")
    if handover is None:
        notes.append("WARNING: the LQR never took over; the run did not drive it")
    else:
        at = record.get("handed_over_at")
        if at is not None and float(at) <= 0.0:
            notes.append(
                f"Switched in {-1000 * float(at):.1f} ms before release, while the "
                "LQR read 0: it took over at the release, where U leaves 0 in "
                "the capture"
            )
            notes.append(f"First U the watchdog saw: {float(handover):,.0f} counts")
        else:
            notes.append(
                f"Took over with U = {float(handover):,.0f} counts "
                "(the reset PID reports 0)"
            )
        if at is not None and float(at) > 0.0:
            notes.append(
                f"Switch landed {1000 * float(at):.1f} ms after release (the LQR "
                "ran unconnected until then: control-port round trips)"
            )

    watch: dict[str, Any] = record.get("watch") or {}
    notes.append(
        f"Watchdog: {int(watch.get('polls', 0)):,} polls, largest following error "
        f"{float(watch.get('max_error', 0.0)):,.0f} nm, largest |U| "
        f"{float(watch.get('max_output', 0.0)):,.0f}"
    )
    armed = bool(watch.get("armed", True))
    if not armed:
        notes.append(
            "WARNING: WATCHDOG DISARMED (--no-watchdog): it only recorded; "
            "nothing handed back until the run ended or was stopped"
        )
    if watch.get("trip") and not armed:
        notes.append(
            f"Would have tripped {float(watch.get('tripped_at') or 0):.3f} s "
            f"after release: {watch['trip']}"
        )
    elif watch.get("trip"):
        notes.append(
            f"WARNING: WATCHDOG TRIPPED {float(watch.get('tripped_at') or 0):.3f} s "
            f"after release: {watch['trip']}. The report went back to the reset "
            "PID there; the capture after that is the stage left holding."
        )
    back = f"Handed back: {record.get('handed_back') or 'not recorded'}"
    if record.get("handed_back_at") is not None:
        back += f", {1000 * float(record['handed_back_at']):.1f} ms after release"
    notes.append(back)

    return notes


# GEN is a 16-bit counter of committed gain sets, reset by INIT.
GEN_WRAP = 1 << 16
# A GEN read slower than this is the server stalling (it was 0.6-1.9 s while
# the bridge starved the control port's threads); healthy reads take ~1 ms.
SLOW_ANSWER_S = 0.1


def gain_streaming_notes(record: dict[str, Any]) -> list[str]:
    """
    Read the GEN timeline polled through the run: did the bridge publish,
    from when, how fast, and with what gaps?

    Samples are close enough (<= 50 ms) that a 16-bit wrap between two of
    them is impossible at 10 kHz, so differences are unwrapped mod 2^16.
    Each sample is timed when its read was sent; records from 2026-10-07 on
    also time the answer, so a server slow to answer is reported as that.
    """

    entries = [[float(x) for x in e] for e in record.get("gen", [])]
    raw = [(e[0], int(e[-1])) for e in entries]
    samples = [(t, g) for t, g in raw if t >= 0]
    waits = [e[1] - e[0] for e in entries if len(e) == 3]
    lines: list[str] = []
    # Records from before GEN was polled hold only a few early samples plus
    # one end-of-run reading timed -1. That reading still counts commits.
    untimed_end = [g for t, g in raw if t < 0]
    if untimed_end and samples:
        total = (untimed_end[-1] - samples[0][1]) % GEN_WRAP
        lines.append(
            (
                f"Gain streaming: YES. GEN went from {samples[0][1]} to "
                f"{untimed_end[-1]:,} by the end of the run (at least {total:,} "
                f"commits); none in the first {samples[-1][0] * 1000:.0f} ms"
            )
            if total
            else f"Gain streaming: NO. GEN still {untimed_end[-1]} at the run's end"
        )
        samples = []
    if len(samples) >= 2:
        steps = [
            (b - a) % GEN_WRAP
            for (_, a), (_, b) in zip(samples, samples[1:], strict=False)
        ]
        total = sum(steps)
        span = samples[-1][0] - samples[0][0]
        if total == 0:
            lines.append(
                f"Gain streaming: NO. GEN stayed at {samples[0][1]} for the whole "
                f"{span:.2f} s the LQR was released, so the bridge published "
                "nothing and K stayed as it was. Check the PandA server journal "
                "(journalctl -u panda-server) for 'LQR bridge:' lines."
            )
        else:
            first = next(i for i, st in enumerate(steps) if st)
            onset = samples[first + 1][0]
            gaps: list[float] = []
            last = samples[first + 1][0]
            for (t, _), st in zip(
                samples[first + 2 :], steps[first + 1 :], strict=False
            ):
                if st:
                    gaps.append(t - last)
                    last = t
            active = samples[-1][0] - onset
            lines.append(
                f"Gain streaming: YES. {total:,} commits over {span:.2f} s"
                + (f" (~{total / active:,.0f}/s once running)" if active > 0 else "")
            )
            lines.append(
                f"  first commit seen {onset * 1000:.0f} ms after release"
                + (
                    f"; longest gap after that {max(gaps) * 1000:.0f} ms"
                    if gaps
                    else ""
                )
            )
    if waits:
        waits.sort()
        slow = sum(w > SLOW_ANSWER_S for w in waits)
        lines.append(
            f"  GEN reads answered in {1000 * waits[len(waits) // 2]:.1f} ms median, "
            f"{1000 * waits[-1]:.0f} ms worst"
            + (
                f"; WARNING: {slow} took over {1000 * SLOW_ANSWER_S:.0f} ms, so gaps "
                "may be the server stalling, not the bridge"
                if slow
                else ""
            )
        )
    status = record.get("export_status")
    if status is not None:
        bits = int(status)
        flags = [n for b, n in ((1, "busy"), (2, "error"), (4, "overrun")) if bits & b]
        lines.append(
            f"EXPORT_STATUS at the end: {bits:#x}"
            + (f" ({', '.join(flags)})" if flags else " (clean)")
        )
    return lines


# Longest noise capture: PGEN's table holds 1,048,576 rows on this image.
NOISE_MAX_ROWS = 1_048_576


async def run_noise(
    config: ExperimentConfig,
    duration: float,
    hold: bool = False,
    label: str = "",
    settle: float = 1.0,
    panda: Connection | None = None,
) -> list[Path]:
    """
    Capture every encoder for 'duration' seconds with nothing driven.

    PGEN plays zeros only to time the capture. With 'hold' False the PID stays
    in reset (the loop open, as janus leaves it between runs); with 'hold' it
    is released onto that zero setpoint, a closed-loop hold. Whether the
    amplifier is on is the operator's, and goes in 'label'.
    """

    rig = config.rig
    pid = rig.require_pid()
    rows = round(duration * rig.pgen_rate_hz)
    if duration <= settle:
        raise ValueError(f"A {duration:g} s capture leaves nothing after {settle:g} s")
    if rows > NOISE_MAX_ROWS:
        raise ValueError(
            f"{duration:g} s at {rig.pgen_rate_hz:g} Hz is {rows:,} PGEN rows; "
            f"the table holds {NOISE_MAX_ROWS:,}"
        )

    record = config.new_run_dir()
    h5 = record / "noise.h5"
    owns_panda = panda is None
    connection = panda if panda is not None else Panda(rig.panda_address)

    if owns_panda:
        await connection.__aenter__()  # type: ignore[attr-defined]
    try:
        _, gains = await run_trajectory_capture(
            connection, rig, ["0"] * rows, str(h5), release_loop=hold
        )
    finally:
        if owns_panda:
            await connection.__aexit__(None, None, None)  # type: ignore[attr-defined]

    sections, plot = noise_sections(config, str(h5), hold, settle)
    condition = (
        f"closed-loop hold: {pid.block} released onto a constant 0 setpoint"
        if hold
        else f"loop open: {pid.block} held in reset (INIT = ONE) throughout"
    )
    header = [
        f"Rig: {rig.name} at {rig.panda_address}",
        f"Condition: {condition}",
        *([f"Label: {label}"] if label else []),
        f"Capture: {duration:g} s at {rig.sample_rate_hz:g} Hz, stats from "
        f"{settle:g} s",
        f"Run: {datetime.now(UTC).isoformat(timespec='seconds')}",
        *([f"Gains as read back: {gains}"] if hold else []),
    ]
    report = Path(write_report("Noise floor", header, sections, str(record)))

    return [h5, plot, report]


def noise_sections(
    config: ExperimentConfig, h5_path: str, hold: bool, settle: float = 1.0
) -> tuple[list[dict[str, Any]], Path]:
    """
    One report section per encoder, against the CK3M report's Tables 1 and 2.
    """

    rig = config.rig
    pid = rig.require_pid()
    record = Path(h5_path).parent
    positions: dict[str, NDArray[np.float64]] = {}
    spectra: dict[str, tuple[NDArray[np.float64], NDArray[np.float64]]] = {}
    sections: list[dict[str, Any]] = []
    rate = float("nan")
    output: NDArray[np.float64] | None = None

    for axis in rig.axis_names:
        _, raw, output, rate = load_drive_capture(
            h5_path,
            rig.command_source,
            rig.axis(axis).encoder,
            "PCAP.TS_START",
            output_field=pid.output_field,
        )
        nm = raw * rig.nm_per_count / capture_scale(config, axis, h5_path)
        first = int(round(settle * rate))
        position = nm[first:]
        positions[axis] = position
        spectra[axis] = nz.amplitude_spectrum(position, rate)

        notes = [
            f"Mean position {float(np.mean(position)):,.1f} nm; min and max "
            "below are about the mean, as the report's tables are",
            *(st.line() for st in nz.stats_at_rates(position, rate)),
            "Strongest lines: "
            + ", ".join(
                f"{f:.1f} Hz ({a:.1f} nm)"
                for f, a in nz.strongest_lines(*spectra[axis])
            ),
        ]
        for name, table in (
            ("CK3M amp off (Table 1)", nz.CK3M_AMP_OFF),
            ("CK3M amp on, zero command (Table 2)", nz.CK3M_AMP_ON),
        ):
            if axis in table:
                std, lo, hi, span = table[axis]
                notes.append(
                    f"{name}: std {std:.3f}, min {lo:.3f}, max {hi:.3f}, "
                    f"span {span:.3f} nm"
                )
        # Scale is per encoder; the link lines cover every axis, so they are
        # given once, under the first.
        link, _ = link_state(config, axis, h5_path, rate)
        scale_lines = scale_notes(config, axis, h5_path)
        link_lines = link[len(scale_lines) :]
        notes.extend(["", *scale_lines, *([] if sections else link_lines)])
        sections.append({"title": f"{axis} - noise floor", "notes": notes})

    if output is not None and output.size:
        moved = float(np.ptp(output))
        sections[0]["notes"].insert(
            0,
            f"{pid.output_field} over the capture: {float(np.min(output)):.0f} "
            f"to {float(np.max(output)):.0f}"
            + ("" if hold or moved == 0.0 else " (WARNING: moved while held in reset)"),
        )

    plot = record / "noise.svg"
    plotting.save_noise(
        str(plot),
        positions,
        rate,
        spectra,
        f"{config.name}: {'closed-loop hold' if hold else 'loop open'}",
    )
    sections[0]["plots"] = [h5_path, str(plot)]

    return sections, plot
