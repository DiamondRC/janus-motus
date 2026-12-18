"""
Headless plotting for excitation previews and frequency responses.
"""

# matplotlib's typing is incomplete,
# so the unknown-member checks are relaxed:
#
# pyright: reportUnknownMemberType=false, reportUnknownVariableType=false
# pyright: reportMissingModuleSource=false

from __future__ import annotations

from typing import Any

import matplotlib
import matplotlib.pyplot as plt
import numpy as np
from numpy.typing import NDArray

Array = NDArray[np.float64]


def _agg_pyplot() -> Any:
    """
    Return pyplot bound to the Agg backend.
    """

    matplotlib.use("Agg")

    return plt


def style_axis(ax: Any) -> None:
    """
    Apply the shared grid style to an axis.
    """

    ax.minorticks_on()
    ax.grid(which="major", alpha=0.4, lw=0.7)
    ax.grid(which="minor", alpha=0.15, lw=0.4)


def shade_dropouts(ax: Any, t: Array, down: NDArray[np.bool_] | None) -> None:
    """
    Shade the spans where the encoder link was down.

    Motion drawn across one of these is the PandA holding a stale reading,
    not the stage, so it is marked rather than left to be read as tracking.
    """

    if down is None or not down.any():
        return

    n = min(len(t), len(down))
    edges = np.diff(np.concatenate([[0], down[:n].astype(np.int8), [0]]))
    starts, ends = np.flatnonzero(edges == 1), np.flatnonzero(edges == -1)
    for i, (a, b) in enumerate(zip(starts, ends, strict=True)):
        ax.axvspan(
            t[a],
            t[min(b, n - 1)],
            color="C3",
            alpha=0.15,
            lw=0,
            label="encoder link down" if i == 0 else None,
        )


def save_excitation_preview(
    path: str,
    period_samples: Array,
    sample_rate: float,
    freqs: Array,
    peak: float,
    envelope: float,
    crest: float,
    title: str,
) -> str:
    """
    Save the excitation preview for inspection before execution.
    """

    plt = _agg_pyplot()
    fig, (ax_t, ax_f) = plt.subplots(2, 1, figsize=(9.0, 6.0))

    t = np.arange(len(period_samples)) / sample_rate
    ax_t.plot(t, period_samples, color="C0", lw=0.8)
    ax_t.axhline(envelope, color="C3", ls="--", lw=0.8, label="Safe Envelope")
    ax_t.axhline(-envelope, color="C3", ls="--", lw=0.8)
    ax_t.set_xlabel("Time (s)")
    ax_t.set_ylabel("DAC command (counts)")
    headroom = 100.0 * peak / envelope if envelope > 0 else float("inf")
    ax_t.set_title(
        f"{title}  |  peak {peak:.0f}/{envelope:.0f} counts "
        f"({headroom:.0f}% of envelope), crest {crest:.2f}"
    )
    ax_t.legend(fontsize=8)
    style_axis(ax_t)

    spectrum = np.abs(np.fft.rfft(period_samples))
    spec_freqs = np.fft.rfftfreq(len(period_samples), 1.0 / sample_rate)
    ax_f.semilogx(spec_freqs[1:], spectrum[1:], color="C0", lw=0.6, alpha=0.5)
    line_bins = np.round(freqs * len(period_samples) / sample_rate).astype(int)
    ax_f.scatter(
        spec_freqs[line_bins],
        spectrum[line_bins],
        s=12,
        color="C1",
        zorder=3,
        label=f"{len(freqs)} excited lines",
    )
    ax_f.set_xlabel("Frequency (Hz)")
    ax_f.set_ylabel("|command| (counts)")
    ax_f.legend(fontsize=8)
    style_axis(ax_f)

    fig.tight_layout()
    fig.savefig(path, format="svg")
    plt.close(fig)

    return path


def save_frf(
    path: str,
    freqs: Array,
    gain: Array,
    phase_deg: Array,
    coherence: Array,
    title: str,
) -> str:
    """
    Save a Bode plot (gain, phase, coherence) of an estimated response.
    """

    plt = _agg_pyplot()
    fig, (ax_g, ax_p, ax_c) = plt.subplots(3, 1, figsize=(9.0, 8.0), sharex=True)

    ax_g.loglog(freqs, gain, color="C0", marker=".", ms=4, lw=0.8)
    ax_g.set_ylabel("Gain (nm/count)")
    ax_g.set_title(title)
    style_axis(ax_g)

    ax_p.semilogx(freqs, phase_deg, color="C0", marker=".", ms=4, lw=0.8)
    ax_p.set_ylabel("Phase (deg)")
    style_axis(ax_p)

    ax_c.semilogx(freqs, coherence, color="C0", marker=".", ms=4, lw=0.8)
    ax_c.set_ylim(0.0, 1.05)
    ax_c.set_ylabel("Coherence")
    ax_c.set_xlabel("Frequency (Hz)")
    style_axis(ax_c)

    fig.tight_layout()
    fig.savefig(path, format="svg")
    plt.close(fig)

    return path


def save_stitched(
    path: str,
    freqs: Array,
    gain: Array,
    phase_deg: Array,
    snr_db: Array,
    band: NDArray[np.int_],
    bands: list[str],
    seen_db: float,
    title: str,
) -> str:
    """
    Save a response stitched from several bands: gain, phase and SNR per
    line, coloured by the band each line was taken from. A line below
    'seen_db' is drawn hollow: it is in the table, but not measured.
    """

    plt = _agg_pyplot()
    fig, (ax_g, ax_p, ax_s) = plt.subplots(3, 1, figsize=(9.0, 8.5), sharex=True)
    seen = snr_db >= seen_db

    ax_g.loglog(freqs, gain, color="0.75", lw=0.6)
    ax_p.semilogx(freqs, phase_deg, color="0.75", lw=0.6)
    for i, name in enumerate(bands):
        for mask, face in ((band == i) & seen, f"C{i}"), ((band == i) & ~seen, "none"):
            if not mask.any():
                continue
            style = {"marker": "o", "ms": 3.5, "lw": 0, "mec": f"C{i}", "mfc": face}
            label = name if face != "none" else None
            ax_g.loglog(freqs[mask], gain[mask], label=label, **style)
            ax_p.semilogx(freqs[mask], phase_deg[mask], **style)
            ax_s.semilogx(freqs[mask], snr_db[mask], **style)

    ax_g.set_ylabel("Gain (nm/count)")
    ax_g.set_title(title)
    if ax_g.get_legend_handles_labels()[1]:  # none when no line was seen
        ax_g.legend(loc="best", fontsize=8)
    style_axis(ax_g)
    ax_p.set_ylabel("Phase (deg)")
    style_axis(ax_p)
    ax_s.axhline(seen_db, color="k", lw=0.8, ls="--")
    ax_s.set_ylabel("SNR (dB)")
    ax_s.set_xlabel("Frequency (Hz)")
    style_axis(ax_s)

    fig.tight_layout()
    fig.savefig(path, format="svg")
    plt.close(fig)

    return path


def save_bla(
    path: str,
    freqs: Array,
    gain: Array,
    noise_db: Array,
    distortion_db: Array,
    detected: NDArray[np.bool_],
    title: str,
    band: NDArray[np.int_] | None = None,
    bands: list[str] | None = None,
) -> str:
    """
    Save a best linear approximation with what scatters it: its gain, and
    the noise and nonlinear distortion levels as one phase set sees them, in
    dB relative to the response (bottom). Distortion indistinguishable from
    noise is drawn hollow. 'band' colours the lines by source band.
    """

    plt = _agg_pyplot()
    fig, (ax_g, ax_l) = plt.subplots(2, 1, figsize=(9.0, 7.0), sharex=True)

    ax_g.loglog(freqs, gain, color="C0", marker=".", ms=4, lw=0.8)
    ax_g.set_ylabel("BLA gain (nm/count)")
    ax_g.set_title(title)
    style_axis(ax_g)

    ax_l.semilogx(freqs, noise_db, color="0.5", marker=".", ms=3, lw=0.6, label="noise")
    groups = [(np.ones(freqs.size, bool), "C3", "nonlinear distortion")]
    if band is not None and bands is not None:
        groups = [
            (band == i, f"C{i + 1}", f"distortion ({b})") for i, b in enumerate(bands)
        ]
    for mask, colour, label in groups:
        for on, face, lab in (
            (mask & detected, colour, label),
            (mask & ~detected, "none", None),
        ):
            if on.any():
                ax_l.semilogx(
                    freqs[on],
                    distortion_db[on],
                    marker="o",
                    ms=3.5,
                    lw=0,
                    mec=colour,
                    mfc=face,
                    label=lab,
                )
    ax_l.set_ylabel("Level re response (dB)")
    ax_l.set_xlabel("Frequency (Hz)")
    ax_l.set_ylim(
        bottom=max(-90.0, float(np.nanmin(noise_db)) - 10.0) if noise_db.size else None
    )
    ax_l.legend(loc="best", fontsize=8)
    style_axis(ax_l)

    fig.tight_layout()
    fig.savefig(path, format="svg")
    plt.close(fig)

    return path


def save_line_check(
    path: str,
    design_freqs: Array,
    design_counts: Array,
    lines: dict[str, tuple[Array, Array, Array]],
    driven: str,
    seen_db: float,
) -> str:
    """
    Save whether each multisine line was commanded and seen.

    Top: each line's designed amplitude (after PGEN's hold) and what the
    captured command carried. Bottom: each axis's SNR per line, with the
    'seen' threshold.
    'lines' maps axis -> (freqs, command amplitude, SNR in dB).
    """

    plt = _agg_pyplot()
    fig, (ax_c, ax_s) = plt.subplots(2, 1, figsize=(9.0, 6.5), sharex=True)

    freqs, command, _ = lines[driven]
    ax_c.loglog(design_freqs, design_counts, color="0.6", lw=1.5, label="designed")
    ax_c.loglog(freqs, command, color="C0", marker=".", ms=4, lw=0, label="captured")
    ax_c.set_ylabel("Command per line (counts)")
    ax_c.set_title(f"Drive on {driven}: every line commanded and seen?")
    ax_c.legend(loc="best", fontsize=8)
    style_axis(ax_c)

    for i, (name, (f, _, snr)) in enumerate(lines.items()):
        ax_s.semilogx(f, snr, color=f"C{i}", marker=".", ms=4, lw=0.8, label=name)
    ax_s.axhline(seen_db, color="k", lw=0.8, ls="--", label=f"{seen_db:g} dB")
    ax_s.set_ylabel("Response SNR (dB)")
    ax_s.set_xlabel("Frequency (Hz)")
    ax_s.legend(loc="best", fontsize=8)
    style_axis(ax_s)

    fig.tight_layout()
    fig.savefig(path, format="svg")
    plt.close(fig)

    return path


def save_trajectory_preview(
    path: str,
    setpoint: Array,
    sample_rate: float,
    safe_travel: float,
    title: str,
) -> str:
    """
    Save a setpoint trajectory and its velocity for review before driving.

    Takes nanometres: the setpoint and the travel limit are converted with
    their own scales before they arrive, so the two lines are comparable.
    """

    plt = _agg_pyplot()
    fig, (ax_p, ax_v) = plt.subplots(2, 1, figsize=(9.0, 6.0), sharex=True)

    t = np.arange(len(setpoint)) / sample_rate
    ax_p.plot(t, setpoint, color="C0", lw=0.9, label="Setpoint")
    ax_p.axhline(safe_travel, color="C3", ls="--", lw=0.8, label="Safe travel")
    ax_p.axhline(-safe_travel, color="C3", ls="--", lw=0.8)
    ax_p.set_ylabel("Position (nm)")
    peak = float(np.max(np.abs(setpoint)))
    ax_p.set_title(
        f"{title}  |  peak {peak:,.1f}/{safe_travel:,.1f} nm "
        f"({100.0 * peak / safe_travel:.0f}% of travel)"
    )
    ax_p.legend(fontsize=8)
    style_axis(ax_p)

    velocity = np.diff(setpoint, prepend=setpoint[0]) * sample_rate
    ax_v.plot(t, velocity, color="C1", lw=0.8)
    ax_v.set_ylabel("Velocity (nm/s)")
    ax_v.set_xlabel("Time (s)")
    style_axis(ax_v)

    fig.tight_layout()
    fig.savefig(path, format="svg")
    plt.close(fig)

    return path


def save_following(
    path: str,
    setpoint: Array,
    position: Array,
    error: Array,
    sample_rate: float,
    title: str,
    output: Array | None = None,
    output_limit: float = 0.0,
    link_down: NDArray[np.bool_] | None = None,
) -> str:
    """
    Save a trajectory-following plot: commanded vs measured, and the error.

    Where the loop's output was captured it gets a third panel with its cap
    drawn on, because an error trace that is really saturation looks exactly
    like an error trace that is really bad tracking.
    """

    plt = _agg_pyplot()
    panels = 2 if output is None else 3
    ratios = [2, 1] if output is None else [2, 1, 1]
    fig, axes = plt.subplots(
        panels,
        1,
        figsize=(9.0, 6.0 if output is None else 7.5),
        sharex=True,
        height_ratios=ratios,
    )
    ax_t, ax_e = axes[0], axes[1]

    t = np.arange(len(setpoint)) / sample_rate
    # Both already in nm, each converted with its own scale: the setpoint and
    # the encoder are in different raw units.
    ax_t.plot(t, setpoint, color="C3", lw=1.0, label="Setpoint")
    ax_t.plot(t, position, color="C0", lw=0.7, label="Measured")
    ax_t.set_ylabel("Position (nm)")
    ax_t.set_title(title)
    ax_t.legend(fontsize=8)
    style_axis(ax_t)

    rms = float(np.sqrt(np.mean(error**2)))
    ax_e.plot(t, error, color="C2", lw=0.6)
    ax_e.axhline(rms, color="C3", ls="--", lw=0.8, label=f"RMS {rms:.3f} nm")
    ax_e.axhline(-rms, color="C3", ls="--", lw=0.8)
    ax_e.set_ylabel("Following error (nm)")
    ax_e.legend(fontsize=8)
    style_axis(ax_e)

    if output is None:
        ax_e.set_xlabel("Time (s)")
    else:
        ax_o = axes[2]
        ax_o.plot(t[: len(output)], output, color="C4", lw=0.6)
        if output_limit > 0.0:
            ax_o.axhline(
                output_limit,
                color="C3",
                ls="--",
                lw=0.8,
                label=f"cap {output_limit:.0f}",
            )
            ax_o.axhline(-output_limit, color="C3", ls="--", lw=0.8)
            ax_o.legend(fontsize=8)
        ax_o.set_ylabel("Loop output (counts)")
        ax_o.set_xlabel("Time (s)")
        style_axis(ax_o)

    for ax in axes:
        shade_dropouts(ax, t, link_down)
    if link_down is not None and link_down.any():
        ax_t.legend(fontsize=8)

    fig.tight_layout()
    fig.savefig(path, format="svg")
    plt.close(fig)

    return path


def save_injection(
    path: str,
    h5_path: str,
    command_field: str,
    encoder_field: str,
    nm_per_count: float,
    title: str,
    link_down: NDArray[np.bool_] | None = None,
) -> str:
    """
    Plot an injection test: what was injected against how the stage answered.
    """

    import h5py

    from janus_motus.following import dataset_names, resolve_dataset

    with h5py.File(h5_path, "r") as f:
        inj = np.asarray(f[resolve_dataset(f, command_field)], np.float64)[1:]
        pos = np.asarray(f[resolve_dataset(f, encoder_field)], np.float64)[1:]
        ts = None
        for name in dataset_names("PCAP.TS_START"):
            if name in f:
                ts = np.asarray(f[name], np.float64)[1:]
                break

    t = ts if ts is not None else np.arange(len(inj), dtype=np.float64)
    n = min(len(inj), len(pos), len(t))
    inj, pos, t = inj[:n], pos[:n], t[:n]

    plt = _agg_pyplot()
    fig, (ax_t, ax_x) = plt.subplots(1, 2, figsize=(11.0, 4.5))

    ax_t.plot(t, inj * nm_per_count, color="C3", lw=1.0, label="injected")
    ax_t.plot(t, (pos - pos[0]) * nm_per_count, color="C0", lw=0.7, label="stage")
    shade_dropouts(ax_t, t, link_down)
    ax_t.set_xlabel("Time (s)")
    ax_t.set_ylabel("Position (nm)")
    ax_t.set_title(title)
    ax_t.legend(fontsize=8)
    style_axis(ax_t)

    # A working path is a straight line here; a flat cloud means no response.
    # Rasterised: one SVG path per sample makes a 26 MB file.
    ax_x.plot(
        inj * nm_per_count,
        (pos - pos[0]) * nm_per_count,
        ".",
        ms=1,
        alpha=0.25,
        color="C0",
        rasterized=True,
    )
    if np.ptp(inj) > 0:
        slope, offset = np.polyfit(inj, pos - pos[0], 1)
        grid = np.linspace(float(inj.min()), float(inj.max()), 2)
        ax_x.plot(
            grid * nm_per_count,
            (slope * grid + offset) * nm_per_count,
            color="C3",
            lw=1.2,
            label=f"slope {slope:+.3f}",
        )
        ax_x.legend(fontsize=8)
    ax_x.set_xlabel("Injected (nm)")
    ax_x.set_ylabel("Stage response (nm)")
    ax_x.set_title("response (slope 1.0 = following)")
    style_axis(ax_x)

    fig.tight_layout()
    fig.savefig(path, format="svg")
    plt.close(fig)

    return path


def save_noise(
    path: str,
    positions: dict[str, Array],
    sample_rate: float,
    spectra: dict[str, tuple[Array, Array]],
    title: str,
    max_hz: float = 250.0,
) -> str:
    """
    Save a noise-floor plot: each axis about its mean, and its spectrum.

    Laid out as the CK3M report's Figures 2 and 3 (an axis per row), with the
    spectrum to 250 Hz as the report shows it.
    """

    plt = _agg_pyplot()
    rows = len(positions)
    fig, axes = plt.subplots(rows, 2, figsize=(11.0, 2.6 * rows), squeeze=False)

    for row, (axis, position) in enumerate(positions.items()):
        ax_t, ax_f = axes[row][0], axes[row][1]
        t = np.arange(position.size) / sample_rate
        centred = position - float(np.mean(position))
        ax_t.plot(t, centred, color="C0", lw=0.4)
        ax_t.set_ylabel(f"{axis} about mean (nm)")
        style_axis(ax_t)

        freqs, amplitude = spectra[axis]
        shown = freqs <= max_hz
        ax_f.plot(freqs[shown], amplitude[shown], color="C0", lw=0.7)
        ax_f.set_ylabel("Amplitude (nm)")
        style_axis(ax_f)

    axes[0][0].set_title(title)
    axes[0][1].set_title("Spectrum (Hann, single-sided)")
    axes[-1][0].set_xlabel("Time (s)")
    axes[-1][1].set_xlabel("Frequency (Hz)")

    fig.tight_layout()
    fig.savefig(path, format="svg")
    plt.close(fig)

    return path
