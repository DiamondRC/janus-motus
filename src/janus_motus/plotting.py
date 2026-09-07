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
    fig, (ax_g, ax_p, ax_c) = plt.subplots(
        3, 1, figsize=(9.0, 8.0), sharex=True
    )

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
