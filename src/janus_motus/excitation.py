"""
Open-loop excitation waveforms for system identification.

A logarithmic sine chirp and a low-crest (sweep-phased) periodic multisine.
All amplitudes are in DAC counts.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np
from numpy.typing import NDArray

# Signed 32-bit range of the PGEN table words.
INT32_MAX = 2**31 - 1
INT32_MIN = -(2**31)

# Progressive clipping schedule for the crest minimiser.
# the clip level starts loose and tightens toward the floor
# (in rms units) as the phases settle.
_CLIP_START = 2.5
_CLIP_FLOOR = 1.4
_CLIP_DECAY = 0.9

Array = NDArray[np.float64]


def log_chirp(
    sample_rate: float,
    duration: float,
    f_start: float,
    f_end: float,
) -> Array:
    """
    Logarithmic sine sweep from f_start to f_end.

    Sweep spends equal time per octave, so it probes low decades as
    densely as the high ones.
    """

    if f_start <= 0.0 or f_end <= 0.0:
        raise ValueError("Chirp frequencies must be positive!")
    if duration <= 0.0:
        raise ValueError("Chirp duration must be positive!")

    n = int(round(duration * sample_rate))
    t = np.arange(n) / sample_rate

    ratio = f_end / f_start
    k = duration / np.log(ratio)
    phase = 2.0 * np.pi * f_start * k * (np.power(ratio, t / duration) - 1.0)

    return np.sin(phase)


def sweep_phases(freqs: Array, resolution: float) -> Array:
    """
    Low-crest phases quadratic in frequency (a swept-sine phase law).
    """

    bins = np.round(np.asarray(freqs) / resolution)
    n_max = float(bins.max()) if bins.size else 1.0

    return np.pi * bins**2 / max(n_max, 1.0)


def log_spaced_lines(
    f_start: float,
    f_end: float,
    count: int,
    resolution: float,
) -> Array:
    """
    Log-spaced excitation frequencies on the DFT grid.

    The resolution is the grid spacing (1 / period).
    Every returned frequency is an integer multiple,
    so each line lands in exactly one DFT bin and
    the multisine is periodic.

    Collisions after snapping are removed,
    so the count returned may be slightly below 'count'.
    """

    if not 0.0 < f_start < f_end:
        raise ValueError("Need 0 < f_start < f_end")
    if resolution <= 0.0:
        raise ValueError("Resolution must be positive!")

    ideal = np.geomspace(f_start, f_end, count)
    bins = np.round(ideal / resolution).astype(np.int64)
    bins = np.unique(bins[bins > 0])

    return bins.astype(np.float64) * resolution


def optimise_phases(
    sample_rate: float,
    period: float,
    freqs: Array,
    iterations: int = 40,
) -> Array:
    """
    Crest-minimising phases for an arbitrary line set.
    """

    resolution = 1.0 / period
    bins = np.round(np.asarray(freqs) / resolution).astype(np.int64)
    phases = sweep_phases(freqs, resolution)
    clip = _CLIP_START

    for _ in range(iterations):
        x = multisine(sample_rate, period, freqs, phases=phases)

        rms = float(np.sqrt(np.mean(x**2)))
        if rms == 0.0:
            break

        clipped = np.clip(x, -clip * rms, clip * rms)
        spectrum = np.fft.rfft(clipped)
        phases = np.angle(spectrum[bins]).astype(np.float64)
        clip = max(_CLIP_FLOOR, clip * _CLIP_DECAY)

    return phases


def multisine(
    sample_rate: float,
    period: float,
    freqs: Array,
    phases: Array | None = None,
    amplitudes: Array | None = None,
) -> Array:
    """
    One period of a multisine summed from the given lines.
    The output is not normalised!
    """

    n = int(round(period * sample_rate))
    t = np.arange(n) / sample_rate

    if phases is None:
        phases = sweep_phases(freqs, 1.0 / period)

    if amplitudes is None:
        amplitudes = np.ones(len(freqs))

    if not (len(freqs) == len(phases) == len(amplitudes)):
        raise ValueError("freqs, phases and amplitudes must match in length!")

    out = np.zeros(n)

    for f, a, p in zip(freqs, amplitudes, phases, strict=True):
        out += a * np.cos(2.0 * np.pi * f * t + p)

    return out


def pre_emphasis(freqs: Array, slope_db_oct: float, pivot: float) -> Array:
    """
    Per-line amplitude weights rising on a dB octave slope above pivot.

    Compensates a mechanical roll-off so the driven motion stays measurable
    across the band without the low frequencies dominating.
    """

    octaves = np.log2(np.maximum(freqs, 1e-9) / pivot)
    weights = np.power(10.0, (slope_db_oct * octaves) / 20.0)

    return weights / np.max(weights)


def crest_factor(x: Array) -> float:
    """
    Peak amplitude divided by rms: the multiplier from power to peak.
    """

    rms = float(np.sqrt(np.mean(x**2)))
    if rms == 0.0:
        return 0.0

    return float(np.max(np.abs(x)) / rms)


@dataclass(frozen=True)
class ScaledWaveform:
    """
    A waveform scaled to a peak amplitude, with its safety metrics.
    """

    samples: Array
    peak: float
    envelope: float
    crest_factor: float

    @property
    def headroom_fraction(self) -> float:
        """
        Peak as a fraction of the safe envelope.
        """

        return self.peak / self.envelope if self.envelope > 0 else float("inf")


def scale_to_envelope(
        shape: Array,
        envelope: float,
        fraction: float
    ) -> ScaledWaveform:
    """
    Scale a shape so its peak sits at some fraction of the safe envelope.
    - The envelope is the largest safe DAC magnitude (counts).
    - The fraction' in (0, 1] is the requested peak as a fraction of it.
    """

    if envelope <= 0.0:
        raise ValueError("Envelope must be positive!")
    if not 0.0 < fraction <= 1.0:
        raise ValueError(f"Fraction must be in (0, 1]! (got {fraction})")

    peak = float(np.max(np.abs(shape)))
    if peak == 0.0:
        raise ValueError("Cannot scale a zero waveform!")

    target = fraction * envelope
    samples = shape * (target / peak)
    actual = float(np.max(np.abs(samples)))

    if actual > envelope * (1.0 + 1e-9):
        raise ValueError(
            f"Peak {actual:.1f} exceeds safe envelope {envelope:.1f}!"
        )

    return ScaledWaveform(samples, actual, envelope, crest_factor(samples))


def to_pgen_table(waveform: ScaledWaveform) -> list[str]:
    """
    Encode a scaled waveform as PGEN's signed-32-bit decimal-string table.
    """

    rounded = np.round(waveform.samples).astype(np.int64)
    if rounded.min() < INT32_MIN or rounded.max() > INT32_MAX:
        raise ValueError("Waveform exceeds the signed 32-bit PGEN range!")

    return [str(int(v)) for v in rounded]
