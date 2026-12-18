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
# Rows one PGEN table can hold: a single DMA buffer, 2^10 pages of 1024
# words ("TABLE long 2^10 8" in the board's registers file). Longer needs
# PGEN's streaming mode, which janus does not use.
PGEN_TABLE_ROWS = 1 << 20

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


def octave_grid_lines(
    f_start: float, f_end: float, per_octave: float, resolution: float
) -> Array:
    """
    The lines of one shared log grid, 2^(k / per_octave) Hz, that fall in
    f_start..f_end, snapped to the DFT grid (resolution, 1 / period).

    Anchored at 1 Hz rather than at f_start, so two bands with the same
    density share every line where they overlap, and a stitched response
    can be checked line for line there. Below where the grid is finer than
    the resolution, neighbours snap together and are kept once.
    """

    if not 0.0 < f_start < f_end:
        raise ValueError("Need 0 < f_start < f_end")
    if per_octave <= 0.0 or resolution <= 0.0:
        raise ValueError("Lines per octave and resolution must be positive!")

    first = int(np.ceil(per_octave * np.log2(f_start) - 1e-9))
    last = int(np.floor(per_octave * np.log2(f_end) + 1e-9))
    k = np.arange(first, last + 1, dtype=np.float64)
    ideal: Array = np.power(2.0, k / per_octave)
    bins = np.unique(np.round(ideal / resolution).astype(np.int64))

    return bins[bins > 0].astype(np.float64) * resolution


def random_phases(count: int, seed: int) -> Array:
    """
    Independent uniform phases, reproducible from 'seed'.
    """

    return np.random.default_rng(seed).uniform(0.0, 2.0 * np.pi, count)


def optimise_phases(
    sample_rate: float,
    period: float,
    freqs: Array,
    iterations: int = 40,
    start: Array | None = None,
    keep_best: bool = False,
) -> Array:
    """
    Crest-minimising phases for an arbitrary line set, from the swept-sine
    law or from 'start' (random_phases, for a set of independent multisines).

    The clipping iteration does not lower the crest factor every step;
    'keep_best' returns the lowest one met rather than the last. (Off by
    default, so a run's saved waveform is what its config still builds.)
    """

    resolution = 1.0 / period
    bins = np.round(np.asarray(freqs) / resolution).astype(np.int64)
    phases = sweep_phases(freqs, resolution) if start is None else np.asarray(start)
    clip = _CLIP_START

    best, best_crest = phases, np.inf
    for _ in range(iterations):
        x = multisine(sample_rate, period, freqs, phases=phases)

        rms = float(np.sqrt(np.mean(x**2)))
        if rms == 0.0:
            break
        crest = float(np.max(np.abs(x))) / rms
        if crest < best_crest:
            best, best_crest = phases, crest

        clipped = np.clip(x, -clip * rms, clip * rms)
        spectrum = np.fft.rfft(clipped)
        phases = np.angle(spectrum[bins]).astype(np.float64)
        clip = max(_CLIP_FLOOR, clip * _CLIP_DECAY)

    if keep_best:
        x = multisine(sample_rate, period, freqs, phases=phases)
        rms = float(np.sqrt(np.mean(x**2)))
        if rms > 0.0 and float(np.max(np.abs(x))) / rms < best_crest:
            best = phases

        return best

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


def grid_lines(
    f_start: float, f_end: float, period: float, odd_group: int = 0, seed: int = 0
) -> Array:
    """
    Every DFT bin of one period from f_start to f_end: a dense multisine.

    With 'odd_group' > 1 only the odd bins, one of every odd_group of them
    left out at random (from 'seed'): a random-odd multisine, whose even and
    left-out bins show the nonlinear distortion a dense one hides.
    """

    if not 0.0 < f_start < f_end:
        raise ValueError(f"Need 0 < f_start < f_end (got {f_start:g}, {f_end:g})")
    k = np.arange(int(np.ceil(f_start * period)), int(np.floor(f_end * period)) + 1)
    if odd_group > 1:
        k = k[k % 2 == 1]
        groups = k.size // odd_group
        rng = np.random.default_rng(seed)
        drop = np.arange(groups) * odd_group + rng.integers(0, odd_group, groups)
        k = np.delete(k, drop)
    if k.size == 0:
        raise ValueError(f"No lines between {f_start:g} and {f_end:g} Hz")

    return (k / period).astype(np.float64)


def multisine_fft(
    sample_rate: float,
    period: float,
    freqs: Array,
    phases: Array,
    amplitudes: Array,
) -> Array:
    """
    One period of a multisine, as multisine() makes it, built in one
    inverse FFT: tens of thousands of lines in a few milliseconds. Every
    line must sit on the period's DFT grid, below Nyquist.
    """

    n = int(round(period * sample_rate))
    bins = np.asarray(freqs, np.float64) * n / sample_rate
    k = np.round(bins).astype(np.int64)
    if not np.allclose(bins, k, atol=1e-6):
        raise ValueError("Every line must be a whole number of cycles per period")
    if k.min() <= 0 or k.max() >= (n + 1) // 2:
        raise ValueError("Lines must lie between 0 Hz and Nyquist")
    if not (len(freqs) == len(phases) == len(amplitudes)):
        raise ValueError("freqs, phases and amplitudes must match in length!")
    spectrum = np.zeros(n // 2 + 1, np.complex128)
    spectrum[k] = 0.5 * n * np.asarray(amplitudes) * np.exp(1j * np.asarray(phases))

    return np.fft.irfft(spectrum, n)


def held_offset(length: int, n_fade: int, offset: float) -> Array:
    """
    A constant offset under a record of 'length' samples, faded in and out
    over n_fade samples exactly as tapered() fades the record over it, and
    zero on the final sample: added to that record, the command still
    starts and ends at zero without a step.
    """

    out = np.full(length, float(offset))
    n = min(n_fade, (length - 1) // 2)
    if n > 0:
        out[:n] *= fade(n)
        out[length - 1 - n : length - 1] *= fade(n)[::-1]
    out[-1] = 0.0

    return out


def pre_emphasis(freqs: Array, slope_db_oct: float, pivot: float) -> Array:
    """
    Per-line amplitude weights rising on a dB octave slope above pivot.

    Compensates a mechanical roll-off so the driven motion stays measurable
    across the band without the low frequencies dominating.

    Flat below the pivot: there the weights would fall off just as fast,
    leaving the low lines below a count of PGEN resolution.
    """

    octaves = np.maximum(np.log2(np.maximum(freqs, 1e-9) / pivot), 0.0)
    weights = np.power(10.0, (slope_db_oct * octaves) / 20.0)

    return weights / np.max(weights)


def fade(n: int) -> Array:
    """
    A raised-cosine ramp from 0 towards 1 over n samples.
    """

    return 0.5 - 0.5 * np.cos(np.pi * np.arange(n) / max(n, 1))


def tapered(samples: Array, n_fade: int) -> Array:
    """
    The samples faded in and out over n_fade each, then a final zero.

    PGEN holds its last value once a table ends, and its output is wired
    straight to the amplifier: a table that stopped anywhere but zero would
    leave the stage pushed until the next run. The fades keep the start and
    end free of steps too.
    """

    out = np.array(samples, np.float64)
    n = min(n_fade, len(out) // 2)
    if n > 0:
        out[:n] *= fade(n)
        out[-n:] *= fade(n)[::-1]

    return np.append(out, 0.0)


def periodic_record(period: Array, settle_periods: int, periods: int) -> Array:
    """
    The whole multisine record PGEN plays, as one table.

    A fade-in over the first settle period, the settled periods the FRF is
    measured over, then a fade-out period and a final zero (see tapered).
    The fade periods are never analysed: the first is a settle period and
    the last comes after the measured ones.
    """

    if settle_periods < 1:
        raise ValueError("Need at least one settle period to fade in over!")

    n = len(period)
    record = np.tile(np.asarray(period, np.float64), settle_periods + periods + 1)

    return tapered(record, n)


def from_quietest_crossing(period: Array) -> Array:
    """
    One period of a periodic waveform, rotated to start where it crosses
    zero most quietly: the pair of neighbouring samples either side of zero
    with the smallest magnitudes. Played back to back, the period is
    unchanged; played from rest, it starts and ends within a few counts of
    zero instead of with a jump.
    """

    x = np.asarray(period, np.float64)
    prev = np.roll(x, 1)
    crossing = (np.sign(prev) != np.sign(x)) | (x == 0.0)
    if not crossing.any():
        raise ValueError("The waveform never crosses zero")
    cost = np.where(crossing, np.abs(prev) + np.abs(x), np.inf)

    return np.roll(x, -int(np.argmin(cost)))


def held_amplitude(freqs: Array, table_rate: float, capture_rate: float) -> Array:
    """
    How much of each line survives PGEN holding each value between steps.

    PGEN steps at table_rate and its output is a staircase in between; PCAP
    sampling it at capture_rate (a whole multiple) sees each line scaled by
    sin(pi f / table_rate) / (k sin(pi f / capture_rate)), k the multiple:
    about 0.90 at 2.5 kHz for a 10 kHz table. That staircase is what the
    amplifier gets, so this is a real loss, not a capture artefact.
    """

    k = capture_rate / table_rate
    f = np.asarray(freqs, np.float64)
    num = np.sin(np.pi * f / table_rate)
    den = k * np.sin(np.pi * f / capture_rate)

    return np.abs(np.where(den != 0.0, num / np.where(den != 0.0, den, 1.0), 1.0))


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


def scale_to_envelope(shape: Array, envelope: float, fraction: float) -> ScaledWaveform:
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
        raise ValueError(f"Peak {actual:.1f} exceeds safe envelope {envelope:.1f}!")

    return ScaledWaveform(samples, actual, envelope, crest_factor(samples))


def to_pgen_table(waveform: ScaledWaveform) -> list[str]:
    """
    Encode a scaled waveform as PGEN's signed-32-bit decimal-string table.
    """

    rounded = np.round(waveform.samples).astype(np.int64)
    if rounded.min() < INT32_MIN or rounded.max() > INT32_MAX:
        raise ValueError("Waveform exceeds the signed 32-bit PGEN range!")

    return [str(int(v)) for v in rounded]
