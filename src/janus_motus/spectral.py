"""
Frequency-domain primitives.

A Welch-style power spectral density and the input-output frequency response
read off it (Bode gain, phase, coherence), plus resonance-peak picking and a
high-frequency noise floor.
"""

from __future__ import annotations

import numpy as np
from numpy.typing import NDArray

Array = NDArray[np.float64]

# Welch segmenting: segment length (samples) and overlap fraction.
WELCH_SEGMENT = 4096
WELCH_OVERLAP = 0.5
# Resonance peak picking: a local maximum counts when it exceeds this multiple
# of the local median PSD - at most this many are returned.
PEAK_PROMINENCE = 8.0
PEAK_HALF_WINDOW = 24
MAX_PEAKS = 6
# Top fraction of the band treated as the broadband noise floor.
NOISE_BAND_FRACTION = 0.8
_MIN_SEGMENT = 16


def psd(
    signal: Array,
    sample_rate: float,
    segment: int = WELCH_SEGMENT,
    overlap: float = WELCH_OVERLAP,
) -> tuple[Array, Array]:
    """
    One-sided Welch power spectral density: (freqs Hz, power units^2/Hz).

    Splits the signal into overlapping Hann-windowed segments and averages the
    periodograms. Each segment is mean-removed so DC does not dominate.
    """

    x = np.asarray(signal, dtype=np.float64)
    seg = min(segment, len(x))
    if seg < _MIN_SEGMENT:
        raise ValueError("Signal too short for a PSD!")

    step = max(1, int(seg * (1.0 - overlap)))
    window = np.hanning(seg)
    win_power = np.sum(window**2)
    starts = list(range(0, len(x) - seg + 1, step)) or [0]
    acc = np.zeros(seg // 2 + 1)

    for s in starts:
        block = x[s : s + seg]
        spec = np.fft.rfft((block - block.mean()) * window)
        acc += np.abs(spec) ** 2

    power = acc / (len(starts) * win_power * sample_rate)
    power[1:-1] *= 2.0
    freqs = np.fft.rfftfreq(seg, d=1.0 / sample_rate).astype(np.float64)

    return freqs, power


def frequency_response(
    x_in: Array,
    y_out: Array,
    sample_rate: float,
    segment: int = WELCH_SEGMENT,
    overlap: float = WELCH_OVERLAP,
) -> tuple[Array, Array, Array, Array]:
    """
    Empirical transfer function input->output: (freqs, gain, phase_deg, coh).
    """

    x = np.asarray(x_in, dtype=np.float64)
    y = np.asarray(y_out, dtype=np.float64)
    seg = min(segment, len(x))
    if seg < _MIN_SEGMENT:
        raise ValueError("Signals too short for a frequency response!")

    step = max(1, int(seg * (1.0 - overlap)))
    window = np.hanning(seg)
    starts = list(range(0, len(x) - seg + 1, step)) or [0]
    s_xx = np.zeros(seg // 2 + 1)
    s_yy = np.zeros(seg // 2 + 1)
    s_xy = np.zeros(seg // 2 + 1, dtype=complex)

    for s in starts:
        xb = (x[s : s + seg] - x[s : s + seg].mean()) * window
        yb = (y[s : s + seg] - y[s : s + seg].mean()) * window
        fx, fy = np.fft.rfft(xb), np.fft.rfft(yb)
        s_xx += np.abs(fx) ** 2
        s_yy += np.abs(fy) ** 2
        s_xy += fy * np.conj(fx)

    freqs = np.fft.rfftfreq(seg, d=1.0 / sample_rate).astype(np.float64)
    safe_xx = np.where(s_xx > 0, s_xx, 1.0)
    resp = s_xy / safe_xx
    denom = np.where(s_xx * s_yy > 0, s_xx * s_yy, 1.0)
    coherence_curve = (np.abs(s_xy) ** 2 / denom).astype(np.float64)
    gain = np.abs(resp).astype(np.float64)
    phase = np.degrees(np.angle(resp)).astype(np.float64)

    return freqs, gain, phase, coherence_curve


def gain_peaks(
    freqs: Array,
    gain: Array,
    prominence: float = PEAK_PROMINENCE,
    max_peaks: int = MAX_PEAKS,
) -> list[tuple[float, float]]:
    """
    Resonance peaks in a gain curve as (frequency Hz, prominence over median).

    A local maximum is kept when it rises 'prominence' times above the median
    gain in a window around it. The local max peaks are returned.
    """

    found: list[tuple[float, float]] = []

    for i in range(1, len(gain) - 1):
        if gain[i] <= gain[i - 1] or gain[i] < gain[i + 1]:
            continue

        lo = max(0, i - PEAK_HALF_WINDOW)
        base = float(np.median(gain[lo : i + PEAK_HALF_WINDOW + 1]))
        if base > 0 and gain[i] > prominence * base:
            found.append((float(freqs[i]), float(gain[i] / base)))

    found.sort(key=lambda peak: -peak[1])

    return found[:max_peaks]


def noise_floor(
    signal: Array,
    sample_rate: float,
    band_fraction: float = NOISE_BAND_FRACTION,
) -> dict[str, float]:
    """
    High-frequency noise floor (median PSD in the top band) and SNR.
    """

    freqs, power = psd(signal, sample_rate)
    band = power[freqs > band_fraction * freqs[-1]]
    floor = float(np.median(band)) if band.size else 0.0
    total = float(power[1:].sum())
    floor_power = floor * (len(power) - 1)
    snr = total / floor_power if floor_power > 0 else float("inf")

    return {"floor": floor, "snr": snr}
