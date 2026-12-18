"""
Noise-floor captures: record the encoders with nothing driven.

The CK3M commissioning report (section 2) measured each axis for 50 s at
5 kHz with the amplifier off, then on with a zero command, and quoted std,
min, max and span. A janus noise run records the same thing so the two can be
compared directly: PGEN plays a table of zeros purely to time the capture,
and the PID is either held in reset (the loop open, as janus leaves it
between runs) or released onto that zero setpoint (closed-loop hold).
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np
from numpy.typing import NDArray

Array = NDArray[np.float64]

# The CK3M report's Tables 1 and 2, in nm: (std, min, max, span) per axis.
CK3M_AMP_OFF = {
    "x": (56.6779, -217.3038, 168.7442, 386.048),
    "y": (67.7049, -479.9622, 462.8858, 942.848),
    "z": (54.4072, -209.7570, 190.115, 399.872),
}
CK3M_AMP_ON = {
    "x": (80.3921, -401.8197, 360.8043, 762.624),
    "y": (110.0212, -378.7962, 405.5878, 784.384),
    "z": (152.4877, -728.9356, 648.8564, 1377.92),
}

# The report sampled at 5 kHz; spans are also given at that rate.
REPORT_RATE_HZ = 5000.0

# Strongest spectral lines listed per axis.
LINES = 5


@dataclass(frozen=True)
class NoiseStats:
    """
    One axis's position about its mean over a window, in nm.
    """

    rate_hz: float
    n: int
    mean: float  # absolute position
    std: float
    min: float  # relative to the mean, as the report's tables are
    max: float

    @property
    def span(self) -> float:
        return self.max - self.min

    def line(self) -> str:
        return (
            f"at {self.rate_hz:.0f} Hz: std {self.std:.3f}, "
            f"min {self.min:.3f}, max {self.max:.3f}, span {self.span:.3f} nm"
        )


def noise_stats(position: Array, rate_hz: float) -> NoiseStats:
    centred = position - float(np.mean(position))

    return NoiseStats(
        rate_hz=rate_hz,
        n=int(position.size),
        mean=float(np.mean(position)),
        std=float(np.std(position)),
        min=float(np.min(centred)),
        max=float(np.max(centred)),
    )


def stats_at_rates(position: Array, rate_hz: float) -> list[NoiseStats]:
    """
    Stats at the capture rate and, when it divides evenly, at the report's.
    """

    out = [noise_stats(position, rate_hz)]
    step = rate_hz / REPORT_RATE_HZ
    if round(step) >= 2 and abs(step - round(step)) < 1e-3:
        out.append(noise_stats(position[:: round(step)], REPORT_RATE_HZ))

    return out


def amplitude_spectrum(position: Array, rate_hz: float) -> tuple[Array, Array]:
    """
    Single-sided amplitude spectrum of a Hann-windowed, mean-removed signal.

    Scaled so a sinusoid of amplitude A reads A at its frequency, as the
    report's frequency-domain figures are.
    """

    x = position - float(np.mean(position))
    window = np.hanning(x.size)
    amplitude = 2.0 * np.abs(np.fft.rfft(x * window)) / float(np.sum(window))
    freqs = np.asarray(np.fft.rfftfreq(x.size, 1.0 / rate_hz), np.float64)

    return freqs, amplitude


def strongest_lines(
    freqs: Array,
    amplitude: Array,
    count: int = LINES,
    min_hz: float = 1.0,
    separation_hz: float = 1.0,
) -> list[tuple[float, float]]:
    """
    The 'count' strongest local peaks above 'min_hz', strongest first.

    A 50 s capture resolves 0.02 Hz, so one broad resonance shows as many
    local peaks; any within 'separation_hz' of a stronger one is the same
    line and is not listed again.
    """

    a = amplitude
    peak = np.zeros(a.size, dtype=bool)
    peak[1:-1] = (a[1:-1] >= a[:-2]) & (a[1:-1] > a[2:])
    peak &= freqs >= min_hz
    idx = np.flatnonzero(peak)

    chosen: list[int] = []
    for i in idx[np.argsort(a[idx])[::-1]]:
        if all(abs(freqs[i] - freqs[j]) >= separation_hz for j in chosen):
            chosen.append(int(i))
            if len(chosen) == count:
                break

    return [(float(freqs[i]), float(a[i])) for i in chosen]
