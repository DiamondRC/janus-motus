"""
Open-loop DAC-to-position frequency-response estimation.

Two estimators over a captured (DAC command, position) pair:
- a Welch ETFE for the chirp
- a periodic estimator for the multisine
"""

from __future__ import annotations

from dataclasses import dataclass

import h5py
import numpy as np
from numpy.typing import NDArray

from janus_motus import spectral

Array = NDArray[np.float64]

# Encoder position and commanded-DAC dataset keys in a PandA capture.
DEFAULT_ENCODER_KEYS = (
    "INENC1.VAL.Value",
    "INENC2.VAL.Value",
    "INENC3.VAL.Value",
)
DEFAULT_COMMAND_KEY = "PGEN.OUT.Value"
DEFAULT_TIME_KEY = "PCAP.TS_START.Value"


@dataclass(frozen=True)
class FRF:
    """
    A frequency response at the estimated frequencies.
    """

    freqs: Array
    gain: Array
    phase_deg: Array
    coherence: Array
    noise_floor: float
    resonances: list[tuple[float, float]]


def etfe(dac: Array, position: Array, sample_rate: float) -> FRF:
    """
    Welch ETFE frequency response (for chirp sweeps).
    """

    freqs, gain, phase, coh = spectral.frequency_response(
        dac, position, sample_rate
    )
    floor = spectral.noise_floor(position, sample_rate)["floor"]
    resonances = spectral.gain_peaks(freqs, gain)

    return FRF(freqs, gain, phase, coh, floor, resonances)


def periodic_frf(
    dac: Array,
    position: Array,
    sample_rate: float,
    period_samples: int,
    excited_freqs: Array,
    settle_periods: int = 1,
) -> FRF:
    """
    Period-averaged frequency response at the excited multisine lines.

    Reshapes the record into whole periods, averages the cross-spectra
    and evaluates H = Sxy / Sxx only at the excited bins.
    Coherence across periods measures repeatability,
    the noise floor is the median output power at the un-driven bins.
    """

    n = int(period_samples)
    total = len(dac) // n
    usable = total - settle_periods
    if usable < 2:
        raise ValueError("Need at least two settled periods!")

    lo = settle_periods * n
    d = np.asarray(dac[lo : lo + usable * n], np.float64).reshape(usable, n)
    p = np.asarray(position[lo : lo + usable * n], np.float64).reshape(
        usable, n
    )
    u = np.fft.rfft(d, axis=1)
    y = np.fft.rfft(p, axis=1)
    s_xx = np.mean(np.abs(u) ** 2, axis=0)
    s_yy = np.mean(np.abs(y) ** 2, axis=0)
    s_xy = np.mean(y * np.conj(u), axis=0)

    freqs = np.fft.rfftfreq(n, d=1.0 / sample_rate).astype(np.float64)
    bins = np.round(np.asarray(excited_freqs) * n / sample_rate).astype(
        np.int64
    )
    bins = np.unique(bins[(bins > 0) & (bins < len(freqs))])

    resp = s_xy[bins] / np.where(s_xx[bins] > 0, s_xx[bins], 1.0)
    denom = s_xx[bins] * s_yy[bins]
    coh = (np.abs(s_xy[bins]) ** 2 / np.where(denom > 0, denom, 1.0)).astype(
        np.float64
    )

    undriven = np.ones(len(freqs), dtype=bool)
    undriven[bins] = False
    undriven[0] = False
    floor = float(np.median(s_yy[undriven])) if undriven.any() else 0.0

    gain = np.abs(resp).astype(np.float64)
    resonances = spectral.gain_peaks(freqs[bins], gain)

    return FRF(
        freqs[bins].astype(np.float64),
        gain,
        np.degrees(np.angle(resp)).astype(np.float64),
        coh,
        floor,
        resonances,
    )


def load_capture(
    path: str,
    encoder_keys: tuple[str, ...] = DEFAULT_ENCODER_KEYS,
    command_key: str = DEFAULT_COMMAND_KEY,
    time_key: str = DEFAULT_TIME_KEY,
) -> tuple[Array, list[Array], float]:
    """
    Read a PandA capture h5: (dac command, per-axis positions, sample rate).
    - Timestamps are in seconds.
    - The sample rate is the reciprocal of the median timestamp step.
    """

    with h5py.File(path, "r") as f:
        dac = np.asarray(f[command_key], np.float64)[1:]
        positions = [
            np.asarray(f[key], np.float64)[1:]
            for key in encoder_keys
            if key in f
        ]
        ts = np.asarray(f[time_key], np.float64)[1:]

    sample_rate = 1.0 / float(np.median(np.diff(ts)))

    return dac, positions, sample_rate
