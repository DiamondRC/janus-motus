"""
Open-loop DAC-to-position frequency-response estimation.

Two estimators over a captured (DAC command, position) pair:
- a Welch ETFE for the chirp
- a periodic estimator for the multisine
"""

from __future__ import annotations

from dataclasses import dataclass, field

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
DEFAULT_COMMAND_KEY = "PGEN1.OUT.Value"
DEFAULT_TIME_KEY = "PCAP.TS_START.Value"

# A noiseless line (a simulation) would otherwise report thousands of dB.
MAX_SNR_DB = 200.0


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
    # Per line, multisine only (empty for a chirp): the command's and the
    # response's peak amplitude from the period-averaged spectrum, and the
    # response against its own scatter across periods.
    input_amplitude: Array = field(default_factory=lambda: np.empty(0))
    output_amplitude: Array = field(default_factory=lambda: np.empty(0))
    snr_db: Array = field(default_factory=lambda: np.empty(0))


def etfe(dac: Array, position: Array, sample_rate: float) -> FRF:
    """
    Welch ETFE frequency response (for chirp sweeps).
    """

    freqs, gain, phase, coh = spectral.frequency_response(dac, position, sample_rate)
    floor = spectral.noise_floor(position, sample_rate)["floor"]
    resonances = spectral.gain_peaks(freqs, gain)

    return FRF(freqs, gain, phase, coh, floor, resonances)


def within(response: FRF, f_lo: float, f_hi: float) -> FRF:
    """
    The response at f_lo..f_hi only, its resonances found again there: a
    chirp's ETFE spans DC to Nyquist, but only its sweep was excited.
    """

    keep = (response.freqs >= f_lo) & (response.freqs <= f_hi)
    gain = response.gain[keep]

    def crop(a: Array) -> Array:
        return a[keep] if a.size == keep.size else a

    return FRF(
        response.freqs[keep],
        gain,
        response.phase_deg[keep],
        response.coherence[keep],
        response.noise_floor,
        spectral.gain_peaks(response.freqs[keep], gain),
        crop(response.input_amplitude),
        crop(response.output_amplitude),
        crop(response.snr_db),
    )


def high_passed(signal: Array, sample_rate: float, cutoff_hz: float) -> Array:
    """
    The signal without its content below cutoff_hz (its mean included):
    a brick-wall filter over the whole record, so it has no phase lag.

    The FFT treats the record as one period, so a record that ends away
    from where it began is a sawtooth to it, whose edge rings into every
    band. The line joining its ends comes off first, which removes that
    edge and is itself only low-frequency content.
    """

    x = np.asarray(signal, np.float64)
    # Through the end samples themselves, so the wrap is exactly continuous.
    ramp: Array = np.linspace(float(x[0]), float(x[-1]), len(x))
    spectrum = np.fft.rfft(x - ramp)
    freqs = np.fft.rfftfreq(len(x), 1.0 / sample_rate)
    spectrum[freqs < cutoff_hz] = 0.0

    return np.fft.irfft(spectrum, len(x))


def periodic_frf(
    dac: Array,
    position: Array,
    sample_rate: float,
    period_samples: int,
    excited_freqs: Array,
    settle_periods: int = 1,
    periods: int | None = None,
    high_pass_hz: float = 0.0,
) -> FRF:
    """
    Period-averaged frequency response at the excited multisine lines.

    Reshapes the record into whole periods, averages the cross-spectra
    and evaluates H = Sxy / Sxx only at the excited bins.
    Coherence across periods measures repeatability,
    the noise floor is the median output power at the un-driven bins.

    Each line's SNR compares the period-averaged response with how much it
    scatters from period to period (the standard error of that average), so
    a line the stage did not visibly answer shows up as low SNR whatever the
    other lines did. 'periods' caps how many settled periods are used, so a
    trailing fade-out period is left out.

    'high_pass_hz' removes the position's content below it, over the whole
    record, before it is cut into periods. Open loop the stage wanders by
    hundreds of nm a second; each period then ends somewhere other than it
    began, and that step leaks into every bin at about its size over pi
    times the bin number: at 7 kHz as large as the response itself. Below
    the lowest line nothing was excited, so nothing is lost.
    """

    if high_pass_hz > 0.0:
        position = high_passed(position, sample_rate, high_pass_hz)
    n = int(period_samples)
    total = len(dac) // n
    usable = total - settle_periods
    if periods is not None:
        usable = min(usable, periods)
    if usable < 2:
        raise ValueError("Need at least two settled periods!")

    lo = settle_periods * n
    d = np.asarray(dac[lo : lo + usable * n], np.float64).reshape(usable, n)
    p = np.asarray(position[lo : lo + usable * n], np.float64).reshape(usable, n)
    u = np.fft.rfft(d, axis=1)
    y = np.fft.rfft(p, axis=1)
    s_xx = np.mean(np.abs(u) ** 2, axis=0)
    s_yy = np.mean(np.abs(y) ** 2, axis=0)
    s_xy = np.mean(y * np.conj(u), axis=0)

    freqs = np.fft.rfftfreq(n, d=1.0 / sample_rate).astype(np.float64)
    bins = np.round(np.asarray(excited_freqs) * n / sample_rate).astype(np.int64)
    bins = np.unique(bins[(bins > 0) & (bins < len(freqs))])

    resp = s_xy[bins] / np.where(s_xx[bins] > 0, s_xx[bins], 1.0)

    mean_y = y[:, bins].mean(axis=0)
    scatter = np.sum(np.abs(y[:, bins] - mean_y) ** 2, axis=0) / (usable - 1)
    error = np.sqrt(scatter / usable)
    ratio = np.abs(mean_y) / np.maximum(error, 1e-300)
    snr_db = np.minimum(20.0 * np.log10(np.maximum(ratio, 1e-300)), MAX_SNR_DB)
    input_amplitude = 2.0 * np.abs(u[:, bins].mean(axis=0)) / n
    output_amplitude = 2.0 * np.abs(mean_y) / n
    denom = s_xx[bins] * s_yy[bins]
    coh = (np.abs(s_xy[bins]) ** 2 / np.where(denom > 0, denom, 1.0)).astype(np.float64)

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
        input_amplitude.astype(np.float64),
        output_amplitude.astype(np.float64),
        snr_db.astype(np.float64),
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
            np.asarray(f[key], np.float64)[1:] for key in encoder_keys if key in f
        ]
        ts = np.asarray(f[time_key], np.float64)[1:]

    sample_rate = 1.0 / float(np.median(np.diff(ts)))

    return dac, positions, sample_rate


# One-sided significance for calling a line's spread across phase sets more
# than its noise explains: z for 95%.
_DISTORTION_Z = 1.645


def spread_threshold(sets: int) -> float:
    """
    How far the spread of 'sets' complex estimates may exceed their noise by
    chance (95%): their sample variance has 2 (sets - 1) real degrees of
    freedom, chi-squared over its mean, by the Wilson-Hilferty approximation.
    """

    k = 2.0 * (sets - 1)
    if k <= 0:
        return float("inf")
    h = 2.0 / (9.0 * k)

    return (1.0 - h + _DISTORTION_Z * np.sqrt(h)) ** 3


@dataclass(frozen=True)
class Bla:
    """
    The best linear approximation from several random-phase multisines, and
    what scatters it: noise (from each set's period-to-period scatter) and,
    beyond that, nonlinear distortion, which changes with the phases but not
    from period to period (Pintelon and Schoukens, the robust method).

    Variances are of the BLA itself; the dB levels are scaled to one phase
    set's estimate and taken relative to the response, so 'distortion_db'
    -30 says a linear model leaves about 3% of a multisine's response
    unexplained there.
    """

    freqs: Array
    response: NDArray[np.complex128]
    noise_var: Array
    total_var: Array
    sets: int

    @property
    def gain(self) -> Array:
        return np.abs(self.response)

    @property
    def snr_db(self) -> Array:
        """
        The BLA against everything that scatters it.
        """

        std = np.sqrt(np.maximum(self.total_var, 1e-300))
        return np.minimum(
            20.0 * np.log10(np.maximum(self.gain, 1e-300) / std), MAX_SNR_DB
        )

    def _level(self, var: Array) -> Array:
        rel = self.sets * var / np.maximum(self.gain**2, 1e-300)
        return 10.0 * np.log10(np.maximum(rel, 1e-30))

    @property
    def noise_db(self) -> Array:
        return self._level(self.noise_var)

    @property
    def distortion_db(self) -> Array:
        return self._level(np.maximum(self.total_var - self.noise_var, 0.0))

    @property
    def distortion_detected(self) -> NDArray[np.bool_]:
        """
        Lines whose spread across sets is more than noise explains (95%).
        """

        return self.total_var > self.noise_var * spread_threshold(self.sets)


def best_linear_approximation(sets: list[FRF]) -> Bla:
    """
    Combine one output's responses to independent phase sets of the same
    multisine (the same lines, the same amplitudes).

    Each set's own noise variance is |G| over its SNR, squared: the SNR
    compares the period average with its standard error, and the command is
    exact, so the response's error is the output's.
    """

    if not sets:
        raise ValueError("No phase sets to combine")
    freqs = sets[0].freqs
    for s in sets[1:]:
        if s.freqs.shape != freqs.shape or not np.allclose(s.freqs, freqs):
            raise ValueError("Phase sets must share their lines")
    g = np.array([s.gain * np.exp(1j * np.radians(s.phase_deg)) for s in sets])
    noise = np.array([(s.gain * 10.0 ** (-s.snr_db / 20.0)) ** 2 for s in sets])
    m = len(sets)
    mean = g.mean(axis=0)
    noise_var = noise.sum(axis=0) / m**2
    if m > 1:
        total_var = np.sum(np.abs(g - mean) ** 2, axis=0) / (m * (m - 1))
    else:
        total_var = noise_var

    return Bla(freqs, mean, noise_var.astype(np.float64), total_var, m)
