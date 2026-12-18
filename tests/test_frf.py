"""
FRF estimators: recover a known 2nd-order system; periodic beats ETFE.
"""

from collections.abc import Callable

import numpy as np
import pytest
from numpy.typing import NDArray

from janus_motus import excitation as ex
from janus_motus import frf

Array = NDArray[np.float64]
GainFn = Callable[[Array], Array]


def _resonator(
    fs: float, f_res: float, zeta: float
) -> tuple[float, float, float, GainFn]:
    """
    Discrete 2nd-order resonator (unit DC gain) as (b0, a1, a2, gain_fn).
    """

    wn = 2.0 * np.pi * f_res
    r = float(np.exp(-zeta * wn / fs))
    theta = float(wn * np.sqrt(1.0 - zeta**2) / fs)
    a1 = -2.0 * r * float(np.cos(theta))
    a2 = r**2
    b0 = 1.0 + a1 + a2  # H(1) == 1

    def gain(freqs: Array) -> Array:
        z = np.exp(1j * 2.0 * np.pi * freqs / fs)
        h = b0 / (1.0 + a1 / z + a2 / z**2)
        return np.abs(h).astype(np.float64)

    return b0, a1, a2, gain


def _iir_filter(u: Array, b0: float, a1: float, a2: float) -> Array:
    y = np.zeros_like(u)

    for n in range(len(u)):
        prev1 = y[n - 1] if n >= 1 else 0.0
        prev2 = y[n - 2] if n >= 2 else 0.0
        y[n] = b0 * u[n] - a1 * prev1 - a2 * prev2

    return y


def _drive(
    fs: float,
    period: float,
    lines: Array,
    periods: int,
    zeta: float,
    noise: float,
    seed: int,
) -> tuple[Array, Array, int, GainFn]:
    n = int(fs * period)
    one = ex.multisine(fs, period, lines)
    one = one / np.max(np.abs(one)) * 1000.0  # peak 1000 counts
    u = np.tile(one, periods)
    b0, a1, a2, gain_fn = _resonator(fs, 100.0, zeta)
    y = _iir_filter(u, b0, a1, a2)
    rng = np.random.default_rng(seed)
    y = y + rng.normal(0.0, noise, size=y.shape)

    return u, y, n, gain_fn


def _etfe_at(u: Array, y: Array, fs: float, lines: Array) -> tuple[Array, Array]:
    """
    ETFE gain sampled at the excited lines (nearest bins).
    """

    est = frf.etfe(u, y, fs)
    idx = np.clip(np.searchsorted(est.freqs, lines), 0, len(est.freqs) - 1)

    return est.freqs[idx], est.gain[idx]


def test_periodic_frf_recovers_known_gain_and_resonance():
    fs, period, periods = 2000.0, 1.0, 24
    lines = ex.log_spaced_lines(10.0, 400.0, 60, 1.0 / period)
    u, y, n, gain_fn = _drive(fs, period, lines, periods, 0.05, 5.0, 1)

    est = frf.periodic_frf(u, y, fs, n, lines, settle_periods=2)
    expected = gain_fn(est.freqs)
    rel_err = np.abs(est.gain - expected) / expected
    assert float(np.median(rel_err)) < 0.02
    assert float(est.coherence.mean()) > 0.99
    assert est.resonances and abs(est.resonances[0][0] - 100.0) < 10.0


def test_periodic_beats_etfe_snr():
    fs, period, periods = 2000.0, 1.0, 24
    lines = ex.log_spaced_lines(10.0, 400.0, 60, 1.0 / period)
    u, y, n, gain_fn = _drive(fs, period, lines, periods, 0.05, 20.0, 2)

    per = frf.periodic_frf(u, y, fs, n, lines, settle_periods=2)
    et_f, et_gain = _etfe_at(u, y, fs, lines)

    per_err = float(
        np.median(np.abs(per.gain - gain_fn(per.freqs)) / gain_fn(per.freqs))
    )
    et_err = float(np.median(np.abs(et_gain - gain_fn(et_f)) / gain_fn(et_f)))
    assert per_err < et_err


def test_periodic_frf_needs_two_periods():
    fs, period = 2000.0, 1.0
    lines = ex.log_spaced_lines(10.0, 400.0, 20, 1.0 / period)
    u, y, n, _ = _drive(fs, period, lines, 2, 0.05, 1.0, 3)
    with pytest.raises(ValueError, match="two settled periods"):
        frf.periodic_frf(u, y, fs, n, lines, settle_periods=1)


def test_periodic_frf_reports_each_line_snr_and_amplitudes():
    fs, period, periods = 2000.0, 1.0, 12
    lines = ex.log_spaced_lines(10.0, 400.0, 30, 1.0 / period)
    u, y, n, gain_fn = _drive(fs, period, lines, periods, 0.05, 0.5, 4)
    est = frf.periodic_frf(u, y, fs, n, lines, settle_periods=2)

    one = u[:n]
    expect = (
        2.0 * np.abs(np.fft.rfft(one))[np.round(est.freqs * n / fs).astype(int)] / n
    )
    assert np.allclose(est.input_amplitude, expect, rtol=1e-9)
    assert np.allclose(est.output_amplitude, expect * gain_fn(est.freqs), rtol=0.05)
    assert float(est.snr_db.min()) > 20.0

    # A response buried in noise: the same lines, nothing seen.
    rng = np.random.default_rng(5)
    buried = frf.periodic_frf(u, rng.normal(0.0, 50.0, len(u)), fs, n, lines, 2)
    assert float(np.median(buried.snr_db)) < 10.0


def test_periodic_frf_leaves_out_periods_past_the_count():
    fs, period = 2000.0, 1.0
    lines = ex.log_spaced_lines(10.0, 400.0, 20, 1.0 / period)
    u, y, n, _ = _drive(fs, period, lines, 6, 0.05, 0.0, 6)
    # A last period that is nothing like the others (a fade-out, say).
    y[-n:] = 0.0
    capped = frf.periodic_frf(u, y, fs, n, lines, settle_periods=1, periods=4)

    assert float(capped.coherence.min()) > 0.999


def test_within_crops_to_the_band_and_finds_peaks_there_only():
    freqs = np.arange(0.0, 1001.0)
    gain = np.ones_like(freqs)
    gain[50] = gain[900] = 100.0  # one peak inside, one outside
    r = frf.FRF(freqs, gain, np.zeros_like(freqs), np.ones_like(freqs), 0.0, [])

    cropped = frf.within(r, 10.0, 500.0)

    assert cropped.freqs[0] == 10.0 and cropped.freqs[-1] == 500.0
    assert [round(f) for f, _ in cropped.resonances] == [50]


def test_a_drifting_stage_is_high_passed_out_of_the_lines():
    fs, period, periods = 2000.0, 1.0, 20
    n = int(fs * period)
    t = np.arange((periods + 1) * n) / fs
    lines = np.array([200.0, 300.0, 450.0])
    dac = np.sum([np.sin(2 * np.pi * f * t + f) for f in lines], axis=0)
    response = 0.01 * dac
    # Slow wander far larger than the response, as open loop: a creep and
    # a sub-hertz sway, so each period ends away from where it began.
    rng = np.random.default_rng(3)
    wander = 30.0 * t + 50.0 * np.sin(2 * np.pi * 0.3 * t + rng.uniform(0, 6))
    position = response + wander

    raw = frf.periodic_frf(dac, position, fs, n, lines, settle_periods=1)
    clean = frf.periodic_frf(
        dac, position, fs, n, lines, settle_periods=1, high_pass_hz=100.0
    )

    assert np.allclose(clean.gain, 0.01, rtol=0.02)
    assert np.all(clean.snr_db > raw.snr_db + 10.0)


def test_high_passed_keeps_what_is_above_the_cutoff():
    fs = 1000.0
    t = np.arange(40000) / fs
    kept = np.sin(2 * np.pi * 100.0 * t)
    drift = 50.0 + 20.0 * t + 3.0 * np.sin(2 * np.pi * 2.0 * t)

    out = frf.high_passed(kept + drift, fs, 10.0)

    spectrum = np.abs(np.fft.rfft(out)) * 2 / len(out)
    freqs = np.fft.rfftfreq(len(out), 1 / fs)
    assert abs(spectrum[freqs == 100.0][0] - 1.0) < 1e-3
    assert spectrum[freqs < 10.0].max() < 1e-9
    assert np.std(out[1000:-1000] - kept[1000:-1000]) < 1e-2
