"""
Excitation waveform design: grid placement, crest factor, safety guard.
"""

import numpy as np
import pytest
from janus_motus import excitation as ex


def test_log_spaced_lines_land_on_the_grid():
    resolution = 1.0
    lines = ex.log_spaced_lines(10.0, 400.0, 30, resolution)
    ratios = lines / resolution
    assert np.allclose(ratios, np.round(ratios))  # integer multiples
    assert lines.min() >= 10.0 and lines.max() <= 400.0
    assert np.all(np.diff(lines) > 0)  # sorted, unique


def test_multisine_energy_sits_only_on_excited_lines():
    fs, period = 2000.0, 1.0
    lines = ex.log_spaced_lines(10.0, 400.0, 25, 1.0 / period)
    wave = ex.multisine(fs, period, lines)
    spectrum = np.abs(np.fft.rfft(wave))
    bins = np.round(lines * period).astype(int)
    on = spectrum[bins].sum()
    off = spectrum.sum() - on
    assert on / (on + off) > 0.999  # essentially all energy on the lines


def test_optimised_crest_factor_is_low():
    # Crest does not affect safety.
    fs, period = 2000.0, 1.0
    lines = ex.log_spaced_lines(10.0, 400.0, 40, 1.0 / period)
    opt = ex.optimise_phases(fs, period, lines)
    optimised = ex.multisine(fs, period, lines, phases=opt)
    swept = ex.multisine(fs, period, lines)  # closed-form sweep phases
    rng = np.random.default_rng(0)
    random_phase = ex.multisine(
        fs, period, lines, phases=rng.uniform(0, 2 * np.pi, len(lines))
    )
    assert ex.crest_factor(optimised) < ex.crest_factor(swept)
    assert ex.crest_factor(optimised) < ex.crest_factor(random_phase)
    assert ex.crest_factor(optimised) < 3.0


def test_scale_to_envelope_hits_the_target_peak():
    shape = ex.log_chirp(2000.0, 1.0, 10.0, 400.0)
    scaled = ex.scale_to_envelope(shape, envelope=1000.0, fraction=0.1)
    assert abs(scaled.peak - 100.0) < 1e-3
    assert abs(scaled.headroom_fraction - 0.1) < 1e-9


def test_scale_to_envelope_rejects_over_unity_fraction():
    shape = ex.log_chirp(2000.0, 1.0, 10.0, 400.0)
    with pytest.raises(ValueError, match="Fraction"):
        ex.scale_to_envelope(shape, envelope=1000.0, fraction=1.5)


def test_log_chirp_covers_the_band():
    fs = 4000.0
    chirp = ex.log_chirp(fs, 4.0, 20.0, 500.0)
    spectrum = np.abs(np.fft.rfft(chirp)) ** 2
    freqs = np.fft.rfftfreq(len(chirp), 1.0 / fs)
    in_band = spectrum[(freqs >= 20.0) & (freqs <= 500.0)].sum()
    assert in_band / spectrum.sum() > 0.9


def test_to_pgen_table_is_int32_decimal_strings():
    shape = ex.log_chirp(2000.0, 0.5, 10.0, 400.0)
    scaled = ex.scale_to_envelope(shape, envelope=5000.0, fraction=0.5)
    table = ex.to_pgen_table(scaled)
    assert all(isinstance(v, str) for v in table)
    values = [int(v) for v in table]
    assert max(values) <= ex.INT32_MAX and min(values) >= ex.INT32_MIN
    assert max(abs(v) for v in values) <= 2500  # within the scaled peak


def test_to_pgen_table_rejects_out_of_range():
    shape = np.array([0.0, 1.0, -1.0, 0.5])
    huge = ex.ScaledWaveform(
        samples=shape * 3e9, peak=3e9, envelope=3e9, crest_factor=1.0
    )
    with pytest.raises(ValueError, match="32"):
        ex.to_pgen_table(huge)
