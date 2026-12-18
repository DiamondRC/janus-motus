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


def test_pre_emphasis_is_flat_below_the_pivot():
    freqs = np.array([5.0, 50.0, 100.0, 200.0, 400.0])
    w = ex.pre_emphasis(freqs, 6.0, 100.0)

    assert w[0] == w[1] == w[2]  # flat up to the pivot
    assert abs(w[4] / w[3] - 10 ** (6.0 / 20.0)) < 1e-9  # 6 dB per octave above
    assert w[-1] == 1.0


def test_tapered_starts_and_ends_at_zero_without_a_step():
    x = np.full(1000, 300.0)
    out = ex.tapered(x, 100)

    assert out[0] == 0.0 and out[-1] == 0.0
    assert len(out) == 1001
    assert float(np.max(np.abs(np.diff(out)))) < 300.0 * np.pi / 100  # a ramp
    assert np.all(out[100:900] == 300.0)  # the middle untouched


def test_periodic_record_lays_out_fade_periods_and_settled_ones():
    period = np.cos(2 * np.pi * np.arange(100) / 100) * 50.0
    out = ex.periodic_record(period, settle_periods=2, periods=3)

    assert len(out) == 100 * (2 + 3 + 1) + 1
    assert out[0] == 0.0 and out[-1] == 0.0
    # The second settle period and the measured ones are whole, unfaded.
    assert np.array_equal(out[100:500], np.tile(period, 4))
    with pytest.raises(ValueError, match="settle period"):
        ex.periodic_record(period, settle_periods=0, periods=3)


def test_bands_on_the_octave_grid_share_their_overlap():
    low = ex.octave_grid_lines(5.0, 1200.0, 16, 1.0)
    mid = ex.octave_grid_lines(900.0, 5500.0, 16, 1.0)
    shared = np.intersect1d(low, mid)

    assert shared.size > 0
    assert np.array_equal(shared, low[low >= 900.0])
    assert np.array_equal(shared, mid[mid <= 1200.0])


def test_a_double_density_grid_holds_every_line_of_the_single():
    single = ex.octave_grid_lines(4800.0, 9500.0, 16, 1.0)
    double = ex.octave_grid_lines(4800.0, 9500.0, 32, 1.0)

    assert set(single) <= set(double)
    assert len(double) >= 2 * len(single) - 1


def test_the_octave_grid_is_anchored_at_one_hertz_and_snapped():
    lines = ex.octave_grid_lines(1.0, 1024.0, 1, 1.0)

    assert list(lines) == [2.0**k for k in range(11)]
    fine = ex.octave_grid_lines(5.0, 40.0, 16, 1.0)  # finer than 1 Hz down here
    assert np.all(np.diff(fine) >= 1.0)
    assert np.all(fine == np.round(fine))
