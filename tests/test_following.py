"""
Following-error metrics and drive-capture loading.
"""

from pathlib import Path

import h5py
import numpy as np
import pytest

from janus_motus.following import (
    dataset_names,
    following_error,
    load_drive_capture,
    percentile_range,
    resolve_dataset,
)
from rigs import CONFIGS

FS = 1000.0
TOL = 1e-9


def test_a_perfectly_tracked_trajectory_has_no_error():
    sp = np.linspace(0.0, 1000.0, 500)
    error = following_error(sp, sp.copy(), FS, "x")

    assert error.rms < TOL
    assert error.peak < TOL
    assert error.peak_to_peak < TOL


def test_a_constant_lag_shows_up_as_mean_and_rms():
    sp = np.linspace(0.0, 1000.0, 500)
    error = following_error(sp, sp - 40.0, FS, "x")

    assert abs(error.mean - 40.0) < 1e-6
    assert abs(error.rms - 40.0) < 1e-6
    assert error.std < 1e-6
    assert abs(error.summary_nm()["rms"] - 40.0) < 1e-6


def test_settled_rms_ignores_the_ends():
    # A large error in the outer 10% at each end, none in the middle.
    sp = np.zeros(1000)
    pv = np.zeros(1000)
    pv[:100] = 500.0
    pv[-100:] = 500.0
    error = following_error(sp, pv, FS, "x")

    assert error.rms > 100.0
    assert error.settled_rms() < TOL


def test_percentile_ranges_run_from_the_minimum_as_deltabot_has_them():
    # deltabot passes ranges [0, 80], [0, 90], [0, 95]: one-sided, from the
    # minimum, not a central band. Uniform 0..100 makes the difference plain.
    values = np.linspace(0.0, 100.0, 100001)

    assert abs(percentile_range(values, 80.0) - 80.0) < 0.01
    # A central 80% band would also be 80 wide here; shift the mass and only
    # the minimum-anchored range follows it.
    skewed = np.concatenate([values, np.full(100001, 100.0)])
    assert abs(percentile_range(skewed, 50.0) - 100.0) < 0.01


DELTABOT_BASELINE = Path("/scratch/raw_data/brett_pid_tuning/baseline")


@pytest.mark.skipif(
    not DELTABOT_BASELINE.exists(), reason="brett_pid_tuning not mounted"
)
def test_janus_reproduces_deltabots_baseline_metrics():
    """
    The like-for-like: janus's analysis of the old baseline capture against
    the metrics deltabot printed for it. Identical to the last digit except
    the mean, which differs by 0.001 nm because deltabot times samples by
    when they end (PCAP.TS_END) and janus by when they start, putting the
    window one 50 us sample apart.
    """

    from janus_motus.config import ExperimentConfig
    from janus_motus.experiment import analyse_drive

    config = ExperimentConfig.from_json(CONFIGS / "drive.json")
    error = analyse_drive(config, "x", str(DELTABOT_BASELINE / "panda-capture1.h5"))
    lines = error.window_stats(4.0, 10.0).lines()

    printed = (DELTABOT_BASELINE / "Plot_Latest_metrics.txt").read_text()
    for line in lines:
        if line.startswith("Mean:"):
            assert line == "Mean: -248.411 nm" and "Mean: -248.412 nm" in printed
        else:
            assert line in printed, line


def test_mismatched_lengths_compare_over_the_common_span():
    error = following_error(np.zeros(500), np.zeros(499), FS, "x")

    assert len(error.error) == 499


def test_an_empty_capture_is_refused():
    with pytest.raises(ValueError, match="no samples"):
        following_error(np.zeros(0), np.zeros(0), FS, "x")


def _write_capture(path: Path, n: int = 1000, pid_key: str = "PID.REAL_OUTPUT") -> None:
    """
    A capture shaped like the real rig's: PCAP drops PID1's instance number.
    """

    with h5py.File(path, "w") as f:
        f["PGEN1.OUT.Value"] = np.arange(n, dtype=np.float64)
        f["INENC1.VAL.Value"] = np.arange(n, dtype=np.float64) - 3.0
        f["PCAP.TS_START.Value"] = np.arange(n, dtype=np.float64) / FS
        f[f"{pid_key}.Value"] = np.full(n, -3932.0)


def test_load_drive_capture_drops_the_arming_row_and_finds_the_rate(
    tmp_path: Path,
):
    path = tmp_path / "x.h5"
    _write_capture(path)
    sp, pv, out, rate = load_drive_capture(
        str(path), "PGEN1.OUT", "INENC1.VAL", "PCAP.TS_START"
    )

    assert len(sp) == 999
    assert sp[0] == 1.0
    assert out is None  # not asked for
    assert abs(rate - FS) < 1e-6
    assert abs(following_error(sp, pv, rate, "x").mean - 3.0) < 1e-9


def test_a_missing_dataset_names_what_the_file_holds(tmp_path: Path):
    path = tmp_path / "x.h5"
    _write_capture(path)
    with pytest.raises(KeyError, match="INENC9.VAL"):
        load_drive_capture(str(path), "PGEN1.OUT", "INENC9.VAL", "PCAP.TS_START")


def test_pcap_drops_the_instance_number_of_a_single_instance_block():
    # PID has one instance so its capture lands under "PID."; INENC has four
    # so INENC1 keeps its number. Both spellings are offered, exact first.
    assert dataset_names("PID1.REAL_OUTPUT") == (
        "PID1.REAL_OUTPUT.Value",
        "PID.REAL_OUTPUT.Value",
    )
    assert dataset_names("PCAP.TS_START") == ("PCAP.TS_START.Value",)


def test_resolve_prefers_the_exact_name_over_the_de_indexed_one():
    keys = ["PID1.REAL_OUTPUT.Value", "PID.REAL_OUTPUT.Value"]

    assert resolve_dataset(keys, "PID1.REAL_OUTPUT") == "PID1.REAL_OUTPUT.Value"
    assert resolve_dataset(["PID.REAL_OUTPUT.Value"], "PID1.REAL_OUTPUT") == (
        "PID.REAL_OUTPUT.Value"
    )


def test_the_loop_output_is_found_under_the_de_indexed_name(tmp_path: Path):
    path = tmp_path / "x.h5"
    _write_capture(path, pid_key="PID.REAL_OUTPUT")  # as the rig writes it
    sp, pv, out, rate = load_drive_capture(
        str(path), "PGEN1.OUT", "INENC1.VAL", "PCAP.TS_START", "PID1.REAL_OUTPUT"
    )
    error = following_error(sp, pv, rate, "x", out)

    assert error.output is not None
    assert len(error.output) == len(error.error)
    # Pinned at the cap for the whole run.
    assert error.saturated_fraction(3932.0) == 1.0


def test_saturation_is_nan_when_the_output_was_not_captured():
    error = following_error(np.zeros(10), np.zeros(10), FS, "x")

    assert np.isnan(error.saturated_fraction(3932.0))


def test_a_healthy_run_reports_no_saturation(tmp_path: Path):
    path = tmp_path / "x.h5"
    _write_capture(path)
    with h5py.File(path, "a") as f:
        del f["PID.REAL_OUTPUT.Value"]
        f["PID.REAL_OUTPUT.Value"] = np.full(1000, 12.0)

    sp, pv, out, rate = load_drive_capture(
        str(path), "PGEN1.OUT", "INENC1.VAL", "PCAP.TS_START", "PID1.REAL_OUTPUT"
    )

    assert following_error(sp, pv, rate, "x", out).saturated_fraction(3932.0) == 0.0


def test_percentile_range_spans_the_central_fraction():
    # A uniform 0..100 distribution: the central 80% runs p10..p90 = 80 wide.
    values = np.linspace(0.0, 100.0, 100001)

    assert abs(percentile_range(values, 80.0) - 80.0) < 0.01
    assert abs(percentile_range(values, 90.0) - 90.0) < 0.01
    assert abs(percentile_range(values, 95.0) - 95.0) < 0.01


def test_window_stats_match_the_deltabot_block(tmp_path: Path):
    # 20 kHz for 10 s; a 4..10 s window is 6 s and 120000 samples, which is
    # the shape the rig's existing benchmarks are quoted in.
    n = 200000
    rng = np.random.default_rng(0)
    sp = np.zeros(n)
    pv = rng.normal(-1000.0, 50.0, n)
    error = following_error(sp, pv, 20000.0, "x", nm_per_count=0.000256)
    stats = error.window_stats(4.0, 10.0)

    assert stats.n == 120000
    assert abs(stats.elapsed - 6.0) < 1e-9
    assert (stats.start, stats.end) == (4.0, 10.0)
    # Mean and spread come back in nanometres, not counts.
    assert abs(stats.mean - 1000.0 * 0.000256) < 1e-3
    assert abs(stats.std - 50.0 * 0.000256) < 1e-3
    # Wider percentile ranges cannot be narrower, and none exceeds the max.
    widths = [stats.ranges[s] for s in sorted(stats.ranges)]
    assert widths == sorted(widths)
    assert widths[-1] <= stats.max_range


def test_window_stats_default_to_the_settled_middle():
    error = following_error(np.zeros(20000), np.zeros(20000), 1000.0, "x")
    stats = error.window_stats()

    assert (stats.start, stats.end) == (2.0, 18.0)  # middle 80% of 20 s


def test_a_window_outside_the_capture_is_refused():
    error = following_error(np.zeros(1000), np.zeros(1000), 1000.0, "x")

    with pytest.raises(ValueError, match="selects no samples"):
        error.window_stats(5.0, 9.0)


def test_the_stats_block_reads_like_the_gui():
    error = following_error(np.zeros(2000), np.full(2000, -100.0), 1000.0, "x")
    lines = error.window_stats(0.0, 2.0).lines()

    assert lines[0] == "N: 2000"
    assert lines[1] == "Recorded Time Elapsed: 2.0 seconds."
    assert lines[2] == "Window: 0.0 to 2.0"
    assert lines[3].startswith("Mean: ")
    assert lines[4].startswith("Std Dev: ")
    assert lines[5].startswith("80th Percentile Range: ")
    assert lines[7].startswith("95th Percentile Range: ")
    assert lines[8].startswith("Max Range: ")
    assert "(+/- " in lines[8]


def test_setpoint_and_encoder_are_scaled_separately():
    """
    The bug this exists for: the setpoint is in picometres and the encoder in
    0.256 pm counts, so a stage tracking perfectly reads 3.906 counts per
    setpoint unit. Subtracting the raw values reported ~1.1 million counts
    of 'error' on a run that tracked to 0.13 nm.
    """

    sp = -np.linspace(0.0, 500000.0, 1000)  # pm
    pv = sp / 0.256  # counts: a perfect follow
    error = following_error(
        sp, pv, FS, "x", nm_per_setpoint=0.001, nm_per_count=0.000256
    )

    assert error.rms < 1e-9
    assert abs(float(error.setpoint.min()) + 500.0) < 1e-9  # 500 nm
    assert abs(float(error.position.min()) + 500.0) < 1e-9


def test_the_observed_scale_is_fitted_from_the_raw_capture():
    sp = -np.linspace(0.0, 500000.0, 1000)
    pv = sp / 0.256 + 4483.0  # a perfect follow, plus a standing offset
    error = following_error(sp, pv, FS, "x")

    assert error.observed_counts_per_setpoint is not None
    assert abs(error.observed_counts_per_setpoint - 1 / 0.256) < 1e-9
    assert error.scale_fit is not None and error.scale_fit > 0.99999


def test_a_stationary_setpoint_has_no_scale_to_fit():
    error = following_error(np.zeros(100), np.arange(100.0), FS, "x")

    assert error.observed_counts_per_setpoint is None
    assert error.scale_fit is None


def test_ck3m_style_stats_are_also_given_at_the_reports_5khz():
    from janus_motus.experiment import report_rate_lines

    # A spike on an odd sample is seen at 20 kHz but dropped at 5 kHz, which
    # keeps every 4th sample from the start of the window.
    sp = np.zeros(20_000)
    pos = np.zeros(20_000)
    pos[4001] = -100.0
    error = following_error(sp, pos, 20_000.0, "x")

    lines = report_rate_lines(error, 0.0, 1.0)

    assert lines[0].startswith("CK3M-report style, 0.0 to 1.0 s")
    assert "at 20000 Hz:" in lines[1] and lines[1].endswith("/ 100.000 nm")
    # Sample 4001 is odd, so even 10 kHz decimation misses it.
    assert "at 10000 Hz (every 2):" in lines[2] and lines[2].endswith("/ 0.000 nm")
    assert "at 5000 Hz (every 4):" in lines[3] and lines[3].endswith("/ 0.000 nm")


def test_a_10khz_capture_is_decimated_only_to_5khz():
    from janus_motus.experiment import report_rate_lines

    # Measured from timestamps, a 10 kHz capture is rarely exactly 10 kHz.
    error = following_error(
        np.zeros(10_000), np.zeros(10_000), 10_000.0 * (1 + 1e-9), "x"
    )
    lines = report_rate_lines(error, 0.0, 1.0)

    assert [line.split(":")[0].strip() for line in lines[1:]] == [
        "at 10000 Hz",
        "at 5000 Hz (every 2)",
    ]
