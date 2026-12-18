"""
Encoder capture SCALE: set for a drive so position records in the PID's own
units, put back afterwards, and understood by every reader of the file.
"""

import asyncio
from pathlib import Path

import numpy as np
from tests.test_drive import RIG, CapturingPanda, FakePanda, drive_config

from janus_motus.experiment import analyse_drive, run_drive
from janus_motus.following import load_capture_scales, load_scales_before
from janus_motus.panda import run_trajectory_capture
from janus_motus.plotdata import load_capture


def test_a_drive_captures_position_in_setpoint_units_and_restores_after():
    panda = FakePanda()
    asyncio.run(run_trajectory_capture(panda, RIG, ["0"], "x.h5"))
    c = panda.calls

    # Read before written, set for the capture, put back after it.
    set_at = c.index(("put", "INENC1.VAL.SCALE", "0.256"))
    assert c.index(("get", "INENC1.VAL.SCALE")) < set_at
    assert set_at < panda.index(("arm",))
    assert c.index(("put", "INENC1.VAL.SCALE", "1")) > c.index(("capture", "x.h5"))
    # Every encoder, so cross-coupled axes record in the same units.
    assert ("put", "INENC2.VAL.SCALE", "0.256") in c
    # And the board ends as it was found.
    assert panda.scales == {"INENC1.VAL": "1", "INENC2.VAL": "1"}


def test_the_capture_records_the_scale_it_was_taken_with():
    asyncio.run(run_trajectory_capture(FakePanda(), RIG, ["0"], "x.h5"))

    assert load_capture_scales("x.h5") == {"INENC1.VAL": 0.256, "INENC2.VAL": 0.256}
    assert load_scales_before("x.h5") == {"INENC1.VAL": 1.0, "INENC2.VAL": 1.0}


def test_a_scale_left_set_by_hand_is_restored_and_reported(tmp_path: Path):
    """
    The case this exists for: someone sets the capture scale on the board by
    hand and forgets. The run still uses the right scale, puts the board back
    as it was found, and says it was found that way.
    """

    config = drive_config(tmp_path)
    panda = CapturingPanda(tmp_path)
    panda.scales["INENC1.VAL"] = "0.256"  # left over from a manual session

    asyncio.run(run_drive(config, panda=panda))

    assert panda.scales["INENC1.VAL"] == "0.256"  # as it was found
    assert panda.scales["INENC2.VAL"] == "1"
    report = (config.latest_run_dir() / "report.md").read_text()
    assert "INENC1.VAL.SCALE was 0.256 on the board before this run" in report


def test_a_clean_board_raises_no_warning(tmp_path: Path):
    config = drive_config(tmp_path)
    asyncio.run(run_drive(config, panda=CapturingPanda(tmp_path)))

    report = (config.latest_run_dir() / "report.md").read_text()
    assert "INENC1.VAL captured at SCALE 0.256, in setpoint units" in report
    assert "WARNING" not in report


def _raw_and_scaled(tmp_path: Path) -> tuple[Path, Path]:
    import h5py

    from janus_motus.following import stamp_capture_scales

    n = 2001
    t = np.arange(n) / 20000.0
    sp = np.linspace(0.0, -1000.0, n)
    counts = sp / 0.256 + 40.0 * np.sin(2 * np.pi * 300 * t)
    paths: list[Path] = []
    for name, scale in (("raw", 1.0), ("scaled", 0.256)):
        run = tmp_path / name
        run.mkdir()
        path = run / "x_trajectory.h5"
        with h5py.File(path, "w") as f:
            f["PGEN1.OUT.Value"] = sp
            f["INENC1.VAL.Value"] = counts * scale
            f["PCAP.TS_START.Value"] = t
        if scale != 1.0:
            stamp_capture_scales(str(path), {"INENC1.VAL": scale})
        paths.append(path)
    return paths[0], paths[1]


def test_scaled_and_raw_captures_of_the_same_motion_analyse_identically(tmp_path: Path):
    config = drive_config(tmp_path)
    raw, scaled = _raw_and_scaled(tmp_path)

    a = analyse_drive(config, "x", str(raw))
    b = analyse_drive(config, "x", str(scaled))

    assert np.allclose(a.error, b.error)
    assert np.allclose(a.position, b.position)
    assert abs(a.rms - b.rms) < 1e-12


def test_the_viewer_reads_a_scaled_capture_in_nm(tmp_path: Path):
    config = drive_config(tmp_path)
    raw, scaled = _raw_and_scaled(tmp_path)

    a = load_capture(raw, config)
    b = load_capture(scaled, config)

    assert "Scales check out" in b.note
    err_a = next(s for s in a.series if s.key == "error_nm").values
    err_b = next(s for s in b.series if s.key == "error_nm").values
    assert np.allclose(err_a, err_b)
