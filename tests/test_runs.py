"""
Run records: every run in its own directory, and re-analysis beside it.
"""

import asyncio
from datetime import datetime
from pathlib import Path

import pytest
from tests.test_drive import CapturingPanda, drive_config

from janus_motus.config import LATEST
from janus_motus.experiment import (
    find_capture,
    is_injection,
    reanalyse_drive,
    run_drive,
)

T0 = datetime(2026, 10, 5, 10, 15, 30)


def test_each_run_gets_its_own_timestamped_directory(tmp_path: Path):
    config = drive_config(tmp_path)
    run = config.new_run_dir(T0)

    assert run == config.record_dir() / "20261005-101530"
    assert run.is_dir()


def test_two_runs_in_the_same_second_do_not_share(tmp_path: Path):
    config = drive_config(tmp_path)
    first = config.new_run_dir(T0)
    second = config.new_run_dir(T0)
    third = config.new_run_dir(T0)

    assert len({first, second, third}) == 3
    assert second.name == "20261005-101530-2"
    assert third.name == "20261005-101530-3"


def test_latest_follows_the_newest_run(tmp_path: Path):
    config = drive_config(tmp_path)
    config.new_run_dir(T0)
    newer = config.new_run_dir(datetime(2026, 10, 5, 11, 0, 0))

    assert (config.record_dir() / LATEST).is_symlink()
    assert config.latest_run_dir() == newer.resolve()


def test_latest_with_no_runs_says_so(tmp_path: Path):
    with pytest.raises(FileNotFoundError, match="No runs recorded"):
        drive_config(tmp_path).latest_run_dir()


def test_a_second_drive_run_leaves_the_first_intact(tmp_path: Path):
    """
    The failure this exists for: a good capture was overwritten by the next
    run and survived only in conversation.
    """

    config = drive_config(tmp_path)
    asyncio.run(run_drive(config, panda=CapturingPanda(tmp_path, lag=7.0)))
    first = config.latest_run_dir()
    first_report = (first / "report.md").read_text()

    asyncio.run(run_drive(config, panda=CapturingPanda(tmp_path, lag=40.0)))
    second = config.latest_run_dir()

    assert first != second
    assert (first / "report.md").read_text() == first_report
    assert (first / "x_trajectory.h5").exists()
    assert (second / "x_trajectory.h5").exists()


def test_reanalysis_writes_beside_the_capture_and_keeps_the_report(tmp_path: Path):
    config = drive_config(tmp_path)
    asyncio.run(run_drive(config, panda=CapturingPanda(tmp_path, lag=7.0)))
    run = config.latest_run_dir()
    original = (run / "report.md").read_text()

    written = reanalyse_drive(config, "x", str(run / "x_trajectory.h5"))

    assert {p.name for p in written} == {
        "x_following_reanalysed.svg",
        "reanalysis.md",
    }
    assert all(p.parent == run for p in written)
    # The run's own report, with its gain read-back, is untouched.
    assert (run / "report.md").read_text() == original


def test_find_capture_accepts_a_file_a_run_or_latest(tmp_path: Path):
    config = drive_config(tmp_path)
    run = config.new_run_dir(T0)
    h5 = run / "x_trajectory.h5"
    h5.touch()

    assert find_capture(config, h5) == h5
    assert find_capture(config, run) == h5
    assert find_capture(config, Path(LATEST)).resolve() == h5.resolve()


def test_a_run_with_several_captures_must_be_named(tmp_path: Path):
    config = drive_config(tmp_path)
    run = config.new_run_dir(T0)
    (run / "x_trajectory.h5").touch()
    (run / "y_trajectory.h5").touch()

    with pytest.raises(ValueError, match="holds 2 captures"):
        find_capture(config, run)


def test_injection_captures_are_told_apart_by_name():
    # Not by their datasets: PCAP capture settings persist on the board, so a
    # drive run after an injection still records the injection's CALC output.
    assert is_injection("run/x_injection.h5")
    assert not is_injection("run/x_trajectory.h5")


def test_a_capture_of_unknown_kind_is_refused():
    with pytest.raises(ValueError, match="Cannot tell what kind of run"):
        is_injection("run/something.h5")


def test_a_refused_run_leaves_no_empty_directory(tmp_path: Path):
    """
    A config that cannot run must fail before its run directory exists;
    otherwise 'latest' moves onto an empty directory and hides the last
    real run from 'analyse'.
    """

    import dataclasses

    config = drive_config(tmp_path)
    asyncio.run(run_drive(config, panda=CapturingPanda(tmp_path, lag=7.0)))
    good = config.latest_run_dir()

    too_far = dataclasses.replace(
        config,
        trajectory=dataclasses.replace(config.require_trajectory(), amplitude=1e9),
    )
    with pytest.raises(ValueError, match="safe travel"):
        asyncio.run(run_drive(too_far, dry_run=True))

    assert config.latest_run_dir() == good
    assert [
        d.name
        for d in config.record_dir().iterdir()
        if d.is_dir() and not d.is_symlink()
    ] == [good.name]
