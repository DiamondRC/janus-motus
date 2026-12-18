from __future__ import annotations

import asyncio
import csv
import dataclasses
import json
from pathlib import Path
from typing import Any

import numpy as np
import pytest

from janus_motus import signals
from janus_motus.campaign import (
    CampaignConfig,
    ClosedLoopSegment,
    SignalSegment,
    build_signal,
    check_records,
    run_campaign,
    steps,
)
from janus_motus.profile import PreflightError
from janus_motus.travel import EncoderLostError
from rigs import EXAMPLE_RIG, SimBoard, deltabot, spring_plant

# The stage the simulated board plays: the example rig's static spring, y
# taking a little of x, the readings 0.05 um noisy.
PLANT = spring_plant(deltabot(), coupling={("y", "x"): 0.02}, noise_um=0.05)
GAIN = PLANT.matrix()


def _baseline(folder: Path) -> Path:
    """
    A stitched profile of the static spring the simulated board plays:
    flat gains.
    """

    folder.mkdir(exist_ok=True)
    freqs = np.geomspace(5.0, 9000.0, 200)
    for j, drive in enumerate("xyz"):
        arrays = {"freqs": freqs}
        for i, out in enumerate("xyz"):
            arrays[f"H_{out}"] = np.full(freqs.size, GAIN[i, j] * 1000.0, complex)
            arrays[f"snr_db_{out}"] = np.full(freqs.size, 60.0)
        np.savez(folder / f"{drive}_stitched.npz", **arrays)  # pyright: ignore[reportArgumentType]
    return folder


def _segments() -> tuple[SignalSegment, ...]:
    return (
        SignalSegment("quiet", "quiet", groups=(("x",),), seconds=0.2),
        SignalSegment(
            "mimo",
            "mimo",
            groups=(("x", "y"),),
            f_start=20.0,
            f_end=400.0,
            period=0.2,
            periods=2,
            amplitude_fraction=0.2,
            seed=3,
        ),
        SignalSegment(
            "noise",
            "noise",
            groups=(("x",), ("x", "y")),
            bands=((5.0, 400.0, 0.0), (5.0, 50.0, -3.0)),
            records=2,
            seconds=0.4,
            seed=4,
        ),
        SignalSegment(
            "moves", "moves", groups=(("y",),), count=4, dwell_s=(0.02, 0.05), seed=5
        ),
        SignalSegment(
            "sweep",
            "sweep",
            groups=(("x",),),
            sweep_period_s=0.3,
            cycles=1,
            bands=((5.0, 200.0, 0.0),),
        ),
    )


def _campaign(tmp_path: Path, **changes: Any) -> CampaignConfig:
    rig = deltabot()
    campaign = CampaignConfig(
        name="signals",
        out_dir=tmp_path / "runs",
        rig=rig,
        axes=("x", "y"),
        segments=_segments(),
        baseline=_baseline(tmp_path / "baseline"),
    )
    return dataclasses.replace(campaign, **changes)


def _run(campaign: CampaignConfig, stage: SimBoard) -> Path:
    result = asyncio.run(run_campaign(campaign, panda=stage))  # type: ignore[arg-type]
    assert result.record is not None
    return result.record


def _stage(campaign: CampaignConfig) -> SimBoard:
    return SimBoard(campaign.rig, PLANT)


def test_interleaved_lines_never_share():
    freqs = np.arange(1, 101, dtype=float)
    split = signals.interleaved(freqs, 3, seed=1)
    joined = np.sort(np.concatenate(split))
    assert np.array_equal(joined, freqs)
    assert all(abs(len(s) - 100 / 3) <= 1 for s in split)


def test_moves_and_sweep_start_and_end_at_zero():
    cmd, log = signals.moves(1000.0, -100.0, 200.0, 5, seed=1)
    assert cmd[0] == 0.0 and cmd[-1] == 0.0
    assert len(log) == 6 and log[-1]["to"] == 0.0
    assert -100.0 <= cmd.min() and cmd.max() <= 200.0
    s = signals.sweep(1000.0, 1.0, 2, -300.0, 100.0)
    assert s[0] == 0.0 and s[-1] == 0.0
    assert np.isclose(s.min(), -300.0, atol=1) and np.isclose(s.max(), 100.0, atol=1)


def test_every_signal_kind_runs_and_is_indexed(tmp_path: Path):
    campaign = _campaign(tmp_path)
    stage = _stage(campaign)
    record = _run(campaign, stage)

    with (record / "records.csv").open() as f:
        rows = list(csv.DictReader(f))
    kinds = [r["kind"] for r in rows]
    assert kinds.count("quiet") == 1 and kinds.count("mimo") == 1
    assert kinds.count("noise") == 4 and kinds.count("moves") == 1
    assert kinds.count("sweep") == 1
    assert {r["axes"] for r in rows if r["kind"] == "noise"} == {"x", "x+y"}

    mimo = json.loads((record / "mimo" / "xy_l1_r1.json").read_text())
    pairs = mimo["analysis"]["pairs"]
    assert set(pairs) == {f"{o}<-{i}" for o in "xyz" for i in "xy"}
    assert pairs["x<-x"]["lines_seen"] == pairs["x<-x"]["lines"]
    frf = np.load(record / "mimo" / "xy_l1_r1_frf.npz")
    assert np.allclose(np.abs(frf["H_x_from_x"]), GAIN[0, 0] * 1000.0, rtol=0.02)
    # x into y is a 2% coupling, close to the fake's noise line by line.
    cross = float(np.median(np.abs(frf["H_y_from_x"])))
    assert abs(cross - GAIN[1, 0] * 1000.0) < 0.2 * GAIN[1, 0] * 1000.0

    # The prediction matches what the static spring did.
    moves = json.loads((record / "moves" / "y_l1_r1.json").read_text())
    measured = moves["analysis"]["outputs"]["y"]
    predicted = moves["predicted_um"]["y"]
    assert abs(measured["max_um"] - predicted[1]) < 2.0
    assert "rest_counts" in measured
    report = (record / "report.md").read_text()
    assert "Segment moves (moves)" in report and "pred max" in report
    assert "y<-x" in report


def test_moves_are_scaled_to_stay_inside_the_stops(tmp_path: Path):
    campaign = _campaign(tmp_path)
    tight = tuple(
        dataclasses.replace(a, stops_um=(-300.0, 300.0)) for a in campaign.rig.axes
    )
    campaign = dataclasses.replace(
        campaign, rig=dataclasses.replace(campaign.rig, axes=tight)
    )
    built = build_signal(
        campaign,
        [s.signal for s in steps(campaign) if s.signal and s.signal.kind == "moves"][0],
    )
    low, high = campaign.allowed_um("y")
    assert built.scaled_by < 1.0
    assert low <= built.predicted["y"][0] and built.predicted["y"][1] <= high


def test_a_driven_encoder_lost_halts_the_campaign(tmp_path: Path):
    campaign = _campaign(tmp_path, axes=("x",))
    stage = _stage(campaign)
    stage.drop_link("z", 1)  # z is never driven here: recorded, not halted
    record = _run(campaign, stage)
    with (record / "records.csv").open() as f:
        assert all(r["links_lost"] == "z" for r in csv.DictReader(f))

    campaign = _campaign(
        tmp_path,
        axes=("x", "y"),
        segments=_segments()[:1]
        + (SignalSegment("zmoves", "moves", groups=(("z",),), count=2, seed=1),),
    )
    campaign = dataclasses.replace(campaign, axes=("x", "y", "z"))
    stage = _stage(campaign)
    stage.drop_link("z", 2)
    with pytest.raises(EncoderLostError, match="z's encoder dropped"):
        _run(campaign, stage)
    report = (campaign.record_dir() / "latest" / "report.md").read_text()
    assert "STOPPED" in report


def test_an_unhealthy_encoder_is_refused_before_driving(tmp_path: Path):
    campaign = _campaign(tmp_path)
    stage = _stage(campaign)
    stage.fields["INENC2.HEALTH"] = "Error bit active (for BISS)"
    with pytest.raises(PreflightError, match="INENC2"):
        _run(campaign, stage)
    assert stage.captures == 0


def test_groups_past_the_pgens_are_refused(tmp_path: Path):
    campaign = _campaign(tmp_path)
    one = dataclasses.replace(campaign.rig, extra_pgens=())
    problems = check_records(dataclasses.replace(campaign, rig=one))
    assert any("needs 2 PGENs" in p for p in problems)


def test_a_closed_loop_step_runs_the_drive_under_the_segment(tmp_path: Path):
    from janus_motus.campaign import (  # pyright: ignore[reportPrivateUsage]
        Step,
        run_closed_loop,
    )
    from test_drive import RIG, CapturingPanda

    drive = tmp_path / "small_drive.json"
    drive.write_text(
        json.dumps(
            {
                "name": "small_drive",
                "rig": str(EXAMPLE_RIG),
                "axes": ["x"],
                "trajectory": {
                    "duration": 0.1,
                    "zero_pad": 0.02,
                    "slope": 0.01,
                    "amplitude": 1000.0,
                    "smoothing": 0.0,
                },
            }
        )
    )
    segment = ClosedLoopSegment("closed_loop", (drive,))
    campaign = CampaignConfig(
        name="cl", out_dir=tmp_path / "runs", rig=RIG, axes=("x",), segments=(segment,)
    )
    record = tmp_path / "record"
    (record / "closed_loop").mkdir(parents=True)
    lines: list[str] = []
    halted = asyncio.run(
        run_closed_loop(
            campaign,
            CapturingPanda(tmp_path),  # type: ignore[arg-type]
            record,
            Step(segment, "pid", drive=drive),
            None,
            lines.append,
            1,
            1,
        )
    )
    assert halted == ""
    meta = json.loads((record / "closed_loop" / "small_drive.json").read_text())
    assert meta["kind"] == "closed_loop" and meta["axes"] == "x"
    assert (record / meta["file"]).exists()
    assert (record / meta["run"] / "report.md").exists()


def test_a_seed_offset_gives_new_realisations_but_the_same_references(tmp_path: Path):
    campaign = _campaign(tmp_path, raw={"campaign": {}})
    moved = campaign.with_seed_offset(100)
    first = [s.signal for s in steps(campaign) if s.signal and s.signal.kind == "moves"]
    second = [s.signal for s in steps(moved) if s.signal and s.signal.kind == "moves"]
    assert [r.seed + 100 for r in first if r] == [r.seed for r in second if r]
    assert moved.raw["campaign"]["seed_offset"] == 100
    a = build_signal(campaign, first[0]).tables  # type: ignore[arg-type]
    b = build_signal(moved, second[0]).tables  # type: ignore[arg-type]
    assert a != b
    assert campaign.with_seed_offset(0) is campaign
