"""
The plant-data campaign: dense random-phase records with held offsets,
references for drift, the dataset index, resume.
"""

import asyncio
import csv
import dataclasses
import json
from pathlib import Path

import numpy as np
import pytest
from tests.test_experiment import SimulatedStage
from tests.test_experiment import (
    _rig_with_loop as rig_with_loop,  # pyright: ignore[reportPrivateUsage]
)
from tests.test_profile import SPEC, ck3m_values, fake_ck3m
from tests.test_profile import _band as band  # pyright: ignore[reportPrivateUsage]

from janus_motus import excitation as ex
from janus_motus.campaign import (
    CampaignConfig,
    MultisineSegment,
    ReferenceSegment,
    check_records,
    line_amplitudes,
    reanalyse_campaign,
    run_campaign,
    steps,
)
from janus_motus.profile import PreflightError, Progress
from rigs import EXAMPLE_RIG


def _campaign(
    tmp_path: Path,
    offsets: tuple[float, ...] = (0.0, 100.0),
    safe_offset: float | tuple[float, float] | None = 200.0,
    offset_fractions: tuple[float, ...] = (),
    baseline: Path | None = None,
    seed: int = 0,
) -> CampaignConfig:
    base = rig_with_loop(tmp_path)
    rig = dataclasses.replace(
        base.rig,
        axes=tuple(
            dataclasses.replace(a, safe_offset=safe_offset) for a in base.rig.axes
        ),
    )
    ref = dataclasses.replace(band(base, "ref", 10.0, 300.0), rig=rig)
    segment = MultisineSegment(
        name="dense",
        f_start=10.0,
        f_end=400.0,
        period=0.5,
        periods=2,
        settle_periods=1,
        amplitude_fraction=0.2,
        levels=(0.5, 1.0),
        offsets=offsets,
        offset_fractions=offset_fractions,
        seed=seed,
    )

    return CampaignConfig(
        name="camp",
        out_dir=tmp_path,
        rig=rig,
        axes=("x", "y"),
        segments=(ReferenceSegment("ref_a"), segment, ReferenceSegment("ref_b")),
        reference_bands=(ref,),
        baseline=baseline,
        ck3m=SPEC,
        raw={"campaign": {"name": "camp", "seed": seed}, "reference_bands": {}},
    )


def _run(campaign: CampaignConfig, **kwargs: object):  # noqa: ANN202
    stage = kwargs.pop("panda", None) or SimulatedStage(campaign.rig)
    read = kwargs.pop("read_ck3m", fake_ck3m(ck3m_values()))

    return asyncio.run(
        run_campaign(campaign, panda=stage, read_ck3m=read, **kwargs)  # type: ignore[arg-type]
    )


def test_dense_and_random_odd_lines():
    dense = ex.grid_lines(10.0, 20.0, 2.0)
    assert np.allclose(dense, np.arange(20, 41) / 2.0)

    odd = ex.grid_lines(1.0, 100.0, 1.0, odd_group=4, seed=3)
    assert np.all(odd % 2 == 1)
    assert odd.size == 50 - 50 // 4  # one of every four odd lines left out
    assert np.array_equal(odd, ex.grid_lines(1.0, 100.0, 1.0, odd_group=4, seed=3))


def test_the_fft_multisine_is_the_summed_one():
    freqs = ex.grid_lines(5.0, 400.0, 0.5)
    phases = ex.random_phases(freqs.size, 1)
    amps = np.linspace(1.0, 0.2, freqs.size)

    fast = ex.multisine_fft(1000.0, 0.5, freqs, phases, amps)

    assert np.allclose(fast, ex.multisine(1000.0, 0.5, freqs, phases, amps))
    with pytest.raises(ValueError, match="whole number of cycles"):
        ex.multisine_fft(1000.0, 0.5, np.array([5.3]), np.zeros(1), np.ones(1))


def test_a_held_offset_fades_in_and_out_with_the_record():
    record = ex.periodic_record(np.ones(10), 1, 3)
    held = ex.held_offset(len(record), 10, 50.0)

    assert held[0] == 0.0 and held[-1] == 0.0
    assert np.all(held[10:40] == 50.0)
    assert np.all(np.diff(held[:11]) >= 0)


def test_every_record_and_reference_is_driven_indexed_and_checked(tmp_path: Path):
    campaign = _campaign(tmp_path)
    lines: list[str] = []

    result = _run(campaign, echo=lines.append)

    record = result.record
    assert record is not None and not result.stopped
    stems = sorted(p.stem for p in (record / "dense").glob("*.h5"))
    assert stems == sorted(
        f"{a}_l{lv:g}_o{o:g}_r1"
        for a in ("x", "y")
        for lv in (0.5, 1.0)
        for o in (0.0, 100.0)
    )
    for ref in ("ref_a", "ref_b"):
        assert (record / ref / "ref" / "x_multisine.h5").exists()
        assert (record / ref / "ref" / "y_multisine_frf.npz").exists()

    with (record / "records.csv").open() as f:
        rows = list(csv.DictReader(f))
    assert len(rows) == len(steps(campaign)) == 12
    assert [r["started"] for r in rows] == sorted(r["started"] for r in rows)
    assert {r["kind"] for r in rows} == {"multisine", "reference"}

    meta = json.loads((record / "dense" / "x_l1_o100_r1.json").read_text())
    assert meta["offset_counts"] == 100.0
    assert abs(meta["command_peak_counts"] - (100.0 + 0.2 * 500.0)) < 1e-9
    out = meta["analysis"]["outputs"]
    # Every line seen on the noiseless driven axis; the offset held it up.
    assert out["x"]["lines_seen"] == out["x"]["lines"] == 196
    assert out["x"]["held_um"] > 0.0
    assert (
        abs(
            json.loads((record / "dense" / "x_l1_o0_r1.json").read_text())["analysis"][
                "outputs"
            ]["x"]["held_um"]
        )
        < 0.01 * out["x"]["held_um"]
    )
    # Each record is its own realisation, reproducible from its seed.
    seeds = [r["seed"] for r in rows if r["kind"] == "multisine"]
    assert len(set(seeds)) == len(seeds)
    with np.load(record / "dense" / "x_l1_o100_r1_lines.npz") as data:
        assert np.allclose(data["phases"], ex.random_phases(196, int(meta["seed"])))

    report = (record / "report.md").read_text()
    assert "## Segment dense" in report
    assert "## Drift between references" in report
    assert "ref_b / ref_a" in report
    assert "Captures complete: 12/12" in report
    assert any(line.startswith("[12/12] y ref_b") for line in lines)


def test_a_record_agrees_with_a_baseline_of_the_same_stage(tmp_path: Path):
    first = _run(_campaign(tmp_path / "a", offsets=(0.0,))).record
    assert first is not None
    baseline = tmp_path / "baseline"
    baseline.mkdir()
    for axis in ("x", "y"):
        with np.load(first / "dense" / f"{axis}_l1_o0_r1_frf.npz") as data:
            arrays = {
                "freqs": data["freqs"],
                f"H_{axis}": data[f"H_{axis}"],
                f"snr_db_{axis}": np.full(data["freqs"].size, 60.0),
            }
        np.savez(baseline / f"{axis}_stitched.npz", **arrays)  # pyright: ignore[reportArgumentType]

    again = _campaign(tmp_path / "b", offsets=(0.0,), baseline=baseline, seed=50)
    record = _run(again).record

    assert record is not None
    meta = json.loads((record / "dense" / "y_l0.5_o0_r1.json").read_text())
    regions = [r for r in meta["analysis"]["vs_baseline"] if r["lines"]]
    assert regions
    for region in regions:
        assert abs(region["gain_ratio"] - 1.0) < 0.01
        assert abs(region["phase_deg"]) < 1.0


def test_inverse_gain_shapes_the_lines_by_the_baseline(tmp_path: Path):
    baseline = tmp_path / "baseline"
    baseline.mkdir()
    freqs = np.array([10.0, 100.0, 400.0])
    np.savez(
        baseline / "x_stitched.npz",
        freqs=freqs,
        H_x=np.array([100.0, 10.0, 1.0], np.complex128),
        snr_db_x=np.full(3, 60.0),
    )
    campaign = _campaign(tmp_path, baseline=baseline)
    segment = dataclasses.replace(
        campaign.segments[1], inverse_gain=0.5, max_boost_db=60.0
    )
    assert isinstance(segment, MultisineSegment)

    weights = line_amplitudes(campaign, segment, "x", freqs)

    assert np.allclose(weights, [0.1, np.sqrt(0.1), 1.0])
    capped = dataclasses.replace(segment, max_boost_db=10.0)
    assert np.isclose(line_amplitudes(campaign, capped, "x", freqs)[0], 10 ** (-0.5))


def test_offsets_past_the_rig_limits_stop_the_run_before_anything_is_driven(
    tmp_path: Path,
):
    none_allowed = _campaign(tmp_path, safe_offset=None)
    assert any("no safe_offset" in p for p in check_records(none_allowed))
    too_far = _campaign(tmp_path, offsets=(-300.0,))
    assert any("over x's safe_offset -200" in p for p in check_records(too_far))
    over_sum = _campaign(tmp_path, offsets=(190.0,))
    assert any("peak is past x's safe_offset 200" in p for p in check_records(over_sum))

    stage = SimulatedStage(too_far.rig)
    with pytest.raises(PreflightError, match="safe_offset"):
        _run(too_far, panda=stage)
    assert stage.table == []


def test_lopsided_limits_and_offset_fractions(tmp_path: Path):
    lopsided = _campaign(tmp_path, offsets=(-300.0, 100.0), safe_offset=(-400.0, 200.0))
    assert check_records(lopsided) == []
    past = _campaign(tmp_path, offsets=(250.0,), safe_offset=(-400.0, 200.0))
    assert any("over x's safe_offset 200" in p for p in check_records(past))

    fractions = _campaign(
        tmp_path,
        offsets=(0.0,),
        offset_fractions=(-1.0, -0.5, 0.5, 1.0),
        safe_offset=(-400.0, 200.0),
    )
    assert check_records(fractions) == []
    segment = fractions.segments[1]
    assert isinstance(segment, MultisineSegment)
    peak = 0.2 * 1.0 * 500.0  # amplitude_fraction x level x safe_amplitude
    held = segment.axis_offsets(fractions.rig, "x", 1.0)
    assert held == [-(400 - peak), -(400 - peak) / 2, (200 - peak) / 2, 200 - peak]
    offsets = {r.offset for r in segment.records(fractions.rig, ["x"])}
    assert len(offsets) == 8  # four per level, each level its own room
    with pytest.raises(ValueError, match="not both"):
        dataclasses.replace(segment, offsets=(100.0,))


def test_a_stopped_campaign_resumes_where_it_left_off(tmp_path: Path):
    campaign = _campaign(tmp_path, offsets=(0.0,))
    stop = asyncio.Event()

    def press_during_third(line: str) -> None:
        if line.startswith("[3/"):
            stop.set()

    first = _run(campaign, stop=stop, echo=press_during_third)
    record = first.record
    assert record is not None and first.stopped
    assert len(Progress.load(record).captures) == 2
    assert (
        "Captures complete: 2/8 (stopped early)" in (record / "report.md").read_text()
    )

    second = _run(campaign, resume=record)

    assert second.record == record and not second.stopped
    assert len(Progress.load(record).captures) == 8
    assert (record / "dense" / "x_l0.5_o0_r1.stopped-1.h5").exists()
    with (record / "records.csv").open() as f:
        rows = list(csv.DictReader(f))
    assert sum(r["stopped"] == "True" for r in rows) == 1
    assert len(Progress.load(record).sessions) == 2


def test_resume_refuses_a_changed_campaign(tmp_path: Path):
    record = _run(_campaign(tmp_path, offsets=(0.0,))).record
    assert record is not None

    with pytest.raises(ValueError, match="campaign has changed"):
        _run(_campaign(tmp_path, offsets=(0.0,), seed=9), resume=record)


def test_a_dry_run_checks_and_drives_nothing(tmp_path: Path):
    campaign = _campaign(tmp_path)
    stage = SimulatedStage(campaign.rig)

    result = _run(
        campaign,
        panda=stage,
        dry_run=True,
        read_ck3m=fake_ck3m(ck3m_values(**{"Motor[2]_Servo_Kp": 0.0})),
    )

    assert result.record is not None
    assert "Motor[2] (y) has Servo.Kp 0" in result.checks.problems[0]
    assert "NOT READY" in (result.record / "plan.md").read_text()
    assert stage.table == []


def test_a_campaign_is_reanalysed_from_its_captures(tmp_path: Path):
    campaign = _campaign(tmp_path, offsets=(0.0,))
    record = _run(campaign).record
    assert record is not None
    meta_path = record / "dense" / "x_l1_o0_r1.json"
    meta = json.loads(meta_path.read_text())
    del meta["analysis"]
    meta_path.write_text(json.dumps(meta))
    (record / "report.md").unlink()

    reanalyse_campaign(campaign, record)

    assert "analysis" in json.loads(meta_path.read_text())
    assert (record / "report.md").exists()


def test_an_unknown_campaign_field_is_refused(tmp_path: Path):
    config = tmp_path / "c.json"
    config.write_text(
        json.dumps(
            {
                "name": "c",
                "rig": str(EXAMPLE_RIG),
                "segments": [{"name": "s", "f_start": 5, "f_end": 10, "perod": 1}],
            }
        )
    )
    with pytest.raises(ValueError, match=r"unknown fields \['perod'\]"):
        CampaignConfig.from_json(config)
