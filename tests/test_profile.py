"""
The profile: pre-flight checks, every band on every axis, resume, stitching.
"""

import asyncio
import dataclasses
import json
from collections.abc import Sequence
from pathlib import Path

import numpy as np
import pytest
from tests.test_experiment import SimulatedStage
from tests.test_experiment import (
    _rig_with_loop as rig_with_loop,  # pyright: ignore[reportPrivateUsage]
)
from typer.testing import CliRunner

from janus_motus.__main__ import app
from janus_motus.ck3m import Ck3mSpec, Ck3mValue
from janus_motus.config import ExperimentConfig, MultisineSpec
from janus_motus.profile import (
    BandLines,
    PreflightError,
    ProfileConfig,
    Progress,
    judge_ck3m,
    reanalyse_profile,
    run_profile,
    stitch,
)

SPEC = Ck3mSpec(name="c", host="h", axis_motors={"x": 1, "y": 2, "z": 3})
PHASE = 20000.3385543823


def ck3m_values(**changes: float) -> dict[str, float]:
    values = {"Gate3[0].PhaseFreq": PHASE, "Gate3[0].ServoClockDiv": 0.0}
    for m in (1, 2, 3):
        values |= {
            f"Motor[{m}].ClosedLoop": 1.0,
            f"Motor[{m}].AmpEna": 1.0,
            f"Motor[{m}].Servo.Kp": 1.0,
        }

    return values | {k.replace("_", "."): v for k, v in changes.items()}


def fake_ck3m(values: dict[str, float]):  # noqa: ANN201
    async def read(_spec: Ck3mSpec, names: Sequence[str]) -> list[Ck3mValue]:
        return [Ck3mValue(n, repr(values[n])) for n in names]

    return read


def _band(base: ExperimentConfig, name: str, lo: float, hi: float) -> ExperimentConfig:
    spec = MultisineSpec(
        f_start=lo,
        f_end=hi,
        lines=0,
        lines_per_octave=8,
        period=0.5,
        amplitude_fraction=0.1,
        periods=8,
        settle_periods=2,
        pre_emphasis_db_oct=0.0,
        pre_emphasis_pivot=100.0,
    )

    return dataclasses.replace(base, name=name, chirp=None, multisine=spec)


def _profile(tmp_path: Path, ck3m: Ck3mSpec | None = SPEC) -> ProfileConfig:
    base = rig_with_loop(tmp_path)
    bands = (_band(base, "low", 10.0, 100.0), _band(base, "high", 80.0, 400.0))

    return ProfileConfig(
        name="prof", out_dir=tmp_path, axes=("x", "y"), bands=bands, ck3m=ck3m
    )


def _run(profile: ProfileConfig, **kwargs: object):  # noqa: ANN202
    stage = kwargs.pop("panda", None) or SimulatedStage(profile.rig)
    read = kwargs.pop("read_ck3m", fake_ck3m(ck3m_values()))

    return asyncio.run(
        run_profile(profile, panda=stage, read_ck3m=read, **kwargs)  # type: ignore[arg-type]
    )


def test_every_band_on_every_axis_is_captured_and_stitched(tmp_path: Path):
    profile = _profile(tmp_path)
    lines: list[str] = []

    result = _run(profile, echo=lines.append)

    record = result.record
    assert record is not None and not result.stopped
    assert set(Progress.load(record).done) == {
        ("x", "low"),
        ("x", "high"),
        ("y", "low"),
        ("y", "high"),
    }
    for band in ("low", "high"):
        assert (record / band / "x_multisine.h5").exists()
        assert (record / band / "y_multisine.h5").exists()
        assert "every line present" in (record / band / "report.md").read_text()

    with np.load(record / "x_stitched.npz") as data:
        freqs = data["freqs"]
    assert freqs[0] < 12.0 and freqs[-1] > 350.0
    assert np.all(np.diff(freqs) > 0)  # shared lines kept once
    # The same stage in both bands: each overlap agrees.
    report = (record / "report.md").read_text()
    assert "low/high, x (driven)" in report
    assert "DISAGREE" not in report
    assert "CK3M servo 20,000 Hz" in report
    assert "x: Motor[1] running, Servo.Kp 1." in report
    assert (record / "x_stitched_x.svg").exists()
    assert (record / "y_stitched.csv").exists()
    assert any("[4/4] y high" in line for line in lines)


def test_a_pass_through_at_kp_0_stops_the_run_before_anything_is_driven(
    tmp_path: Path,
):
    profile = _profile(tmp_path)
    stage = SimulatedStage(profile.rig)

    with pytest.raises(PreflightError, match=r"Motor\[2\] \(y\) has Servo.Kp 0"):
        _run(
            profile,
            panda=stage,
            read_ck3m=fake_ck3m(ck3m_values(**{"Motor[2]_Servo_Kp": 0.0})),
        )

    assert stage.table == []
    assert not profile.record_dir().exists()


def test_ck3m_checks():
    good = judge_ck3m(SPEC, ["x"], dict(ck3m_values()), 20000.0)
    assert good.problems == ()

    slow = judge_ck3m(
        SPEC, ["x"], dict(ck3m_values(**{"Gate3[0]_ServoClockDiv": 1.0})), 20000.0
    )
    assert "below the 20,000 Hz open-loop command rate" in slow.problems[0]

    stopped = ck3m_values(**{"Motor[3]_AmpEna": 0.0})
    not_running = judge_ck3m(SPEC, ["z"], dict(stopped), 20000.0)
    assert "is not running" in not_running.problems[0]

    unmapped = Ck3mSpec(name="c", host="h", axis_motors={"x": 1})
    assert (
        "names no motor for y"
        in judge_ck3m(unmapped, ["y"], dict(ck3m_values()), 20000.0).problems[0]
    )


def test_a_stopped_run_resumes_where_it_left_off(tmp_path: Path):
    profile = _profile(tmp_path)
    stop = asyncio.Event()

    def press_during_second(line: str) -> None:
        if line.startswith("[2/4]"):
            stop.set()  # during x high: kept, not done

    first = _run(profile, stop=stop, echo=press_during_second)
    record = first.record
    assert record is not None and first.stopped
    assert Progress.load(record).done == (("x", "low"),)
    assert "STOPPED" in (record / "report.md").read_text()
    assert "NOT YET CAPTURED: high" in (record / "report.md").read_text()

    second = _run(profile, resume=record)

    assert second.record == record
    assert len(Progress.load(record).done) == 4
    assert (record / "high" / "x_multisine.stopped-1.h5").exists()
    assert (record / "high" / "x_multisine.h5").exists()
    assert "NOT YET CAPTURED" not in (record / "report.md").read_text()
    assert len(Progress.load(record).sessions) == 2


def test_resume_refuses_a_config_changed_since(tmp_path: Path):
    profile = _profile(tmp_path)
    record = _run(profile).record
    assert record is not None
    band = profile.bands[1]
    louder = dataclasses.replace(
        band,
        multisine=dataclasses.replace(band.require_multisine(), amplitude_fraction=0.2),
    )
    changed = dataclasses.replace(profile, bands=(profile.bands[0], louder))

    with pytest.raises(ValueError, match="config has changed"):
        _run(changed, resume=record)


def test_a_dry_run_previews_and_reports_problems_without_driving(tmp_path: Path):
    profile = _profile(tmp_path)
    stage = SimulatedStage(profile.rig)

    result = _run(
        profile,
        panda=stage,
        dry_run=True,
        read_ck3m=fake_ck3m(ck3m_values(**{"Motor[1]_ClosedLoop": 0.0})),
    )

    assert result.record is not None
    assert (result.record / "low" / "x_multisine_preview.svg").exists()
    assert (result.record / "profile.json").exists()
    assert "Motor[1] (x) is not running" in result.checks.problems[0]
    assert stage.table == []


def test_a_profile_run_is_reanalysed_and_restitched(tmp_path: Path):
    profile = _profile(tmp_path)
    record = _run(profile).record
    assert record is not None
    (record / "x_stitched.npz").unlink()

    reanalyse_profile(profile, record)

    assert (record / "x_stitched.npz").exists()
    assert (record / "low" / "report_original.md").exists()


def _lines(band: str, freqs: list[float], snr: list[float], gain: float) -> BandLines:
    f = np.array(freqs)
    h = gain * np.exp(1j * np.radians(10.0)) * np.ones(f.size, np.complex128)

    return BandLines(band, f, {"x": h}, {"x": np.array(snr)})


def test_stitch_keeps_the_better_line_and_compares_the_overlap():
    low = _lines("low", [10.0, 20.0, 40.0], [50.0, 40.0, 15.0], 1.0)
    # As the estimator gives them back: k * fs / N, micro-hertz off the design.
    high = _lines("high", [20.000002, 39.999998, 80.0], [30.0, 35.0, 45.0], 1.05)

    stitched, overlaps = stitch([low, high])

    assert np.allclose(stitched.freqs, [10.0, 20.0, 40.0, 80.0])
    assert list(stitched.source["x"]) == [0, 0, 1, 1]
    assert list(stitched.snr_db["x"]) == [50.0, 40.0, 35.0, 45.0]
    (o,) = overlaps
    assert np.allclose(o.freqs, [20.0, 40.0])
    assert list(o.both_seen) == [True, False]  # low sees 40 Hz at only 15 dB
    m = o.medians()
    assert m is not None and abs(m[0] - 1.05) < 1e-9 and abs(m[1]) < 1e-9
    assert o.agrees()


def test_a_missing_config_is_an_error_message_not_a_traceback(
    capsys: pytest.CaptureFixture[str],
):
    from janus_motus.__main__ import main

    with pytest.raises(SystemExit) as exit_info:
        main(["profile", "no-such-profile.json"])

    assert exit_info.value.code == 1
    assert "No profile config at no-such-profile.json" in capsys.readouterr().err
    assert CliRunner().invoke(app, ["preview", "missing.json"]).exit_code != 0


def _with_sets(profile: ProfileConfig, sets: int = 3) -> ProfileConfig:
    bands = tuple(
        dataclasses.replace(
            b,
            multisine=dataclasses.replace(
                b.require_multisine(), phase_sets=sets, periods=3
            ),
        )
        for b in profile.bands
    )

    return dataclasses.replace(profile, axes=("x",), bands=bands).with_axes(["x"])


def test_phase_sets_resume_from_the_set_a_stop_cut_short(tmp_path: Path):
    from tests.test_phase_sets import NoisyStage

    profile = _with_sets(_profile(tmp_path))
    stop = asyncio.Event()
    driven: list[str] = []

    def press_in_set_2(line: str) -> None:
        driven.append(line)
        if "low set 2/3" in line:
            stop.set()

    first = _run(
        profile, stop=stop, echo=press_in_set_2, panda=NoisyStage(profile.rig, 0.5)
    )
    record = first.record
    assert record is not None
    assert Progress.load(record).captures == ("low/x_multisine_p1",)

    driven.clear()
    _run(profile, resume=record, echo=driven.append, panda=NoisyStage(profile.rig, 0.5))

    started = [line for line in driven if "driving" in line]
    assert not any("low set 1/3" in line for line in started)  # kept, not re-driven
    assert any("low set 2/3" in line for line in started)
    assert (record / "low" / "x_multisine_p2.stopped-1.h5").exists()
    assert len(Progress.load(record).done) == 2

    report = (record / "report.md").read_text()
    assert "x (driven): nonlinear distortion" in report
    assert (record / "x_nonlinear_x.svg").exists()
    header = (record / "x_stitched.csv").read_text().splitlines()[0]
    assert "x_distortion_db" in header
    assert "3 of 3 phase sets analysed" in (record / "low" / "report.md").read_text()


def test_a_level_scales_every_band_and_is_recorded(tmp_path: Path):
    profile = _profile(tmp_path).with_level(0.5)

    assert [b.require_multisine().amplitude_fraction for b in profile.bands] == [
        0.05,
        0.05,
    ]
    with pytest.raises(ValueError, match="cannot go over 1"):
        _profile(tmp_path).with_level(20.0)

    record = _run(profile).record
    assert record is not None
    assert (
        "Level: 0.5 x each band's configured amplitude (-6.0 dB)"
        in (record / "report.md").read_text()
    )


def test_a_missing_band_is_named(tmp_path: Path):
    config = tmp_path / "p.json"
    config.write_text(json.dumps({"name": "p", "bands": ["nowhere.json"]}))
    with pytest.raises(FileNotFoundError, match="names band nowhere.json"):
        ProfileConfig.from_json(config)
