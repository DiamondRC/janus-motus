from __future__ import annotations

import asyncio
import dataclasses
import json
from pathlib import Path
from typing import Any

import numpy as np
import pytest

from janus_motus.profile import PreflightError
from janus_motus.rig.plant import Plant
from janus_motus.travel import (
    EncoderLostError,
    Outcome,
    TravelConfig,
    reanalyse_travel,
    run_travel,
    searches,
    shape,
    suggested_offsets,
)
from rigs import CONFIGS, EXAMPLE_RIG, SimBoard, spring_plant

# y takes a little of x, as on the stage.
COUPLING = {("y", "x"): 0.02}


class Stiffening:
    """
    No stops, and a spring that gets 4% stiffer by 1 mm.
    """

    def __init__(self, plant: Plant) -> None:
        self.plant = plant

    @property
    def axes(self) -> tuple[str, ...]:
        return self.plant.axes

    def predict_um(
        self, commands: dict[str, np.ndarray], sample_rate: float
    ) -> dict[str, np.ndarray]:
        out = self.plant.predict_um(commands, sample_rate)
        return {a: y * (1.0 - 0.04 * (y / 1000.0) ** 2) for a, y in out.items()}


def _stage(
    config: TravelConfig, *, round_corners: bool = False, plant: Plant | None = None
) -> SimBoard:
    """
    The rig's stage as a static spring with its measured stops, the
    readings 0.05 um noisy.
    """

    if plant is None:
        plant = spring_plant(
            config.rig, coupling=COUPLING, round_corners=round_corners, noise_um=0.05
        )
    return SimBoard(config.rig, plant)


def _config(tmp_path: Path, **changes: Any) -> TravelConfig:
    config = TravelConfig.from_json(CONFIGS / "travel.json")
    # Short levels (the simulated stage is static), and steps sized so the
    # searches reach the measured stops in a few levels each.
    fast = {
        "ramp_s": 0.05,
        "hold_s": 0.03,
        "rest_s": 0.02,
        "approach_um": 900.0,
        "step_um": 100.0,
        "max_um": 3000.0,
    }

    return dataclasses.replace(
        config, out_dir=tmp_path, ck3m=None, **{**fast, **changes}
    )


def _run(config: TravelConfig, stage: SimBoard, **kw: Any) -> Path:
    result = asyncio.run(run_travel(config, panda=stage, **kw))  # type: ignore[arg-type]
    assert result.record is not None
    return result.record


def _stop(config: TravelConfig, axis: str, sign: int) -> float:
    stops = config.rig.axis(axis).stops_um
    assert stops is not None
    return stops[1] if sign > 0 else stops[0]


def _gain(config: TravelConfig, axis: str) -> float:
    k = config.rig.axis(axis).um_per_count
    assert k is not None
    return k


def _outcomes(record: Path) -> dict[str, Outcome]:
    return {p.parent.name: Outcome.load(p) for p in record.glob("*/result.json")}


def test_the_example_loads_and_plans_ends_then_corners():
    config = TravelConfig.from_json(CONFIGS / "travel.json")
    names = [s.name for s in searches(config)]
    assert names[:6] == ["x+", "x-", "y+", "y-", "z+", "z-"]
    assert names[6:10] == ["x+y+", "x+y-", "x-y+", "x-y-"]
    assert len(names) == 18
    assert config.rig.extra_pgens == ("PGEN2", "PGEN3")
    r = shape(config, 1000.0)
    assert r[0] == 0.0 and r[-1] == 0.0 and r.max() == 1.0


def test_unknown_field_is_refused(tmp_path: Path):
    raw = json.loads((CONFIGS / "travel.json").read_text())
    raw["rig"] = str(EXAMPLE_RIG)
    raw["stepp_um"] = 1
    path = tmp_path / "t.json"
    path.write_text(json.dumps(raw))
    with pytest.raises(ValueError, match="stepp_um"):
        TravelConfig.from_json(path)


def test_finds_square_stops_and_corners(tmp_path: Path):
    config = _config(tmp_path)
    stage = _stage(config)
    record = _run(config, stage)
    found = _outcomes(record)
    assert len(found) == 18

    for axis in ("x", "y", "z"):
        for sign in (1, -1):
            o = found[f"{axis}{'+' if sign > 0 else '-'}"]
            assert o.result == "contact"
            end = o.end
            assert end is not None
            stop = _stop(config, axis, sign)
            assert abs(end.held_um[axis] - stop) <= 1.0
            # Never pushed more than a step past the stop.
            past = abs(end.commands[axis]) * _gain(config, axis) - abs(stop)
            assert 0 < past <= config.step_um + 0.04 * abs(stop)
            assert abs(o.k_um_per_count[axis] - _gain(config, axis)) <= 1e-3
    # x's coupling into y is measured.
    assert abs(found["x+"].k_um_per_count["y"] - COUPLING["y", "x"]) <= 1e-3

    # A square box: the corner is met with both axes at their stops.
    corner = found["x+y-"].end
    assert corner is not None and found["x+y-"].result == "contact"
    assert abs(corner.held_um["x"] - _stop(config, "x", 1)) <= 2.0
    assert abs(corner.held_um["y"] - _stop(config, "y", -1)) <= 50.0

    offsets = suggested_offsets(config, found)
    nearer = min(abs(_stop(config, "x", s)) for s in (1, -1)) / _gain(config, "x")
    assert offsets["x"] == np.floor(0.875 * nearer / 10) * 10
    assert stage.max_command <= (config.rig.axis("x").travel_search or 0.0)

    report = (record / "report.md").read_text()
    assert "## Ends" in report and "## Corners" in report
    assert "Suggested safe_offset" in report
    # Every output is handed back, and the second PGEN let go.
    assert stage.fields["PGEN2.ENABLE"] == "ZERO"
    assert stage.fields["PGEN2.TRIG"] == "ZERO"
    assert all(stage.fields[f"OUTENC{i}.VAL"] == "ZERO" for i in (1, 2, 3))


def test_a_round_stop_is_met_inside_the_square(tmp_path: Path):
    config = _config(tmp_path, axes=("x", "y"))
    record = _run(config, _stage(config, round_corners=True))
    found = _outcomes(record)
    corner = found["x+y+"].end
    assert corner is not None
    x, y = _stop(config, "x", 1), _stop(config, "y", 1)
    r = float(np.hypot(corner.held_um["x"] / x, corner.held_um["y"] / y))
    assert abs(r - 1.0) <= 0.01
    assert corner.held_um["x"] < 0.75 * x


def test_stop_and_resume(tmp_path: Path):
    config = _config(tmp_path, axes=("x", "y"))
    stop = asyncio.Event()
    stage = _stage(config)
    stage.after_capture = lambda n: stop.set() if n >= 3 else None
    record = _run(config, stage, stop=stop)
    assert _outcomes(record) == {} or all(
        o.result != "stopped" for o in _outcomes(record).values()
    )
    assert "Stopped early" in (record / "report.md").read_text()

    _run(config, _stage(config), resume=record)
    assert set(_outcomes(record)) == {s.name for s in searches(config)}


def test_a_stiffening_spring_is_not_a_stop(tmp_path: Path):
    config = _config(tmp_path, axes=("x",), corners=False, max_um=1200.0)
    plant = Stiffening(spring_plant(config.rig, stops=False))
    found = _outcomes(_run(config, _stage(config, plant=plant)))
    assert {o.result for o in found.values()} == {"max_um"}


def test_reanalysis_finds_a_stop_without_hardware(tmp_path: Path):
    config = _config(tmp_path, axes=("x",), corners=False)
    record = _run(config, _stage(config))
    path = record / "x+" / "result.json"
    raw = json.loads(path.read_text())
    for lv in raw["levels"]:
        lv["contact"], lv["gain"] = [], {}
    raw["result"] = "max_um"
    path.write_text(json.dumps(raw))
    reanalyse_travel(config, record)
    assert Outcome.load(path).result == "contact"


def test_a_lost_encoder_stops_the_run(tmp_path: Path):
    config = _config(tmp_path, axes=("z",))
    stage = _stage(config)
    stage.drop_link("z", 4)
    with pytest.raises(EncoderLostError, match="z's encoder"):
        _run(config, stage)
    record = config.record_dir() / "latest"
    assert "Stopped: " in (record / "report.md").read_text()
    assert stage.captures == 4
    assert not (record / "z+" / "result.json").exists()


def test_an_undriven_encoder_lost_is_recorded(tmp_path: Path):
    config = _config(tmp_path, axes=("x", "y"))
    stage = _stage(config)
    stage.drop_link("z", 2)
    found = _outcomes(_run(config, stage))
    assert {o.result for o in found.values()} == {"contact"}
    end = found["x+"].end
    assert end is not None and "z" in end.lost and np.isnan(end.held_um["z"])


def test_an_unhealthy_encoder_is_refused(tmp_path: Path):
    config = _config(tmp_path, axes=("x",))
    stage = _stage(config)
    stage.fields["INENC3.HEALTH"] = "Error bit active (for BISS)"
    with pytest.raises(PreflightError, match="INENC3"):
        _run(config, stage)
    assert stage.captures == 0


def test_corners_need_a_second_pgen(tmp_path: Path):
    config = _config(tmp_path)
    config = dataclasses.replace(
        config, rig=dataclasses.replace(config.rig, extra_pgens=())
    )
    with pytest.raises(PreflightError, match="PGEN"):
        _run(config, _stage(config))
    single = dataclasses.replace(config, corners=False)
    assert len(searches(single)) == 6


def test_an_axis_without_a_ceiling_is_refused(tmp_path: Path):
    config = _config(tmp_path)
    axes = tuple(
        dataclasses.replace(a, travel_search=None) if a.name == "y" else a
        for a in config.rig.axes
    )
    config = dataclasses.replace(config, rig=dataclasses.replace(config.rig, axes=axes))
    with pytest.raises(PreflightError, match="travel_search"):
        _run(config, _stage(config))


def test_arm_runs_first_and_a_refusal_drives_nothing(tmp_path: Path):
    config = _config(tmp_path, axes=("x",))
    stage = _stage(config)
    asked: list[tuple[str, ...]] = []

    async def refuse(axes: Any) -> tuple[list[str], list[str]]:
        asked.append(tuple(axes))
        return [], ["OUTENC1.VAL reads INENC1.VAL (-1,841): set it to ZERO"]

    with pytest.raises(PreflightError, match="set it to ZERO"):
        _run(config, stage, arm=refuse)
    assert asked == [("x",)]
    assert stage.captures == 0


def test_a_dry_run_never_arms(tmp_path: Path):
    config = _config(tmp_path, axes=("x",))

    async def must_not(axes: Any) -> tuple[list[str], list[str]]:
        raise AssertionError("a dry run armed the CK3M")

    asyncio.run(run_travel(config, dry_run=True, arm=must_not))
