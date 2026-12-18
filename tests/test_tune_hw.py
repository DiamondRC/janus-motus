"""
`tune hw` on a faked board (nothing moves): the trial loop, the envelope,
the rig gains restored and read back, a trip (re-arm, then the trip limit),
the sim's veto, the record and --resume.
"""

from __future__ import annotations

import asyncio
import json
from collections.abc import Sequence
from pathlib import Path
from typing import Any

import numpy as np
import pytest

from rigs import EXAMPLE_RIG
from test_nn_run import Kill
from test_session import SessionBoard

pytest.importorskip("botorch")

ROOT = Path(__file__).parent.parent
PLANT = ROOT / "nn/plants/modal-20261210/model.npz"
pytestmark = pytest.mark.skipif(not PLANT.exists(), reason="the stage plant")


def _plan(tmp_path: Path, **hardware: Any) -> Path:
    session = {
        "name": "s",
        "rig": str(EXAMPLE_RIG),
        "out_dir": str(tmp_path / "runs"),
        "controllers": ["servo"],
        "items": [
            {
                "name": "moves",
                "kind": "moves",
                "moves": {
                    "waypoints_um": {"x": [0, 5, 0]},
                    "velocity_um_s": 200.0,
                    "acceleration_um_s2": 4000.0,
                    "dwell_s": 0.02,
                    "hold_s": 0.02,
                },
            },
        ],
    }
    (tmp_path / "session.json").write_text(json.dumps(session))
    plan = {
        "name": "t",
        "session": "session.json",
        "references": {"tracking": ["moves"]},
        "objective": "tracking",
        "plant": str(PLANT),
        "rest_counts": -8871,
        "perturbations": [{"gain": 0.8}],
        "hardware": {
            "budget": 3,
            "n_init": 2,
            "incumbent_repeats": 1,
            "baseline_repeats": 0,
            **hardware,
        },
    }
    (tmp_path / "tune.json").write_text(json.dumps(plan))
    return tmp_path / "tune.json"


def _sim_run(tmp_path: Path, rig_gains: dict[str, float]) -> Path:
    run = tmp_path / "sim_run"
    run.mkdir()
    best = {k: rig_gains[k] * 1.2 for k in ("KP_I", "KV_I", "KI_I", "KVFF_I")}
    best |= {"KAFF_I": rig_gains["KAFF_I"], "KPFF1_I": rig_gains["KPFF1_I"]}
    (run / "best.json").write_text(json.dumps({"gains": best}))
    return run


class Rearm:
    def __init__(self) -> None:
        self.calls: list[list[str]] = []

    async def __call__(self, axes: Sequence[str]) -> tuple[list[str], list[str]]:
        self.calls.append(list(axes))
        return ["armed"], []


def _tune(  # type: ignore[no-untyped-def]
    tmp_path: Path,
    board: SessionBoard,
    baseline: Path | None = None,
    baseline_only: bool = False,
    **hardware: Any,
):
    from janus_motus.tune.hardware import run_hw
    from janus_motus.tune.objective import TuneConfig

    cfg = TuneConfig.from_json(_plan(tmp_path, **hardware))
    sim = tmp_path / "sim_run"
    if not sim.exists():
        _sim_run(tmp_path, cfg.rig_gains)
    kill, rearm = Kill(), Rearm()
    lines: list[str] = []
    asked: list[str] = []

    async def confirm(text: str) -> bool:
        asked.append(text)
        return True

    root = asyncio.run(
        run_hw(  # type: ignore[arg-type]
            cfg, sim, board, kill, rearm, lines.append, confirm=confirm,
            baseline=baseline, baseline_only=baseline_only,
        )
    )  # fmt: skip
    return cfg, root, kill, rearm, lines, asked


def _rows(root: Path) -> list[dict[str, Any]]:
    return [
        json.loads(x) for x in (root / "evaluations.jsonl").read_text().splitlines()
    ]


def test_a_tune_runs_in_its_envelope_and_restores_the_rig_gains(tmp_path):
    board = SessionBoard(pid_output=5)
    cfg, root, kill, rearm, lines, asked = _tune(tmp_path, board)
    rows = _rows(root)
    search = [r for r in rows if r["kind"] == "search"]
    assert len(search) == 3 and all(r["how"] == "stage" for r in search)
    assert [r["kind"] for r in rows].count("incumbent") == 1
    # It asked first, naming the first gains: the sim best (the envelope's centre).
    assert len(asked) == 1
    kp_first = float(asked[0].split("KP_I ")[1].split(",")[0])
    assert kp_first == pytest.approx(0.0048, rel=1e-5)
    plan = json.loads((root / "plan.json").read_text())
    for r in search:
        for d in plan["space"]["dims"]:
            assert d["lo"] - 1e-12 <= r["gains"][d["name"]] <= d["hi"] + 1e-12
    kp = next(d for d in plan["space"]["dims"] if d["name"] == "KP_I")
    assert kp["lo"] == pytest.approx(0.0048 / 1.5) and kp["hi"] == pytest.approx(0.0072)
    # Every trial put its gains, and the rig's went back on after each one.
    kp_puts = [v for f, v in board.puts if f == "SERVO_PID1.KP_I"]
    assert float(kp_puts[-1]) == pytest.approx(cfg.rig_gains["KP_I"])
    assert any(abs(float(v) - cfg.rig_gains["KP_I"]) > 1e-6 for v in kp_puts)
    assert "Rig gains restored and read back." in lines
    assert not kill.calls and not rearm.calls
    best = json.loads((root / "best.json").read_text())
    assert len(best["scores"]) == 2
    assert "[pid.gains]" in (root / "gains.toml").read_text()
    assert "4 trials: 4 on the stage, 0 tripped" in (root / "summary.md").read_text()


def test_a_trip_rearms_and_past_the_limit_stops_the_tune(tmp_path):
    board = SessionBoard(pid_output=9000)  # past the servo watchdog's output limit
    from janus_motus.tune import hardware

    hardware.REARM_AFTER_S = 0.0
    cfg, root, kill, rearm, lines, _ = _tune(tmp_path, board, max_trips=1)
    rows = _rows(root)
    assert [r["how"] for r in rows] == ["tripped", "tripped"]
    assert kill.calls and rearm.calls == [["x", "y", "z"]]
    assert any("Stopping the tune: 2 trips (max 1)" in x for x in lines)
    # Stopped, yet the rig's gains are back on the board.
    kp_puts = [v for f, v in board.puts if f == "SERVO_PID1.KP_I"]
    assert float(kp_puts[-1]) == pytest.approx(cfg.rig_gains["KP_I"])
    assert lines.count("Rig gains restored and read back.") >= 3
    # A trip scores above every clean result.
    assert all(r["total"] > 1e3 for r in rows)


def test_the_sim_vetoes_a_candidate_before_the_stage_sees_it(tmp_path, monkeypatch):
    from janus_motus.tune import objective

    real = objective.Evaluator.__call__

    def vetoing(self, gains):  # type: ignore[no-untyped-def]
        s = real(self, gains)
        s.trips.append("unstable on test")
        return s

    monkeypatch.setattr(objective.Evaluator, "__call__", vetoing)
    board = SessionBoard(pid_output=5)
    _, root, kill, _, lines, _ = _tune(tmp_path, board)
    rows = _rows(root)
    assert rows and all(r["how"] == "rejected by sim" for r in rows)
    assert ("SERVO_PID1.INIT", "ZERO") not in board.puts  # never released
    assert not kill.calls
    assert "No trial completed on the stage." in lines


def test_resume_reads_the_search_trials(tmp_path):
    from janus_motus.tune.hardware import prior_from

    run = tmp_path / "hw"
    run.mkdir()
    rows = [
        {"kind": "search", "x_unit": [0.5, 0.5], "total": 2.0},
        {"kind": "incumbent", "x_unit": [0.5, 0.5], "total": 1.0},
        {"kind": "search", "x_unit": [0.4, 0.6], "total": 1.5},
    ]
    (run / "evaluations.jsonl").write_text("\n".join(json.dumps(r) for r in rows))
    prior = prior_from(run)
    assert [y for _, y in prior] == [2.0, 1.5]
    assert np.allclose(prior[1][0], [0.4, 0.6])


def test_trial_rig_applies_the_full_vetted_gain_set() -> None:
    from janus_motus.rig import RigSpec
    from janus_motus.tune.hardware import trial_rig

    rig = RigSpec.from_toml(EXAMPLE_RIG)
    assert rig.require_pid().gains["KV_I"] != 0.0
    # A searched gain, and an off gain the envelope holds at zero: the stage
    # runs both as the sim vetted them, not the rig's KV.
    new = trial_rig(rig, {"KP_I": 0.01, "KV_I": 0.0})
    assert new.require_pid().gains["KP_I"] == 0.01
    assert new.require_pid().gains["KV_I"] == 0.0
    assert (
        new.require_pid().gains["MAX_OUTPUT_I"]
        == rig.require_pid().gains["MAX_OUTPUT_I"]
    )
    assert rig.require_pid().gains["KP_I"] == 0.004  # the rig itself untouched


def test_the_hw_command_arms_and_kills_however_it_ends(tmp_path, monkeypatch):
    from typer.testing import CliRunner

    import janus_motus.ck3m_motors as motors
    import janus_motus.panda as panda_mod
    import janus_motus.profile as profile
    import janus_motus.tune.hardware as hardware
    from janus_motus.__main__ import app

    events: list[str] = []

    class Killer:
        def __init__(self, *_: object) -> None: ...

        async def __aenter__(self):  # type: ignore[no-untyped-def]
            return self

        async def __aexit__(self, *_: object) -> None: ...

        async def __call__(self, why: str) -> None:
            events.append(f"kill: {why}")

    class Checks:
        lines: list[str] = []
        problems: list[str] = []

    async def check_ck3m(*_: object) -> Checks:
        return Checks()

    def axes_armer(*_: object):  # type: ignore[no-untyped-def]
        async def arm(axes: Sequence[str]) -> tuple[list[str], list[str]]:
            events.append("arm")
            return [], []

        return arm

    fail: list[bool] = [False]

    async def run_hw(*_: object, **__: object) -> Path:
        events.append("run")
        if fail[0]:
            raise RuntimeError("the PandA went away")
        return tmp_path

    monkeypatch.setattr(profile, "check_ck3m", check_ck3m)
    monkeypatch.setattr(motors, "Ck3mKill", Killer)
    monkeypatch.setattr(motors, "axes_armer", axes_armer)
    monkeypatch.setattr(panda_mod, "Panda", Killer)
    monkeypatch.setattr(hardware, "run_hw", run_hw)
    plan = ROOT / "examples/tune_servo.json"
    sim = tmp_path / "sim"
    sim.mkdir()
    (sim / "plan.json").write_text(json.dumps({"objective": {"preset": "blend"}}))
    runner = CliRunner()

    result = runner.invoke(app, ["tune", "hw", str(plan), "--from", str(sim)])
    assert result.exit_code == 0, result.output
    assert events == ["arm", "run", "kill: the tune finished"]
    assert "objective blend (the sim run's)" in result.output

    events.clear()
    fail[0] = True
    result = runner.invoke(app, ["tune", "hw", str(plan), "--from", str(sim)])
    assert events == ["arm", "run", "kill: the tune failed"]
    assert isinstance(result.exception, RuntimeError)


def test_the_rig_gains_are_measured_first_and_become_the_baseline(tmp_path):
    from janus_motus.tune.hardware import load_baseline, rescored
    from janus_motus.tune.objective import Evaluator

    board = SessionBoard(pid_output=5)
    cfg, root, *_, lines, _ = _tune(tmp_path, board, baseline_repeats=2)
    rows = _rows(root)
    base_rows = [r for r in rows if r["kind"] == "baseline"]
    assert [r["repeat"] for r in base_rows] == [1, 2]
    assert rows[0]["kind"] == "baseline"  # before any search trial
    measured = load_baseline(root)
    assert set(measured) == {"moves/moves/rms", "moves/moves/p99", "moves/moves/max"}
    runs = [c["metrics"]["rms"] for r in base_rows for c in r["cases"]]
    assert measured["moves/moves/rms"] == pytest.approx(np.mean(runs))
    assert any("rig gains, stage" in x for x in lines)
    # Every search score is against the measured baseline.
    ev = Evaluator(cfg)
    ev.use_baseline(measured)
    for r in (r for r in rows if r["kind"] == "search"):
        assert rescored(ev, r).total == pytest.approx(r["total"])
    # The summary counts trials, not the baseline runs.
    assert "4 trials: 4 on the stage" in (root / "summary.md").read_text()


def test_baseline_only_measures_and_stops(tmp_path):
    board = SessionBoard(pid_output=5)
    _, root, *_ = _tune(tmp_path, board, baseline_only=True, baseline_repeats=1)
    assert [r["kind"] for r in _rows(root)] == ["baseline"]
    assert (root / "baseline.json").exists()
    assert not (root / "best.json").exists()


def test_a_given_baseline_is_used_and_not_measured(tmp_path):
    from janus_motus.tune.hardware import load_baseline

    given = tmp_path / "given.json"
    measured = {"moves/moves/rms": 123.0}
    given.write_text(json.dumps({"source": "test", "measured": measured}))
    board = SessionBoard(pid_output=5)
    _, root, *_ = _tune(tmp_path, board, baseline=given, baseline_repeats=3)
    assert not any(r["kind"] == "baseline" for r in _rows(root))
    assert load_baseline(root) == measured


def test_rescore_ranks_a_run_against_another_baseline(tmp_path):
    from janus_motus.tune.hardware import rescore
    from janus_motus.tune.objective import Evaluator

    board = SessionBoard(pid_output=5)
    cfg, root, *_ = _tune(tmp_path, board)
    doubled = {k: 2 * v for k, v in Evaluator(cfg).baseline.items()}
    given = tmp_path / "b.json"
    given.write_text(json.dumps({"source": "test", "measured": doubled}))
    rows, text = rescore(cfg, root, given)
    assert len(rows) == 4  # 3 search + 1 incumbent
    for r in rows:
        # Each ratio is (m + floor) / (2 b + floor): between a half and one.
        new, old = r["rescored_terms"]["tracking"], r["terms"]["tracking"]
        assert old / 2 < new < old
    assert "rescored" in text and "rig gains, stage" in text


def test_use_baseline_refuses_metrics_the_objective_lacks(tmp_path):
    from janus_motus.tune.objective import Evaluator, TuneConfig

    ev = Evaluator(TuneConfig.from_json(_plan(tmp_path)))
    with pytest.raises(ValueError, match="lacks"):
        ev.use_baseline({"drive/drive/window_std": 20.0})


def _y_plan(tmp_path: Path) -> Path:
    path = _plan(tmp_path)
    session = json.loads((tmp_path / "session.json").read_text())
    session |= {"pid_axis": "y", "controllers": ["b"], "pid_gains": {"b": {}}}
    item = session["items"][0]
    item["axes"] = ["y"]
    item["moves"]["waypoints_um"] = {"y": [0, 5, 0]}
    (tmp_path / "session.json").write_text(json.dumps(session))
    plan = json.loads(path.read_text()) | {"agnostic": True}
    path.write_text(json.dumps(plan))
    return path


def test_an_agnostic_tune_on_y_runs_there_with_no_rig_baseline(tmp_path):
    from janus_motus.session import unwire_pid_axis, wire_pid_axis
    from janus_motus.tune.hardware import run_hw
    from janus_motus.tune.objective import TuneConfig
    from test_session import AxisBoard

    cfg = TuneConfig.from_json(_y_plan(tmp_path))
    sim = _sim_run(tmp_path, cfg.rig_gains)
    best = json.loads((sim / "best.json").read_text())
    # Stable on y in the sim (1.2x the rig's is vetoed there); an agnostic
    # best names every gain.
    best["gains"] = {k: cfg.rig_gains[k] for k in best["gains"]}
    best["gains"] |= {"KD_I": 0.0, "KPFF0_I": 0.0}  # found off: stay off
    (sim / "best.json").write_text(json.dumps(best))
    board = AxisBoard(pid_output=5, outenc1="SERVO_PID1.OUTPUT")
    lines: list[str] = []

    async def go(**kw: Any) -> Path:
        await wire_pid_axis(board, cfg.session, lines.append)  # type: ignore[arg-type]
        try:
            return await run_hw(cfg, sim, board, Kill(), Rearm(), lines.append, **kw)  # type: ignore[arg-type]
        finally:
            await unwire_pid_axis(board, cfg.session, lines.append)  # type: ignore[arg-type]

    with pytest.raises(ValueError, match="no rig-gains baseline"):
        asyncio.run(go(baseline_only=True))
    root = asyncio.run(go())
    rows = _rows(root)
    assert rows and all(r["kind"] != "baseline" for r in rows)
    assert any(r["how"] == "stage" for r in rows)  # some the sim may veto
    feedback = cfg.session.rig.require_pid().feedback_field
    assert ("OUTENC2.VAL", "SERVO_PID1.OUTPUT") in board.puts
    assert (feedback, "INENC2.VAL") in board.puts  # every trial closed on y
    assert board.fields[feedback] == "INENC1.VAL"  # and the rig's x after
    assert board.fields["OUTENC2.VAL"] == "ZERO"
    assert not (root / "baseline.json").exists()
    plan = json.loads((root / "plan.json").read_text())
    assert {d["name"] for d in plan["space"]["dims"]}.isdisjoint({"KD_I", "KPFF0_I"})
    assert plan["space"]["fixed"]["KPFF0_I"] == 0.0
