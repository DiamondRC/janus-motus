"""
The comparison session: its plan (interleaved, alternating), the cases each
item plays, the config's refusals, and a whole session on a faked board
(noise floors, a trip, the re-arm, the summary with the percentile sweep).
"""

from __future__ import annotations

import asyncio
import json
from collections.abc import Awaitable, Callable, Sequence
from pathlib import Path

import h5py
import numpy as np
import pytest

from janus_motus.session import Item, SessionConfig, item_cases, plan, run_session
from rigs import CONFIGS, EXAMPLE_RIG, deltabot
from test_closed_run import PidBoard
from test_nn_run import REST, Kill


def _config(tmp_path: Path, items: Sequence[Item], **changes: object) -> SessionConfig:
    fields: dict[str, object] = {
        "name": "s",
        "rig": deltabot(),
        "out_dir": tmp_path,
        "ck3m": None,
        "items": tuple(items),
        "repeats": 2,
        "noise_floor_s": 0.01,
    } | changes
    return SessionConfig(**fields)  # type: ignore[arg-type]


def _moves(name: str = "m") -> Item:
    return Item(
        name=name,
        kind="moves",
        moves={
            "waypoints_um": {"x": [0, 1, 0]},
            "velocity_um_s": 50.0,
            "acceleration_um_s2": 500.0,
            "dwell_s": 0.0,
            "hold_s": 0.01,
        },
    )


def test_runs_interleave_and_the_order_alternates(tmp_path):
    cfg = _config(tmp_path, [_moves("a"), _moves("b")])
    runs = [(r.repeat, r.item.name, r.controller) for r in plan(cfg)]
    assert runs == [
        (0, "a", "nn"),
        (0, "a", "servo"),
        (0, "b", "nn"),
        (0, "b", "servo"),
        (1, "a", "servo"),
        (1, "a", "nn"),
        (1, "b", "servo"),
        (1, "b", "nn"),
    ]


def test_an_x_item_moves_x_alone_and_a_drive_plays_its_table(tmp_path):
    from janus_motus.config import ExperimentConfig

    drive = ExperimentConfig.from_json(CONFIGS / "drive.json")
    cfg = _config(tmp_path, [Item("d", "drive", drive=drive), _moves()])
    (d,), (m,) = item_cases(cfg, cfg.items[0]), item_cases(cfg, cfg.items[1])
    assert d.motion_um.shape[1] == 3 and not d.motion_um[:, 1:].any()
    assert d.motion_um[:, 0].min() == pytest.approx(-500.0, abs=1e-6)
    assert (
        m.motion_um[:, 0].max() == pytest.approx(1.0) and not m.motion_um[:, 1:].any()
    )


def test_the_pid_is_refused_an_item_moving_more_than_x(tmp_path):
    with pytest.raises(ValueError, match="servo PID closes one axis, x here"):
        _config(tmp_path, [Item("h", "hold", axes=("x", "y"), hold_s=0.1)])
    # ...but an NN-only item may.
    _config(
        tmp_path, [Item("h", "hold", axes=("x", "y"), hold_s=0.1, controllers=("nn",))]
    )


def test_the_example_session_plans(tmp_path):
    cfg = SessionConfig.from_json(
        Path(__file__).resolve().parents[1] / "examples/session_compare.json"
    )
    runs = plan(cfg)
    assert {r.item.name for r in runs} >= {
        "drive",
        "trapezoid_a",
        "suite_x",
        "suite_3d",
    }
    assert all(r.controller == "nn" for r in runs if r.item.name == "suite_3d")


class SessionBoard(PidBoard):
    """
    The PID board, any capture: the encoders at rest (3 counts behind any
    PGEN1 reference, in nm, when one plays), the PID's output 'pid_output'.
    """

    async def capture(self, file_path: str, start: Callable[[], Awaitable[None]]):  # type: ignore[no-untyped-def]
        await start()
        await asyncio.sleep(0.02)
        ref = np.asarray(self.tables["PGEN1.TABLE"], np.int64)
        n = len(ref)
        released = self.fields.get("SERVO_PID1.INIT") == "ZERO"
        with h5py.File(file_path, "w") as f:
            pos = (
                np.round(ref * 1000 / 256).astype(np.int64) - 3
                if released
                else np.full(n, REST["INENC1.VAL"])
            )
            f["INENC1.VAL.Value"] = pos
            f["INENC2.VAL.Value"] = np.full(n, REST["INENC2.VAL"]) + np.arange(n) % 2
            f["INENC3.VAL.Value"] = np.full(n, REST["INENC3.VAL"])
            f["PGEN1.OUT.Value"] = ref
            f["SERVO_PID.OUTPUT.Value"] = np.full(n, self.pid_output)
            f["PCAP.TS_START.Value"] = np.arange(n) * 1e-4
        return [file_path]

    async def query(self, line: str) -> list[str]:
        return ["OK =PandA FPGA: 0.2.2"]


def test_a_session_runs_floors_trips_rearms_and_summarises(tmp_path):
    cfg = _config(tmp_path, [_moves()], controllers=("servo",))
    board = SessionBoard(pid_output=5)
    rearmed: list[list[str]] = []

    async def rearm(axes: Sequence[str]) -> tuple[list[str], list[str]]:
        rearmed.append(list(axes))
        return ["CK3M: armed Motor 1, 2, 3."], []

    # Releases of the PID: 1 the start floor's hold, 2 the first real run
    # (which trips: its output past the limit), 3 the second, 4 the end floor.
    releases = 0
    real_put, real_get = board.put, board.get

    async def put(field: str, value: str | list[str]) -> None:
        nonlocal releases
        if field == "SERVO_PID1.INIT" and value == "ZERO":
            releases += 1
        await real_put(field, value)

    async def get(field: str) -> str:
        if field == "SERVO_PID1.OUTPUT" and releases == 2:
            if board.fields.get("SERVO_PID1.INIT") == "ZERO":
                return "9000"
        return await real_get(field)

    board.put, board.get = put, get  # type: ignore[method-assign]

    async def go():  # type: ignore[no-untyped-def]
        return await run_session(
            board, cfg, echo=lambda _: None, kill=Kill(), rearm=rearm
        )  # type: ignore[arg-type]

    record, rows, meta = asyncio.run(go())
    assert meta["completed"] and meta["idn"].startswith("OK")
    assert "start idle" in meta["floors"] and "end idle" in meta["floors"]
    assert meta["floors"]["start idle"]["y"]["max_nm"] == pytest.approx(0.128)
    real = [r for r in rows if r.item == "m"]
    assert len(real) == 2 and sum(bool(r.tripped) for r in real) == 1
    assert rearmed == [["x", "y", "z"]]
    ok = next(r for r in real if not r.tripped)
    for k in (
        "rms_error_nm",
        "p50_error_nm",
        "p95_error_nm",
        "p99_error_nm",
        "max_error_nm",
    ):
        assert ok.scores[f"x {k}"] == pytest.approx(0.768, abs=0.3)
    text = (record / "summary.md").read_text()
    assert "| m | servo | 1 | 1 |" in text and "p99" in text and "## Trips" in text
    assert (record / "runs.csv").exists()
    assert json.loads((record / "session.json").read_text())["runs"]


def test_the_session_command_arms_kills_and_reports(tmp_path, monkeypatch):
    from typer.testing import CliRunner

    import janus_motus.ck3m_motors as motors
    import janus_motus.panda as panda_mod
    import janus_motus.profile as profile
    import janus_motus.run_report as run_report
    import janus_motus.session as session_mod
    from janus_motus.__main__ import app

    events: list[str] = []

    class Killer:
        def __init__(self, *_: object) -> None: ...

        async def __aenter__(self):  # type: ignore[no-untyped-def]
            return self

        async def __aexit__(self, *_: object) -> None: ...

        async def __call__(self, why: str) -> None:
            events.append(f"kill: {why}")

    class Panda(Killer): ...

    class Checks:
        lines: list[str] = []
        problems: list[str] = []

    async def check_ck3m(*_: object) -> Checks:
        return Checks()

    refuse: list[str] = []

    def axes_armer(*_: object):  # type: ignore[no-untyped-def]
        async def arm(axes: Sequence[str]) -> tuple[list[str], list[str]]:
            events.append("arm")
            return [], list(refuse)

        return arm

    record = tmp_path / "rec"
    record.mkdir()
    outcome: dict[str, object] = {"completed": True}

    async def run_session(*_: object, **__: object):  # type: ignore[no-untyped-def]
        events.append("run")
        if outcome.get("raise"):
            raise RuntimeError("the PandA went away")
        return record, ["a run"], {"completed": outcome["completed"], "trips": []}

    def report_session(path: Path, gifs: bool = True) -> Path:
        events.append("report")
        return path / "report" / "report.md"

    monkeypatch.setattr(profile, "check_ck3m", check_ck3m)
    monkeypatch.setattr(motors, "Ck3mKill", Killer)
    monkeypatch.setattr(motors, "axes_armer", axes_armer)
    monkeypatch.setattr(panda_mod, "Panda", Panda)
    monkeypatch.setattr(session_mod, "run_session", run_session)
    monkeypatch.setattr(run_report, "report_session", report_session)
    config = str(Path(__file__).resolve().parents[1] / "examples/session_spirals.json")
    runner = CliRunner()

    # Armed first, killed when the runs end, then the report.
    result = runner.invoke(app, ["session", config])
    assert result.exit_code == 0, result.output
    assert events == ["arm", "run", "kill: the session finished", "report"]
    assert "killed (the session finished)" in result.output

    # A session that stopped is killed too; --leave-armed, --no-report.
    events.clear()
    outcome["completed"] = False
    result = runner.invoke(app, ["session", config, "--no-report"])
    assert (
        events == ["arm", "run", "kill: the session stopped"] and result.exit_code == 1
    )
    events.clear()
    outcome["completed"] = True
    runner.invoke(app, ["session", config, "--leave-armed", "--no-report"])
    assert events == ["arm", "run"]

    # A failure part way: killed regardless; and arming refused: killed too.
    events.clear()
    outcome["raise"] = True
    result = runner.invoke(app, ["session", config])
    assert events == ["arm", "run", "kill: the session failed"]
    assert isinstance(result.exception, RuntimeError)
    events.clear()
    outcome["raise"] = False
    refuse.append("Motor[2] reports an amplifier fault")
    result = runner.invoke(app, ["session", config])
    assert events == ["arm", "kill: arming was refused"] and result.exit_code == 1

    # A failed kill is shouted, not swallowed silently.
    refuse.clear()
    events.clear()

    async def broken_kill(self, why: str) -> None:  # type: ignore[no-untyped-def]
        raise RuntimeError("no answer")

    monkeypatch.setattr(Killer, "__call__", broken_kill)
    result = runner.invoke(app, ["session", config, "--no-report"])
    assert "KILLING THE MOTORS FAILED" in result.output


def test_a_failing_report_leaves_the_session_result(tmp_path, monkeypatch):
    from typer.testing import CliRunner

    import janus_motus.ck3m_motors as motors
    import janus_motus.panda as panda_mod
    import janus_motus.profile as profile
    import janus_motus.run_report as run_report
    import janus_motus.session as session_mod
    from janus_motus.__main__ import app

    class Nothing:
        def __init__(self, *_: object) -> None: ...

        async def __aenter__(self):  # type: ignore[no-untyped-def]
            return self

        async def __aexit__(self, *_: object) -> None: ...

        async def __call__(self, why: str) -> None: ...

    class Checks:
        lines: list[str] = []
        problems: list[str] = []

    async def check_ck3m(*_: object) -> Checks:
        return Checks()

    async def run_session(*_: object, **__: object):  # type: ignore[no-untyped-def]
        return tmp_path, ["a run"], {"completed": True, "trips": []}

    def broken(path: Path, gifs: bool = True) -> Path:
        raise RuntimeError("no disk")

    monkeypatch.setattr(profile, "check_ck3m", check_ck3m)
    monkeypatch.setattr(motors, "Ck3mKill", Nothing)
    monkeypatch.setattr(panda_mod, "Panda", Nothing)
    monkeypatch.setattr(session_mod, "run_session", run_session)
    monkeypatch.setattr(run_report, "report_session", broken)
    config = str(Path(__file__).resolve().parents[1] / "examples/session_spirals.json")
    result = CliRunner().invoke(app, ["session", config, "--no-arm"])
    assert result.exit_code == 0 and "The report failed" in result.output


def test_named_pid_gains_run_as_their_own_controller(tmp_path):
    rig_kp = deltabot().require_pid().gains["KP_I"]
    cfg = _config(
        tmp_path,
        [_moves()],
        controllers=("servo", "tuned"),
        repeats=1,
        pid_gains={"tuned": {"KP_I": 4 * rig_kp}},
    )
    assert cfg.kind_of("tuned") == "servo" and cfg.kind_of("nn") == "nn"
    assert cfg.rig_for("tuned").require_pid().gains["KP_I"] == 4 * rig_kp
    assert cfg.rig_for("servo") is cfg.rig
    assert cfg.guard_for(cfg.items[0], "tuned") == cfg.guard_for(cfg.items[0], "servo")
    board = SessionBoard(pid_output=5)

    async def go():  # type: ignore[no-untyped-def]
        return await run_session(board, cfg, echo=lambda _: None, kill=Kill())  # type: ignore[arg-type]

    record, rows, meta = asyncio.run(go())
    assert meta["completed"]
    assert {r.controller for r in rows if r.item == "m"} == {"servo", "tuned"}
    kp_puts = [float(v) for f, v in board.puts if f == "SERVO_PID1.KP_I"]
    assert any(v == pytest.approx(4 * rig_kp) for v in kp_puts)
    assert kp_puts[-1] == pytest.approx(rig_kp)  # the rig's gains restored
    assert "| m | tuned | 1 | 0 |" in (record / "summary.md").read_text()


def test_pid_gains_load_from_a_gains_toml_and_are_checked(tmp_path):
    (tmp_path / "gains.toml").write_text("[pid.gains]\nKP_I = 0.016\nKV_I = 0.7\n")
    session = {
        "name": "s",
        "rig": str(EXAMPLE_RIG),
        "controllers": ["servo", "tuned"],
        "pid_gains": {"tuned": "gains.toml"},
        "items": [{"name": "h", "kind": "hold", "hold_s": 0.1}],
    }
    (tmp_path / "s.json").write_text(json.dumps(session))
    cfg = SessionConfig.from_json(tmp_path / "s.json")
    assert cfg.pid_gains == {"tuned": {"KP_I": 0.016, "KV_I": 0.7}}
    with pytest.raises(ValueError, match="not rig PID gains"):
        _config(tmp_path, [_moves()], pid_gains={"t": {"KP": 1.0}})
    with pytest.raises(ValueError, match="pid_gains name"):
        _config(tmp_path, [_moves()], controllers=("servo", "other"))
    with pytest.raises(ValueError, match="controller kind"):
        _config(tmp_path, [_moves()], pid_gains={"nn": {"KP_I": 1.0}})


class AxisBoard(SessionBoard):
    """The session board, the stage following PGEN1 on whichever encoder the
    PID's feedback is muxed to (the others at rest)."""

    async def capture(self, file_path: str, start: Callable[[], Awaitable[None]]):  # type: ignore[no-untyped-def]
        await start()
        await asyncio.sleep(0.02)
        ref = np.asarray(self.tables["PGEN1.TABLE"], np.int64)
        n = len(ref)
        released = self.fields.get("SERVO_PID1.INIT") == "ZERO"
        driven = self.fields.get(deltabot().require_pid().feedback_field)
        with h5py.File(file_path, "w") as f:
            for enc in ("INENC1.VAL", "INENC2.VAL", "INENC3.VAL"):
                follows = released and enc == driven
                pos = np.round(ref * 1000 / 256).astype(np.int64) - 3
                f[f"{enc}.Value"] = pos if follows else np.full(n, REST[enc])
            f["PGEN1.OUT.Value"] = ref
            f["SERVO_PID.OUTPUT.Value"] = np.full(n, self.pid_output)
            f["PCAP.TS_START.Value"] = np.arange(n) * 1e-4
        return [file_path]


def _y_moves() -> Item:
    item = _moves("my")
    return Item(
        name="my",
        kind="moves",
        axes=("y",),
        moves={**item.moves, "waypoints_um": {"y": [0, 1, 0]}},
    )


def test_the_pid_closes_another_axis_and_the_rig_wiring_comes_back(tmp_path):
    blind = {"KP_I": 0.01}
    cfg = _config(
        tmp_path, [_y_moves()], controllers=("blind",), repeats=1,
        pid_gains={"blind": blind}, pid_axis="y",
    )  # fmt: skip
    assert cfg.servo_axis == "y" and cfg.rewires
    pid = cfg.rig_for("blind").require_pid()
    assert pid.feedback_source == "INENC2.VAL"
    assert cfg.rig.require_pid().feedback_source == "INENC1.VAL"  # rig untouched
    board = AxisBoard(pid_output=5, outenc1="SERVO_PID1.OUTPUT")

    async def go():  # type: ignore[no-untyped-def]
        return await run_session(board, cfg, echo=lambda _: None, kill=Kill())  # type: ignore[arg-type]

    record, rows, meta = asyncio.run(go())
    assert meta["completed"], meta
    assert {r.item for r in rows} >= {"my"}
    # Onto y before the first run, the PID in reset while it moved:
    to_y = board.index(("OUTENC2.VAL", "SERVO_PID1.OUTPUT"))
    assert board.index(("SERVO_PID1.INIT", "ONE")) < to_y
    assert board.index(("OUTENC1.VAL", "ZERO")) > to_y
    assert ("SERVO_PID1.INIT", "ZERO") not in board.puts[:to_y]
    # ...and back to x at the end.
    assert board.fields["OUTENC1.VAL"] == "SERVO_PID1.OUTPUT"
    assert board.fields["OUTENC2.VAL"] == "ZERO"
    assert board.fields[pid.feedback_field] == "INENC1.VAL"
    assert "| my | blind | 1 | 0 |" in (record / "summary.md").read_text()


def test_another_axis_refuses_the_rig_gains_and_items_off_it(tmp_path):
    with pytest.raises(ValueError, match="rig's own PID gains are for x"):
        _config(tmp_path, [_y_moves()], controllers=("servo",), pid_axis="y")
    with pytest.raises(ValueError, match="y here"):
        _config(
            tmp_path, [_moves()], controllers=("b",), pid_axis="y",
            pid_gains={"b": {"KP_I": 0.01}},
        )  # fmt: skip
    with pytest.raises(KeyError):
        _config(
            tmp_path, [_y_moves()], controllers=("b",), pid_axis="w",
            pid_gains={"b": {"KP_I": 0.01}},
        )  # fmt: skip


def test_a_stage_ringing_before_its_runs_stops_the_session(tmp_path, monkeypatch):
    import janus_motus.session as session_mod
    from janus_motus.guard import WatchRecord

    still = iter([40.0, 300.0, 50.0, 400.0, 900.0, 1500.0, 2000.0, 2500.0])

    class Result:
        def __init__(self, record: Path, floor: bool) -> None:
            self.record = record
            self.tripped = False
            self.rest = [0]
            self.watch = WatchRecord(max_error=60.0 if floor else 100.0)
            self.watch.still_max_error = 30.0 if floor else next(still)

    async def run_closed(panda, rig, loop, motion, root, *a, **k):  # type: ignore[no-untyped-def]
        return Result(root, "floor_" in str(root))

    monkeypatch.setattr(session_mod, "run_closed", run_closed)
    monkeypatch.setattr(session_mod, "score_run", lambda *a, **k: {})
    monkeypatch.setattr(session_mod, "BETWEEN_RUNS_S", 0.0)

    async def idle_floor(*a, **k):  # type: ignore[no-untyped-def]
        return {}

    monkeypatch.setattr(session_mod, "idle_floor", idle_floor)
    cfg = _config(tmp_path, [_moves()], controllers=("servo",), repeats=8)
    lines: list[str] = []

    async def go():  # type: ignore[no-untyped-def]
        return await run_session(SessionBoard(), cfg, echo=lines.append, kill=Kill())  # type: ignore[arg-type]

    _, rows, meta = asyncio.run(go())
    # Limit max(3 x the start floor's 60, 150) = 180 nm: 300 alone does not
    # stop it (the next run is quiet again); 400 then 900 in a row does.
    assert not meta["completed"]
    assert "ringing" in meta["stopped"] and "900 nm still" in meta["stopped"]
    assert len([r for r in rows if r.item == "m"]) == 5
    assert any(
        line.startswith("Stopping the session: the stage is ringing") for line in lines
    )


def test_a_session_refuses_a_reference_longer_than_the_pgen_table(tmp_path):
    from janus_motus.profile import PreflightError

    cfg = _config(tmp_path, [_moves()], controllers=("servo",))
    board = SessionBoard()
    real_get = board.get
    moved: list[str] = []
    real_put = board.put

    async def get(field: str) -> str:
        if field == "PGEN1.TABLE.MAX_LENGTH":
            return "100"
        return await real_get(field)

    async def put(field: str, value: str | list[str]) -> None:
        moved.append(field)
        await real_put(field, value)

    board.get, board.put = get, put  # type: ignore[method-assign]

    async def go():  # type: ignore[no-untyped-def]
        return await run_session(board, cfg, echo=lambda _: None, kill=Kill())  # type: ignore[arg-type]

    with pytest.raises(PreflightError, match="over the PGEN table's 100"):
        asyncio.run(go())
    assert moved == []  # nothing written, nothing driven
    assert not (cfg.out_dir / cfg.name).exists()  # no empty run directory
