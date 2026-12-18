"""
The NN's closed-loop run against a board faked at its fields: the order of
the switch and the hand-back, a trip killing the motors and handing back,
and the refusals before anything is touched.
"""

from __future__ import annotations

import asyncio
import dataclasses
from collections.abc import Awaitable, Callable
from pathlib import Path

import h5py
import numpy as np
import pytest

from janus_motus.config import ExperimentConfig
from janus_motus.following import following_error
from janus_motus.nn_compare import metrics
from janus_motus.nn_run import (
    NnRunConfig,
    check_moves,
    compare_runs,
    motion_um,
    run_nn,
    window_counts,
)
from janus_motus.preview import build_drive
from rigs import CONFIGS, deltabot

REST = {"INENC1.VAL": -8871, "INENC2.VAL": 119, "INENC3.VAL": 505}


def _config(tmp_path: Path, **changes: object) -> NnRunConfig:
    cfg = NnRunConfig(
        name="nn_run",
        rig=deltabot(),
        controller="v13t-stage46",
        out_dir=tmp_path,
        waypoints_um={"x": (0.0, 2.0, 0.0)},
        hold_s=0.01,
        dwell_s=0.0,
    )
    return dataclasses.replace(cfg, **changes)  # type: ignore[arg-type]


class Board:
    """
    Fields as strings. The stage sits at its rest, the NN's outputs at 0
    until 'nn_output' is set; capture writes a quiet run and lets the
    watchdog poll meanwhile.
    """

    def __init__(self, nn_output: int = 0):
        self.fields: dict[str, str] = {
            "OUTENC1.VAL": "SERVO_PID.OUTPUT",
            "OUTENC2.VAL": "ZERO",
            "OUTENC3.VAL": "ZERO",
            "SERVO_PID.OUTPUT": "0",
            "NN1.STATUS": "0",
            **{k: str(v) for k, v in REST.items()},
            **{f"INENC{i}.HEALTH": "OK" for i in (1, 2, 3)},
        }
        self.nn_output = nn_output
        self.puts: list[tuple[str, str]] = []
        self.tables: dict[str, list[str]] = {}

    async def get(self, field: str) -> str:
        if field.startswith("NN1.OUT") and self.fields.get("NN1.ENABLE") == "ONE":
            return str(self.nn_output)
        return self.fields.get(field, "0")

    async def put(self, field: str, value: str | list[str]) -> None:
        if isinstance(value, list):
            self.tables[field] = value
            value = f"table[{len(value)}]"
        self.puts.append((field, value))
        self.fields[field] = value
        if field.startswith("PGEN") and field.endswith(".ENABLE") and value == "ONE":
            table = self.tables.get(field.replace("ENABLE", "TABLE"))
            if table:
                self.fields[field.replace("ENABLE", "OUT")] = table[0]

    async def disarm(self) -> None:
        self.puts.append(("disarm", ""))

    async def capture(self, file_path: str, start: Callable[[], Awaitable[None]]):  # type: ignore[no-untyped-def]
        await start()
        await asyncio.sleep(0.1)  # the watchdog polls
        ref = np.stack(
            [np.asarray(self.tables[f"PGEN{i}.TABLE"], np.int64) for i in (1, 2, 3)],
            axis=1,
        )
        with h5py.File(file_path, "w") as f:
            for i in range(3):
                f[f"INENC{i + 1}.VAL.Value"] = ref[:, i] + 3
                f[f"PGEN{i + 1}.OUT.Value"] = ref[:, i]
                f[f"NN.OUT{i}.Value"] = np.full(len(ref), self.nn_output)
            f["PCAP.TS_START.Value"] = np.arange(len(ref)) * 1e-4
        return [file_path]

    def index(self, put: tuple[str, str]) -> int:
        return self.puts.index(put)


class Kill:
    def __init__(self) -> None:
        self.calls: list[str] = []

    async def __call__(self, why: str) -> None:
        self.calls.append(why)


def _run(board: Board, cfg: NnRunConfig, kill: Kill):  # type: ignore[no-untyped-def]
    return asyncio.run(run_nn(board, cfg, echo=lambda _: None, kill=kill))  # type: ignore[arg-type]


def test_a_clean_run_engages_after_tracking_and_hands_back_in_order(tmp_path):
    board, kill = Board(nn_output=4), Kill()
    result = _run(board, _config(tmp_path), kill)

    assert not result.tripped and kill.calls == []
    assert result.rest == list(REST.values())
    # REST given, INIT released (tracking), then the switch, then ENABLE.
    rest = board.index(("NN1.REST0", "-8871"))
    init = board.index(("NN1.INIT", "ZERO"))
    routed = board.index(("OUTENC1.VAL", "NN1.OUT0"))
    enable = board.index(("NN1.ENABLE", "ONE"))
    assert rest < init < routed < enable
    assert ("OUTENC3.VAL", "NN1.OUT2") in board.puts
    # Hand-back: outputs restored first, then the NN disabled and reset.
    restored = board.index(("OUTENC1.VAL", "SERVO_PID.OUTPUT"))
    assert restored > enable
    assert board.puts.index(("NN1.ENABLE", "ZERO"), restored) > restored
    assert board.fields["OUTENC2.VAL"] == "ZERO"
    assert board.fields["NN1.INIT"] == "ONE" and board.fields["NN1.ENABLE"] == "ZERO"
    # The reference starts at the rest and moves x by 2 um.
    x = [int(v) for v in board.tables["PGEN1.TABLE"]]
    assert x[0] == -8871 and max(x) == -8871 + round(2.0 * 1e6 / 256)
    assert (result.record / "result.json").exists()
    assert result.stats["x"]["max_error_nm"] == pytest.approx(3 * 0.256)
    assert result.handed_back == "end of run"


def test_a_trip_kills_the_motors_and_hands_back(tmp_path):
    board, kill = Board(nn_output=500), Kill()  # past max_output
    result = _run(board, _config(tmp_path, max_output=100.0), kill)

    assert result.tripped and "NN1.OUT0 500 past the 100 limit" in str(
        result.watch.trip
    )
    assert len(kill.calls) == 1 and result.killed is not None
    assert board.fields["OUTENC1.VAL"] == "SERVO_PID.OUTPUT"
    assert board.fields["NN1.INIT"] == "ONE"
    assert any(line.startswith("TRIPPED") for line in result.lines())


def test_a_bad_nn_status_trips(tmp_path):
    board, kill = Board(), Kill()
    board.fields["NN1.STATUS"] = "4"  # tick overrun
    result = _run(board, _config(tmp_path), kill)
    assert result.tripped and "NN1.STATUS reads '4'" in str(result.watch.trip)
    assert kill.calls


def test_an_output_already_on_the_nn_is_refused_before_anything(tmp_path):
    board, kill = Board(), Kill()
    board.fields["OUTENC2.VAL"] = "NN1.OUT1"
    with pytest.raises(ValueError, match="already reads from NN1.OUT1"):
        _run(board, _config(tmp_path), kill)
    assert not [f for f, _ in board.puts if f.startswith(("NN1.", "OUTENC"))]


def test_moves_past_the_allowed_travel_are_refused(tmp_path):
    cfg = _config(tmp_path, waypoints_um={"y": (0.0, 5000.0, 0.0)})
    assert (
        check_moves(cfg, 3) and "y: moves span 0 to 5000 um" in check_moves(cfg, 3)[0]
    )
    with pytest.raises(ValueError, match="past the allowed"):
        _run(Board(), cfg, Kill())


def test_waypoints_must_start_and_end_at_rest(tmp_path):
    with pytest.raises(ValueError, match="must start and end at 0"):
        _config(tmp_path, waypoints_um={"x": (0.0, 10.0)})


def test_the_window_covers_the_moves_with_margin_inside_the_stage(tmp_path):
    cfg = _config(tmp_path, waypoints_um={"x": (0.0, 10.0, 0.0, -4.0, 0.0)})
    low, high = window_counts(cfg, "x", 1000.0, (-4.0, 10.0))
    per_um = 1e6 / 256
    assert low == pytest.approx(1000 + (-4 - 20) * per_um)
    assert high == pytest.approx(1000 + (10 + 20) * per_um)
    m = motion_um(cfg, 3)
    assert m[:, 0].max() == pytest.approx(10.0) and m[0, 0] == 0 and m[-1, 0] == 0
    assert not m[:, 1].any()


def _drive() -> ExperimentConfig:
    return ExperimentConfig.from_json(CONFIGS / "drive.json")


def test_a_drive_config_plays_its_own_table_with_no_hold(tmp_path):
    drive = _drive()
    cfg = _config(tmp_path, waypoints_um={}, drive=drive, hold_s=1.0)
    m = motion_um(cfg, 3)
    table = np.asarray(build_drive(drive, "x").table, np.float64)
    nm = drive.rig.require_pid().nm_per_setpoint
    assert m.shape == (len(table), 3)
    assert np.allclose(m[:, 0], table * nm / 1000.0)
    assert not m[:, 1:].any()  # y and z hold


def test_a_drive_config_and_waypoints_are_exclusive(tmp_path):
    with pytest.raises(ValueError, match="not both"):
        _config(tmp_path, drive=_drive())  # _config names x waypoints


def test_a_drive_table_at_another_rate_is_refused(tmp_path):
    with pytest.raises(ValueError, match="must match"):
        _config(tmp_path, waypoints_um={}, drive=_drive(), rate_hz=20_000.0)


def test_a_drive_run_is_scored_and_compared(tmp_path):
    drive = dataclasses.replace(_drive(), window=(0.1, 0.2))
    cfg = _config(tmp_path, waypoints_um={}, drive=drive, max_output=1e6)
    # A short table, so the fake run is quick: the drive's first 0.3 s.
    small = np.zeros((3000, 3))
    small[:, 0] = np.linspace(0.0, -1.0, 3000)
    import janus_motus.nn_run as nn_run

    real = nn_run.drive_motion_um
    nn_run.drive_motion_um = lambda *_: small  # type: ignore[assignment]
    try:
        result = _run(Board(), cfg, Kill())
        lines, path = compare_runs(cfg, result.record)
    finally:
        nn_run.drive_motion_um = real  # type: ignore[assignment]
    assert path.exists() and (result.record / "x_following.svg").exists()
    text = "\n".join(lines)
    assert "| window mean |" in text and "lead moving -" in text
    # The fake stage sits 3 counts past the reference: -0.768 nm throughout.
    assert "| window mean | -0.8 |" in text


def test_metrics_lead_and_end_hold():
    rate = 1000.0
    t = np.arange(3000) / rate
    sp = np.interp(t, [0, 0.5, 1.5, 2.0, 3.0], [0, 0, 1000, 1000, 1000])
    lag = np.where(np.gradient(sp) > 0, 30.0, 0.0)
    pos = sp - lag
    pos[-500:] -= 5.0
    err = following_error(sp, pos, rate, "x")
    m = metrics(err, (1.6, 1.9))
    assert m["lead moving +"] == pytest.approx(30.0)
    assert "lead moving -" not in m
    assert m["end hold mean"] == pytest.approx(5.0 * 500 / 1000)
    assert m["window mean"] == pytest.approx(0.0)
