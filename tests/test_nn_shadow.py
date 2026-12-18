"""
The NN shadow: the bit-exact check, and a whole run against a board faked at
its fields whose NN block behaves as nn_model says (so the run must come out
exact), never touching an amplifier output.
"""

from __future__ import annotations

import asyncio
import dataclasses
from collections.abc import Awaitable, Callable
from pathlib import Path

import h5py
import numpy as np
import pytest

from janus_motus.nn_model import NnConstants
from janus_motus.nn_shadow import (
    LiveCheck,
    NnShadowConfig,
    check,
    check_live,
    replay,
    replay_inputs,
    shadow,
    tables,
)
from rigs import deltabot

CONTROLLER = Path(__file__).resolve().parents[1] / "nn" / "controllers" / "v13t-stage46"


@pytest.fixture(scope="module")
def k() -> NnConstants:
    return NnConstants.from_export(CONTROLLER)


def _config(tmp_path: Path, **changes: object) -> NnShadowConfig:
    cfg = NnShadowConfig(
        name="nn_shadow",
        rig=deltabot(),
        controller="v13t-stage46",
        out_dir=tmp_path,
        duration_s=0.05,
    )
    return dataclasses.replace(cfg, **changes)  # type: ignore[arg-type]


def test_a_board_matching_the_model_is_exact_at_its_offsets(k: NnConstants, tmp_path):
    cfg = _config(tmp_path)
    pos = np.asarray(tables(cfg, 3), np.int64).T
    board = replay(k, cfg.rest_counts, pos, input_lag=1)
    captured = np.vstack([np.zeros((2, 3), np.int64), board])  # 2 samples late
    result = check(k, cfg.rest_counts, pos, captured)
    assert result.exact and (result.input_lag, result.output_lag) == (1, 2)
    assert "Bit-exact" in result.lines()[0]


def test_one_wrong_tick_is_caught_and_named(k: NnConstants, tmp_path):
    cfg = _config(tmp_path)
    pos = np.asarray(tables(cfg, 3), np.int64).T
    captured = replay(k, cfg.rest_counts, pos, input_lag=0).copy()
    captured[200, 1] += 1
    result = check(k, cfg.rest_counts, pos, captured)
    assert not result.exact and result.matched == len(pos) - 1
    assert result.first_mismatch is not None and result.first_mismatch.startswith(
        "tick 200"
    )


class FakeBoard:
    """
    Fields as strings; capture writes NN.OUT0-2 as the model would give them.
    """

    def __init__(self, k: NnConstants, cfg: NnShadowConfig):
        self.k, self.cfg = k, cfg
        self.fields: dict[str, str] = {
            "OUTENC1.VAL": "SERVO_PID.OUTPUT",
            "OUTENC2.VAL": "ZERO",
            "OUTENC3.VAL": "ZERO",
        }
        self.puts: list[tuple[str, str]] = []
        self.tables: dict[str, list[str]] = {}

    async def get(self, field: str) -> str:
        return self.fields.get(field, "0")

    async def put(self, field: str, value: str | list[str]) -> None:
        if isinstance(value, list):
            self.tables[field] = value
            value = f"table[{len(value)}]"
        self.puts.append((field, value))
        self.fields[field] = value

    async def disarm(self) -> None:
        self.puts.append(("disarm", ""))

    async def capture(self, file_path: str, start: Callable[[], Awaitable[None]]):  # type: ignore[no-untyped-def]
        await start()
        pgens = ("PGEN1", "PGEN2", "PGEN3")
        pos = np.stack(
            [np.asarray(self.tables[f"{p}.TABLE"], np.int64) for p in pgens], axis=1
        )
        rest = [int(self.fields[f"NN1.REST{i}"]) for i in range(3)]
        out = replay(self.k, rest, pos, input_lag=1)
        out = np.vstack([np.zeros((1, 3), np.int64), out])
        with h5py.File(file_path, "w") as f:
            for i in range(3):
                f[f"NN.OUT{i}.Value"] = out[:, i]
        return [file_path]


def test_a_shadow_run_is_exact_and_leaves_the_stage_alone(k: NnConstants, tmp_path):
    cfg = _config(tmp_path)
    board = FakeBoard(k, cfg)
    before = dict(board.fields)
    record, result = asyncio.run(shadow(board, cfg, echo=lambda _: None))  # type: ignore[arg-type]

    assert result.exact, result.lines()
    assert (record / "check.json").exists() and (record / "nn_shadow.h5").exists()
    # No amplifier output read for a write, nor written.
    assert not [f for f, _ in board.puts if f.startswith("OUTENC")]
    assert board.fields["OUTENC1.VAL"] == before["OUTENC1.VAL"]
    # The block left in reset and disabled, its inputs put back.
    assert board.fields["NN1.INIT"] == "ONE"
    assert board.fields["NN1.ENABLE"] == "ZERO"
    assert board.fields["NN1.POS0"] == "0"
    # The tick is one cycle wide; the NN enables with the tables.
    assert board.fields["CLOCK1.WIDTH"] == "0.008"
    assert ("NN1.ENABLE", "PGEN1.ACTIVE") in board.puts
    assert len(board.tables["PGEN3.TABLE"]) == cfg.ticks() + 8  # the rest pad


def test_a_shadow_refuses_while_the_nn_drives_an_output(k: NnConstants, tmp_path):
    cfg = _config(tmp_path)
    board = FakeBoard(k, cfg)
    board.fields["OUTENC2.VAL"] = "NN.OUT1"
    with pytest.raises(ValueError, match="must not drive the stage"):
        asyncio.run(shadow(board, cfg, echo=lambda _: None))  # type: ignore[arg-type]


def test_a_short_capture_is_reported_not_called_a_mismatch(k: NnConstants, tmp_path):
    # The board's first shadow: 19,999 samples, output lag 1, every captured
    # tick exact; the last ticks were simply not captured.
    cfg = _config(tmp_path)
    pos = np.asarray(tables(cfg, 3), np.int64).T[: cfg.ticks()]
    board = replay(k, cfg.rest_counts, pos, input_lag=1)
    captured = np.vstack([np.zeros((1, 3), np.int64), board])[:-2]
    result = check(k, cfg.rest_counts, pos, captured)
    assert result.first_mismatch is None and result.not_captured == 2
    assert not result.exact
    assert "past the capture's end" in result.lines()[-1]


# The live stage: a rest per axis and a little encoder noise.
LIVE_REST = (-14123, 2210, 655)


def _live_positions(n: int, seed: int = 1) -> np.ndarray:
    rng = np.random.default_rng(seed)
    return np.asarray(LIVE_REST, np.int64) + rng.integers(-30, 31, size=(n, 3))


def test_live_replay_of_matching_outputs_passes_exactly(k: NnConstants, tmp_path):
    cfg = _config(tmp_path, mode="live")
    ref = np.asarray(tables(cfg, 3, LIVE_REST), np.int64).T
    pos = _live_positions(len(ref))
    board = replay_inputs(k, LIVE_REST, pos, ref)
    captured = np.vstack([np.zeros((1, 3), np.int64), board])  # a sample late
    result = check_live(k, LIVE_REST, pos, ref, captured, max_slips_per_1000=5)
    assert result.passed and result.lag == 1
    assert result.exact_ticks == result.ticks and result.max_diff == 0
    assert result.slips == () and result.unexplained == ()


def test_a_read_slip_is_explained_and_passes(k: NnConstants, tmp_path):
    # The board saw y three counts off at tick 100 (an encoder update between
    # PCAP's read and the NN's): the replay differs for a few ticks after.
    cfg = _config(tmp_path, mode="live")
    ref = np.asarray(tables(cfg, 3, LIVE_REST), np.int64).T
    pos = _live_positions(len(ref))
    seen = pos.copy()
    seen[100, 1] += 3
    board = replay_inputs(k, LIVE_REST, seen, ref)
    result = check_live(k, LIVE_REST, pos, ref, board, max_slips_per_1000=5)
    assert result.max_diff > 0 and result.passed, result.lines()
    assert [(sl.tick, sl.axis) for sl in result.slips] == [(100, 1)]
    assert result.slips[0].seen - result.slips[0].captured in (3,)
    assert "explained by 1 encoder reads" in result.lines()[1]


def test_a_wrong_output_no_slip_explains_fails(k: NnConstants, tmp_path):
    cfg = _config(tmp_path, mode="live")
    ref = np.asarray(tables(cfg, 3, LIVE_REST), np.int64).T
    pos = _live_positions(len(ref))
    board = replay_inputs(k, LIVE_REST, pos, ref).copy()
    board[200:, 2] += 40  # an offset in the NN's output, not its inputs
    result = check_live(k, LIVE_REST, pos, ref, board, max_slips_per_1000=5)
    assert not result.passed and result.unexplained[0] == 200
    assert "NOT explained" in result.lines()[-1]


def test_too_many_slips_fail(k: NnConstants, tmp_path):
    cfg = _config(tmp_path, mode="live", duration_s=0.02)
    ref = np.asarray(tables(cfg, 3, LIVE_REST), np.int64).T
    pos = _live_positions(len(ref))
    seen = pos.copy()
    for t in range(20, len(ref) - 20, 30):
        seen[t, 0] += 2
    board = replay_inputs(k, LIVE_REST, seen, ref)
    result = check_live(k, LIVE_REST, pos, ref, board, max_slips_per_1000=5)
    assert result.unexplained == () and not result.passed
    assert result.slip_rate > 5


class LiveBoard(FakeBoard):
    """
    The stage at rest on the encoders; PGENs output their table's first
    value once enabled (priming); the NN as the model with the board's
    timing: a sample's inputs ticked on, the output one sample later.
    """

    def __init__(self, k: NnConstants, cfg: NnShadowConfig):
        super().__init__(k, cfg)
        for i, v in enumerate(LIVE_REST):
            self.fields[f"INENC{i + 1}.VAL"] = str(v)

    async def put(self, field: str, value: str | list[str]) -> None:
        await super().put(field, value)
        if field.startswith("PGEN") and field.endswith(".ENABLE") and value == "ONE":
            table = self.tables.get(field.replace("ENABLE", "TABLE"))
            if table:
                self.fields[field.replace("ENABLE", "OUT")] = table[0]

    async def capture(self, file_path: str, start: Callable[[], Awaitable[None]]):  # type: ignore[no-untyped-def]
        await start()
        ref = np.stack(
            [np.asarray(self.tables[f"PGEN{i}.TABLE"], np.int64) for i in (1, 2, 3)],
            axis=1,
        )
        ref = np.vstack([ref[:1], ref[:-1]])  # captured[s] = table[s - 1]
        pos = _live_positions(len(ref))
        rest = [int(self.fields[f"NN1.REST{i}"]) for i in range(3)]
        out = replay_inputs(self.k, rest, pos, ref)
        out = np.vstack([np.zeros((1, 3), np.int64), out])[: len(ref)]
        with h5py.File(file_path, "w") as f:
            for i in range(3):
                f[f"NN.OUT{i}.Value"] = out[:, i]
                f[f"PGEN{i + 1}.OUT.Value"] = ref[:, i]
                f[f"INENC{i + 1}.VAL.Value"] = pos[:, i]
        return [file_path]


def test_a_live_shadow_feeds_the_encoders_and_leaves_the_stage_alone(
    k: NnConstants, tmp_path
):
    cfg = _config(tmp_path, mode="live")
    board = LiveBoard(k, cfg)
    record, result = asyncio.run(shadow(board, cfg, echo=lambda _: None))  # type: ignore[arg-type]

    assert isinstance(result, LiveCheck) and result.passed, result.lines()
    assert result.max_diff == 0 and result.lag == 1
    # The measured rest is the NN's REST, and the reference starts there.
    assert ("NN1.REST0", str(LIVE_REST[0])) in board.puts
    assert board.tables["PGEN1.TABLE"][0] == str(LIVE_REST[0])
    assert ("NN1.POS1", "INENC2.VAL") in board.puts
    assert ("NN1.REF2", "PGEN3.OUT") in board.puts
    assert not [f for f, _ in board.puts if f.startswith("OUTENC")]
    assert board.fields["NN1.INIT"] == "ONE"
    assert '"passed": true' in (record / "check.json").read_text()


def test_an_unknown_mode_is_refused(tmp_path):
    with pytest.raises(ValueError, match="mode must be one of"):
        _config(tmp_path, mode="closed")


HISTORY = CONTROLLER.parent / "v14d-e1"


def test_a_history_network_explains_its_slips_and_catches_a_wrong_output(tmp_path):
    # v14d-e1 reads each axis's past 40 ticks, so a one-count slip may move
    # its own tick's command by under a count and show only when the history
    # reads it again ticks later; the check looks back that far.
    kh = NnConstants.from_export(HISTORY)
    cfg = _config(tmp_path, mode="live", controller="v14d-e1")
    ref = np.asarray(tables(cfg, 3, LIVE_REST), np.int64).T
    pos = _live_positions(len(ref))
    seen = pos.copy()
    seen[250, 1] += 1
    board = replay_inputs(kh, LIVE_REST, seen, ref)
    result = check_live(kh, LIVE_REST, pos, ref, board, max_slips_per_1000=5)
    assert result.max_diff > 0 and result.passed, result.lines()
    assert result.unexplained == ()
    assert len(result.slips) <= 1
    # A wrong output is still caught after the start.
    bad = board.copy()
    bad[300:, 2] += 40
    failed = check_live(kh, LIVE_REST, pos, ref, bad, max_slips_per_1000=5)
    assert not failed.passed and failed.unexplained[0] == 300
