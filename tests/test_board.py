from __future__ import annotations

import dataclasses
from pathlib import Path

import pytest

from janus_motus.rig import PID_FIELD_FORMATS
from janus_motus.rig.board import Board
from rigs import BOARDS, deltabot

ROOT = Path(__file__).resolve().parents[1]
BOARD = BOARDS / "pandabox-lqr-0.1.1"


@pytest.fixture(scope="module")
def board() -> Board:
    return Board.from_config_d(BOARD)


def test_blocks_counts_and_bases(board: Board):
    assert board.blocks["PGEN"].count == 3
    assert board.blocks["LQR"].base == 22
    assert board.blocks["PID"].base == 23
    assert board.blocks["INENC"].count == 4


def test_the_image_fixes_every_pid_format(board: Board):
    for name, layout in PID_FIELD_FORMATS.items():
        assert board.fixed_point(f"PID1.{name}") == layout, name


def test_single_instance_blocks_drop_their_number(board: Board):
    assert board.resolve("PID1.REAL_OUTPUT") == "PID.REAL_OUTPUT"
    assert board.resolve("PGEN2.OUT") == "PGEN2.OUT"
    assert board.has("PID.KP_I") and board.has("PGEN3.OUT.CAPTURE")
    assert not board.has("PGEN4.OUT") and not board.has("PID1.OUTPUT")


def test_missing_skips_constants(board: Board):
    assert board.missing(["ZERO", "ONE", "INENC1.VAL", "SERVO_PID1.OUTPUT"]) == [
        "SERVO_PID1.OUTPUT"
    ]


def test_a_rig_naming_a_field_the_image_lacks_is_caught(board: Board):
    rig = deltabot()
    moved = dataclasses.replace(rig, extra_pgens=("PGEN2", "PGEN3", "PGEN4"))
    assert rig.board is not None
    assert moved.board_problems() == [
        f"PGEN4.TABLE is not in the {rig.board.name} image"
    ]
