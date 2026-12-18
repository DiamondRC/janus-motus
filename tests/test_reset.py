"""
reset: put the board back as janus leaves it between runs, for when a run
did not finish doing so itself (2026-10-09 13:48 left the LQR wired, its
replay generator running, a hold counter loaded and the encoders scaled).
"""

import asyncio
from pathlib import Path

from tests.test_lqr_closed import CLOSED_RIG, ClosedBoard

from janus_motus.panda import idle_state, reset_board

# What 13:48 left behind, as read off the board.
LEFT = {
    "LQR1.POS0": "INENC1.VAL",
    "LQR1.POS1": "INENC2.VAL",
    "LQR1.SP0": "PGEN2.OUT",
    "PGEN2.ENABLE": "PGEN1.ACTIVE",
    "PGEN2.TRIG": "CLOCK1.OUT",
    "COUNTER5.ENABLE": "ONE",
    "COUNTER5.START": "-9078",
}


def _left_board(tmp_path: Path) -> ClosedBoard:
    board = ClosedBoard(tmp_path)
    board.state |= LEFT
    board.scales |= {"INENC1.VAL": "0.256", "INENC2.VAL": "0.256"}
    return board


def test_reset_puts_back_what_a_broken_run_left(tmp_path: Path):
    board = _left_board(tmp_path)
    changes = asyncio.run(reset_board(board, CLOSED_RIG))

    for name in LEFT:
        assert board.state[name] in ("ZERO", "0"), name
    assert board.scales["INENC1.VAL"] == "1"
    assert ("disarm",) in board.calls
    changed = {name for name, _, _ in changes}
    assert changed == set(LEFT) | {"INENC1.VAL.SCALE", "INENC2.VAL.SCALE"}


def test_reset_hands_the_report_back_to_the_pid_first(tmp_path: Path):
    board = _left_board(tmp_path)
    board.state["OUTENC1.VAL"] = "LQR.U0"
    board.state["LQR1.INIT"] = "ZERO"
    asyncio.run(reset_board(board, CLOSED_RIG))

    puts = [c for c in board.calls if c[0] == "put"]
    assert puts[0][1] == "OUTENC1.VAL"
    assert board.state["OUTENC1.VAL"] == "PID.REAL_OUTPUT"  # the board's spelling
    assert board.state["LQR1.INIT"] == "ONE"


def test_a_dry_run_lists_but_writes_nothing(tmp_path: Path):
    board = _left_board(tmp_path)
    changes = asyncio.run(reset_board(board, CLOSED_RIG, dry_run=True))

    assert ("LQR1.SP0", "PGEN2.OUT", "ZERO") in changes
    assert not [c for c in board.calls if c[0] in ("put", "disarm")]


def test_an_idle_board_is_left_alone(tmp_path: Path):
    board = ClosedBoard(tmp_path)  # as found before any run
    assert asyncio.run(reset_board(board, CLOSED_RIG)) == []
    assert not [c for c in board.calls if c[0] == "put"]


def test_idle_state_covers_every_field_a_closed_run_touches():
    fields = {name for name, _ in idle_state(CLOSED_RIG)}
    assert {"OUTENC1.VAL", "PID1.INIT", "PGEN1.ENABLE", "LQR1.INIT"} <= fields
    assert {f"LQR1.SP{i}" for i in range(3)} <= fields
    assert {"PGEN2.ENABLE", "PGEN2.TRIG", "COUNTER5.START"} <= fields
    assert "INENC1.VAL.SCALE" in fields


def test_every_other_axis_command_output_idles_at_zero():
    from janus_motus.panda import idle_state
    from rigs import deltabot

    rig = deltabot()
    state = dict(idle_state(rig))
    pid = rig.require_pid()
    # The PID's own axis reports the PID; y and z's amplifier commands go to
    # ZERO, so closing their CK3M loops sends the amplifiers nothing.
    assert state["OUTENC1.VAL"] == pid.output_field
    assert state["OUTENC2.VAL"] == "ZERO"
    assert state["OUTENC3.VAL"] == "ZERO"
    # Reports first, so nothing else is touched while an output is live.
    order = [f for f, _ in idle_state(rig)]
    assert order.index("OUTENC3.VAL") < order.index(f"{pid.block}.INIT")
