"""
Killing and arming the CK3M's motors, against a CK3M faked at gpascii (state
kept: #n k and #n j/ change each motor's loop and amplifier) and a PandA
faked at its fields. Four motors, so nothing assumes three.
"""

from __future__ import annotations

import asyncio
from pathlib import Path

import pytest

from janus_motus.ck3m import Ck3mError, Ck3mSpec
from janus_motus.ck3m_motors import (
    Ck3mKill,
    arm_checked,
    check_motors,
    kill,
    motors_for_axes,
    read_status,
    trip_actions,
)
from rigs import deltabot
from test_ck3m_rate import Board

MOTORS = (1, 2, 3, 4)
SPEC = Ck3mSpec(
    name="c",
    host="h",
    motors=MOTORS,
    axis_motors={"x": 1, "y": 2, "z": 3},
    max_reclose_output=100.0,
)


def board(tmp_path: Path, **state: float) -> Board:
    """
    Every motor killed, at rest, Kp 1, no fault, unless 'state' says otherwise.
    """

    base: dict[str, float] = {}
    for m in MOTORS:
        base |= {
            f"Motor[{m}].ClosedLoop": 0,
            f"Motor[{m}].AmpEna": 0,
            f"Motor[{m}].AmpFault": 0,
            f"Motor[{m}].ServoOut": 0,
            f"Motor[{m}].ActPos": 12.0,
            f"Motor[{m}].Servo.Kp": 1.0,
        }
    return Board(tmp_path, **(base | state))


class Panda:
    def __init__(self, **fields: str):
        self.fields = {
            "OUTENC1.VAL": "ZERO",
            "OUTENC2.VAL": "ZERO",
            "OUTENC3.VAL": "ZERO",
            "INENC1.HEALTH": "OK",
            "INENC2.HEALTH": "OK",
            "INENC3.HEALTH": "OK",
            "INENC2.VAL": "-1841",
        } | fields

    async def get(self, field: str) -> str:
        return self.fields[field]

    async def put(self, field: str, value: str | list[str]) -> None:
        raise AssertionError("arming must not write to the PandA")


def run(coro):  # type: ignore[no-untyped-def]
    return asyncio.run(coro)


async def _arm(b: Board, motors, panda: Panda, verify=()):  # type: ignore[no-untyped-def]
    async with b.open(SPEC) as session:
        return await arm_checked(session, SPEC, motors, panda, deltabot(), verify)


def test_motors_come_from_the_config_not_a_count():
    assert check_motors(SPEC, None) == MOTORS
    assert check_motors(SPEC, [2, 4, 2]) == (2, 4)
    with pytest.raises(ValueError, match="Motor 5 is not in"):
        check_motors(SPEC, [5])
    assert motors_for_axes(SPEC, ["z", "x"]) == (3, 1)
    with pytest.raises(ValueError, match="no motor for w"):
        motors_for_axes(SPEC, ["w"])


def test_kill_stops_every_motor_and_reads_it_back(tmp_path: Path):
    b = board(tmp_path, **{f"Motor[{m}].ClosedLoop": 1 for m in MOTORS})

    async def go():  # type: ignore[no-untyped-def]
        async with b.open(SPEC) as session:
            return await kill(session, MOTORS)

    status = run(go())
    assert all(s.killed for s in status) and len(status) == 4
    assert b.sent() == ["#1k", "#2k", "#3k", "#4k"]


def test_a_clean_arm_closes_the_named_motors_only(tmp_path: Path):
    b = board(tmp_path)
    status, problems = run(_arm(b, (1, 3), Panda()))
    assert problems == []
    assert [s.number for s in status if s.running] == [1, 3]
    assert b.sent() == ["#1j/", "#3j/"]


@pytest.mark.parametrize(
    ("state", "fields", "verify", "why"),
    [
        ({"Motor[2].AmpFault": 1}, {}, (), "amplifier fault"),
        ({"Motor[2].Servo.Kp": 0.1}, {}, (), "Servo.Kp 0.1, not 1"),
        ({"Motor[2].ActPos": -1841}, {}, (), "would output -1,841 on closing"),
        ({}, {"OUTENC2.VAL": "INENC2.VAL"}, (), "set it to ZERO"),
        ({}, {"INENC2.HEALTH": "Timeout"}, (), "reports 'Timeout'"),
        ({}, {}, ("Motor[2].Ctrl is Sys.ServoCtrl",), "Sys.ServoCtrl"),
    ],
)
def test_any_failed_check_sends_nothing(tmp_path: Path, state, fields, verify, why):  # type: ignore[no-untyped-def]
    b = board(tmp_path, **state)
    _, problems = run(_arm(b, (1, 2), Panda(**fields), verify))
    assert any(why in p for p in problems), problems
    assert b.sent() == []


def test_a_motor_on_no_rig_axis_is_refused(tmp_path: Path):
    b = board(tmp_path)
    _, problems = run(_arm(b, (4,), Panda()))
    assert problems == [
        "Motor[4] drives no rig axis (axis_motors): janus cannot check what "
        "its PandA output carries"
    ]
    assert b.sent() == []


def test_status_reads_every_field_of_every_motor(tmp_path: Path):
    b = board(tmp_path, **{"Motor[4].ServoOut": 37.0})

    async def go():  # type: ignore[no-untyped-def]
        async with b.open(SPEC) as session:
            return await read_status(session, MOTORS)

    status = run(go())
    assert status[3].servo_out == 37.0 and status[3].killed
    assert "Motor[4] killed" in status[3].line()


def test_a_trip_kills_every_configured_motor_even_if_the_hand_back_fails(
    tmp_path: Path,
):
    b = board(tmp_path, **{f"Motor[{m}].ClosedLoop": 1 for m in MOTORS})
    calls: list[str] = []

    async def hand_back(why: str) -> None:
        calls.append(why)
        raise ConnectionError("the PandA is not answering")

    async def go() -> None:
        async with Ck3mKill(SPEC, b.open(SPEC)) as killer:
            with pytest.raises(ConnectionError):
                await trip_actions(killer, hand_back)("watchdog: test")
            assert killer.killed == "watchdog: test"

    run(go())
    assert calls == ["watchdog: test"]  # the hand-back still ran
    assert b.sent() == ["#1k", "#2k", "#3k", "#4k"]


def test_a_failed_kill_still_hands_back(tmp_path: Path):
    calls: list[str] = []

    async def failing_kill(why: str) -> None:
        raise Ck3mError("CK3M not answering")

    async def hand_back(why: str) -> None:
        calls.append(why)

    with pytest.raises(Ck3mError):
        run(trip_actions(failing_kill, hand_back)("trip"))
    assert calls == ["trip"]
