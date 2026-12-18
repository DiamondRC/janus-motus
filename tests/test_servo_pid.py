"""
The rewritten PID (servo kind) beside the original (brett kind).
"""

from __future__ import annotations

import asyncio
import dataclasses
from pathlib import Path

import pytest

from janus_motus.panda import configure_pid, idle_state
from janus_motus.rig import PidSpec, RigSpec
from janus_motus.rig.controllers import KINDS
from rigs import BOARDS, DATA, RIG_0_1_1, deltabot
from test_drive import FakePanda

ROOT = Path(__file__).resolve().parents[1]


def _servo(rig: RigSpec, **changes: object) -> PidSpec:
    """
    The rig's PID, as the servo kind would run it: the same block wiring
    and gains, its own block, stepped by the PGEN clock.
    """

    pid = rig.require_pid()
    gains = {k: v for k, v in pid.gains.items() if k not in KINDS["servo"].absent}
    fields: dict[str, object] = {
        "block": "SERVO_PID1",
        "kind": "servo",
        "tick_source": f"{rig.clock_block}.OUT",
        "gains": gains,
        "capture_fields": (),
    }
    fields.update(changes)
    return dataclasses.replace(pid, **fields)  # type: ignore[arg-type]


def test_a_servo_loop_uses_its_own_field_names():
    servo = _servo(deltabot())
    assert servo.feedback_field == "SERVO_PID1.POSITION"
    assert servo.output_field == "SERVO_PID1.OUTPUT"
    assert servo.outputs() == ("SERVO_PID1.OUTPUT",)
    # No period to derive; dt is folded into the gains, never measured.
    assert servo.derived_gains() == {"DT_SOURCE_I": 0.0}
    assert "PID_PERIOD_I" not in servo.all_gains()


def test_a_servo_loop_refuses_what_its_block_lacks():
    rig = deltabot()
    with pytest.raises(ValueError, match="no K_TOT_I"):
        _servo(rig, gains={**rig.require_pid().gains, "K_TOT_I": 1.0})
    with pytest.raises(ValueError, match="DT_SOURCE_I must be 0"):
        _servo(rig, gains={"DT_SOURCE_I": 1.0})
    with pytest.raises(ValueError, match="tick_source"):
        _servo(rig, tick_source="")


def test_configure_wires_tick_enable_and_held_in_reset():
    rig = deltabot()
    panda = FakePanda()
    asyncio.run(configure_pid(panda, _servo(rig)))
    c = panda.calls

    assert c[0] == ("put", "SERVO_PID1.INIT", "ONE")
    assert ("put", "SERVO_PID1.POSITION", rig.require_pid().feedback_source) in c
    assert ("put", "SERVO_PID1.TICK", f"{rig.clock_block}.OUT") in c
    assert ("put", "SERVO_PID1.ENABLE", "ONE") in c
    assert ("put", "SERVO_PID1.HELD", "ZERO") in c
    assert ("put", "SERVO_PID1.DT_SOURCE_I", "0") in c
    assert not any(call[1].endswith(("REAL_INPUT", "PID_PERIOD_I")) for call in c)
    assert all(call != ("put", "SERVO_PID1.INIT", "ZERO") for call in c)


def test_a_named_loop_parses_and_swaps_in(tmp_path: Path):
    # The 0.1.1 rig, Brett's PID as its [pid], with the rewrite added beside.
    text = RIG_0_1_1.read_text()
    text = text.replace('board = "../boards/', f'board = "{BOARDS}/')
    text = text.replace('baseline = "../plant/', f'baseline = "{DATA}/plant/')
    text += """
[servo_pid]
kind = "servo"
block = "SERVO_PID1"
rate_hz = 10000
setpoint_source = "PGEN1.OUT"
feedback_source = "INENC1.VAL"

[servo_pid.gains]
KP_I = 0.004
"""
    path = tmp_path / "rig.toml"
    path.write_text(text)
    rig = RigSpec.from_toml(path)

    servo = rig.loop("servo_pid")
    assert servo.kind == "servo" and servo.tick_source == f"{rig.clock_block}.OUT"
    assert rig.with_loop("servo_pid").require_pid() is servo
    assert rig.with_loop("pid") is rig
    # The 0.1.1 image has no SERVO_PID block: the rig says so.
    assert any("SERVO_PID1" in p for p in rig.board_problems())
    assert ("SERVO_PID1.INIT", "ONE") in idle_state(rig)
    with pytest.raises(ValueError, match="no loop 'nn'"):
        rig.loop("nn")
