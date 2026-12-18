import asyncio
import json
import sys
from pathlib import Path

import pytest
from typer.testing import CliRunner

from janus_motus.__main__ import app
from janus_motus.ck3m import BANNER, Ck3mError, Ck3mSession, Ck3mSpec, check_statement
from janus_motus.ck3m_rate import (
    ClockState,
    MotorState,
    plan_servo_rate,
    set_servo_rate,
)

PHASE = 20000.3385543823

# A CK3M that keeps state: assignments stick, #nk stops a motor and #nj/
# restarts it, the servo interval follows the divider, and every line it is
# sent is logged. argv: state JSON, log, and optionally a line to refuse.
FAKE = f"""
import json, re, sys
state_path, log_path = sys.argv[1], sys.argv[2]
refuse = sys.argv[3] if len(sys.argv) > 3 else None
state = json.load(open(state_path))
log = open(log_path, "a")
def value(name):
    if name == "Sys.ServoDeltaTime":
        return 1e6 * (state["Gate3[0].ServoClockDiv"] + 1) / state["Gate3[0].PhaseFreq"]
    return state[name]
canonical = {{k.lower(): k for k in list(state) + ["Sys.ServoDeltaTime"]}}
print("{BANNER}", flush=True)
for n, line in enumerate(sys.stdin, 1):
    line = line.strip()
    log.write(line + "\\n"); log.flush()
    error = f"stdin:{{n}}:1: error #21: ILLEGAL PARAMETER: {{line}}"
    if line == refuse:
        print(error, flush=True)
    elif m := re.fullmatch(r"#(\\d+)k", line):
        state[f"Motor[{{m[1]}}].ClosedLoop"] = state[f"Motor[{{m[1]}}].AmpEna"] = 0
    elif m := re.fullmatch(r"#(\\d+)j/", line):
        state[f"Motor[{{m[1]}}].ClosedLoop"] = state[f"Motor[{{m[1]}}].AmpEna"] = 1
    elif line == "save":
        state["saved"] = 1
        print("", flush=True)
    elif "=" in line:
        name, v = line.split("=")
        state[canonical[name.lower()]] = float(v)
    elif line.lower() in canonical:
        name = canonical[line.lower()]
        print(f"{{name}}={{value(name)}}", flush=True)
    else:
        print(error, flush=True)
    json.dump(state, open(state_path, "w"))
"""


def ck3m_state(**overrides: float) -> dict[str, float]:
    state = {
        "Gate3[0].PhaseFreq": PHASE,
        "Gate3[0].ServoClockDiv": 1,
        "Sys.ServoPeriod": 1000 * 2 / PHASE,
        "Sys.RtIntPeriod": 0,
        "Sys.ServoBusyCtr": 0,
        "Sys.ServoErrorCtr": 0,
        "Sys.MaxMotors": 32,
    }
    motors = {1: (1, 1, 0.0), 2: (1, 0, -1841), 3: (0, 0, 0)}
    for m, (running, kp, pos) in motors.items():
        state[f"Motor[{m}].ClosedLoop"] = running
        state[f"Motor[{m}].AmpEna"] = running
        state[f"Motor[{m}].Servo.Kp"] = kp
        state[f"Motor[{m}].ActPos"] = pos
    state.update(overrides)
    return state


class Board:
    def __init__(self, tmp_path: Path, refuse: str | None = None, **state: float):
        self.state_path = tmp_path / "state.json"
        self.log = tmp_path / "sent.log"
        self.state_path.write_text(json.dumps(ck3m_state(**state)))
        script = tmp_path / "gpascii.py"
        script.write_text(FAKE)
        self.command = [sys.executable, str(script)]
        self.command += [str(self.state_path), str(self.log)]
        if refuse:
            self.command.append(refuse)

    def open(self, spec: Ck3mSpec) -> Ck3mSession:
        return Ck3mSession(self.command, spec.timeout_s)

    def state(self) -> dict[str, float]:
        return json.loads(self.state_path.read_text())

    def sent(self) -> list[str]:
        """
        What was put to the board: its statements, without the queries.
        """

        lines = self.log.read_text().split() if self.log.exists() else []
        return [ln for ln in lines if ln.startswith("#") or "=" in ln or ln == "save"]


SPEC = Ck3mSpec(name="c", host="h", motors=(1, 2, 3))


def state_of(**changes: object) -> ClockState:
    motors = (
        MotorState(1, True, True, 1.0, 0.0),
        MotorState(2, True, True, 0.0, -1841.0),
        MotorState(3, False, False, 0.0, 0.0),
    )
    base = ClockState(PHASE, 1, 1000 * 2 / PHASE, 0, 99.99, 0, 0, motors)
    return ClockState(**{**base.__dict__, **changes})  # type: ignore[arg-type]


def test_speeding_up_slows_the_rti_before_the_servo_speeds_up():
    plan = plan_servo_rate(state_of(), SPEC, 20000.0)

    assert plan.servo_div == 0 and plan.rti_period == 1
    assert plan.reclose == (1, 2)
    assert plan.statements == (
        "#1k",
        "#2k",
        "Sys.RtIntPeriod=1",
        "Gate3[0].ServoClockDiv=0",
        f"Sys.ServoPeriod={1000 / PHASE:.9f}",
        "#1j/",
        "#2j/",
    )
    assert all(check_statement(s) for s in plan.statements)


def test_slowing_down_sets_the_rti_after_the_clock():
    state = state_of(servo_div=0, servo_period_ms=1000 / PHASE, rti_period=1)

    plan = plan_servo_rate(state, SPEC, 10000.0, save=True)

    assert plan.statements[2:5] == (
        "Gate3[0].ServoClockDiv=1",
        f"Sys.ServoPeriod={2000 / PHASE:.9f}",
        "Sys.RtIntPeriod=0",
    )
    assert plan.statements[-1] == "save"


def test_a_rate_the_phase_clock_cannot_make_is_refused():
    with pytest.raises(ValueError, match="divided by a whole number.*6,667"):
        plan_servo_rate(state_of(), SPEC, 15000.0)


def test_a_motor_that_would_kick_on_restart_is_refused():
    motors = (MotorState(2, True, True, 1.0, -1841.0),)

    with pytest.raises(ValueError, match="Motor\\[2\\] would give -1,841"):
        plan_servo_rate(state_of(motors=motors), SPEC, 20000.0)


def test_the_rate_it_is_already_at_sends_nothing_unless_saving():
    assert plan_servo_rate(state_of(), SPEC, 10000.0).statements == ()
    assert plan_servo_rate(state_of(), SPEC, 10000.0, save=True).statements == ("save",)


def test_no_motors_configured_is_refused():
    with pytest.raises(ValueError, match="lists no motors"):
        plan_servo_rate(state_of(), Ck3mSpec(name="c", host="h"), 20000.0)


@pytest.mark.parametrize(
    "line",
    [
        "Motor[1].Servo.Kp=0",
        "Sys.WpKey=$AAAAAAAA",
        "$$$",
        "reboot",
        "#1..3k",
        "#1j+",
        "enable plc 1",
        "Gate3[0].PhaseFreq=40000",
        "save;reboot",
    ],
)
def test_only_the_clock_motor_and_save_statements_can_be_sent(line: str):
    with pytest.raises(ValueError, match="not a statement janus sends"):
        check_statement(line)


def test_send_checks_every_statement_before_the_first_goes_out(tmp_path: Path):
    board = Board(tmp_path)

    async def go():
        async with board.open(SPEC) as session:
            await session.send(["#1k", "Motor[1].Servo.Kp=0"])

    with pytest.raises(ValueError):
        asyncio.run(go())
    assert board.sent() == []


def test_the_servo_rate_is_changed_restarted_and_checked(tmp_path: Path):
    board = Board(tmp_path)

    result = asyncio.run(set_servo_rate(SPEC, 20000.0, open_session=board.open))

    assert board.sent() == list(result.plan.statements)
    state = board.state()
    assert state["Gate3[0].ServoClockDiv"] == 0
    assert state["Sys.RtIntPeriod"] == 1
    assert state["Motor[1].ClosedLoop"] == state["Motor[2].ClosedLoop"] == 1
    assert state["Motor[3].ClosedLoop"] == 0  # was stopped; left alone
    assert "saved" not in state
    assert result.problems == ()
    assert result.after is not None and abs(result.after.servo_delta_us - 50.0) < 0.1


def test_a_refused_statement_stops_the_change_and_says_what_is_left_stopped(
    tmp_path: Path,
):
    board = Board(tmp_path, refuse="Gate3[0].ServoClockDiv=0")

    with pytest.raises(Ck3mError, match="Motors 1, 2 are left stopped"):
        asyncio.run(set_servo_rate(SPEC, 20000.0, open_session=board.open))

    assert board.sent() == [
        "#1k",
        "#2k",
        "Sys.RtIntPeriod=1",
        "Gate3[0].ServoClockDiv=0",
    ]


def test_a_dry_run_or_a_declined_change_sends_nothing(tmp_path: Path):
    board = Board(tmp_path)

    dry = asyncio.run(
        set_servo_rate(SPEC, 20000.0, dry_run=True, open_session=board.open)
    )
    declined = asyncio.run(
        set_servo_rate(
            SPEC, 20000.0, confirm=lambda _s, _p: False, open_session=board.open
        )
    )

    assert dry.plan.statements and dry.after is None
    assert declined.after is None
    assert board.sent() == []


def test_cli_servo_rate_dry_run_and_yes(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
):
    board = Board(tmp_path)

    def command(_spec: Ck3mSpec) -> list[str]:
        return board.command

    monkeypatch.setattr(Ck3mSpec, "ssh_command", command)
    config = tmp_path / "ck3m.toml"
    config.write_text('name = "c"\nhost = "h"\nmotors = [1, 2, 3]\n')
    runner = CliRunner()

    dry = runner.invoke(app, ["ck3m", "servo-rate", str(config), "20000", "--dry-run"])
    assert dry.exit_code == 0, dry.output
    assert "Servo: 10,000 Hz (ServoClockDiv 1) -> 20,000 Hz" in dry.output
    assert "Dry run: nothing sent." in dry.output
    assert board.sent() == []

    done = runner.invoke(app, ["ck3m", "servo-rate", str(config), "20000", "--yes"])
    assert done.exit_code == 0, done.output
    assert "Servo now 20,000 Hz" in done.output
    assert "Not saved" in done.output
    assert board.state()["Gate3[0].ServoClockDiv"] == 0

    again = runner.invoke(app, ["ck3m", "servo-rate", str(config), "20000", "--yes"])
    assert again.exit_code == 0 and "Nothing sent." in again.output


def test_cli_refuses_an_impossible_rate_before_sending(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
):
    board = Board(tmp_path)

    def command(_spec: Ck3mSpec) -> list[str]:
        return board.command

    monkeypatch.setattr(Ck3mSpec, "ssh_command", command)
    config = tmp_path / "ck3m.toml"
    config.write_text('name = "c"\nhost = "h"\nmotors = [1, 2, 3]\n')

    result = CliRunner().invoke(app, ["ck3m", "servo-rate", str(config), "15000"])

    assert result.exit_code == 1
    assert "not the 20,000.3 Hz phase clock" in result.output
    assert board.sent() == []
