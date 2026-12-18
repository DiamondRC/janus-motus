"""
Changing the CK3M's servo rate: the servo clock divider, the period the
software works with, and the real-time interrupt's divider, with each
running motor's loop opened around the change and closed again after.

The pass-through writes each amplifier's DAC once per servo cycle, so the
servo rate is the fastest anything janus plays can reach the stage.

Sent one statement at a time (Ck3mSession.send), stopping at any refusal:
  #<n>k                        each configured motor that is running
  Sys.RtIntPeriod=<r>          first when speeding up, so the RTI never runs
                               faster than rti_max_hz; last when slowing down
  Gate3[g].ServoClockDiv=<d>   servo = phase / (d + 1)
  Sys.ServoPeriod=<ms>         1000 (d + 1) / phase
  #<n>j/                       each motor that was running, closed again
  save                         only if asked; otherwise a reset undoes it
"""

from __future__ import annotations

import asyncio
import math
from collections.abc import Callable, Sequence
from dataclasses import dataclass

from janus_motus.ck3m import Ck3mError, Ck3mSession, Ck3mSpec

# Divisors offered when the asked-for rate is not one.
_DIVISORS = range(8)

# How close the measured servo interval must be to the planned one.
DELTA_TOLERANCE = 0.05

# Reads of Sys.ServoDeltaTime averaged when checking the new rate.
DELTA_READS = 5

# How far a clock may run over its nominal rate and still count as it.
RATE_SLACK = 0.005

# Wait after the change before checking it.
SETTLE_S = 0.5


@dataclass(frozen=True)
class MotorState:
    number: int
    closed_loop: bool
    amp_enabled: bool
    kp: float
    act_pos: float

    @property
    def running(self) -> bool:
        return self.closed_loop and self.amp_enabled

    @property
    def output(self) -> float:
        """
        What the pass-through (Servo.Kp * ActPos) gives once its loop closes.
        """

        return self.kp * self.act_pos


@dataclass(frozen=True)
class ClockState:
    phase_hz: float
    servo_div: int
    servo_period_ms: float
    rti_period: int
    servo_delta_us: float
    busy: float
    errors: float
    motors: tuple[MotorState, ...]

    @property
    def servo_hz(self) -> float:
        return self.phase_hz / (self.servo_div + 1)

    @property
    def rti_hz(self) -> float:
        return self.servo_hz / (self.rti_period + 1)


@dataclass(frozen=True)
class RatePlan:
    servo_div: int
    servo_hz: float
    servo_period_ms: float
    rti_period: int
    reclose: tuple[int, ...]
    statements: tuple[str, ...]

    @property
    def rti_hz(self) -> float:
        return self.servo_hz / (self.rti_period + 1)


@dataclass(frozen=True)
class RateResult:
    before: ClockState
    plan: RatePlan
    sent: tuple[str, ...]
    after: ClockState | None
    problems: tuple[str, ...]


def _clock_names(spec: Ck3mSpec) -> list[str]:
    g = spec.clock_gate
    names = [
        f"Gate3[{g}].PhaseFreq",
        f"Gate3[{g}].ServoClockDiv",
        "Sys.ServoPeriod",
        "Sys.RtIntPeriod",
        "Sys.ServoBusyCtr",
        "Sys.ServoErrorCtr",
    ]
    for m in spec.motors:
        names += [
            f"Motor[{m}].ClosedLoop",
            f"Motor[{m}].AmpEna",
            f"Motor[{m}].Servo.Kp",
            f"Motor[{m}].ActPos",
        ]

    return names


async def read_clock_state(session: Ck3mSession, spec: Ck3mSpec) -> ClockState:
    """
    The clocks, counters and each configured motor, as the CK3M has them.
    """

    names = _clock_names(spec)
    values = await session.read([*names, *["Sys.ServoDeltaTime"] * DELTA_READS])
    numbers: list[float] = []
    for v in values:
        if v.number is None:
            raise Ck3mError(f"could not read {v.name}: {v.error or v.text!r}")
        numbers.append(v.number)
    clock, rest = numbers[:6], numbers[6 : len(names)]
    deltas = numbers[len(names) :]
    motors = tuple(
        MotorState(
            number=m,
            closed_loop=bool(rest[4 * i]),
            amp_enabled=bool(rest[4 * i + 1]),
            kp=rest[4 * i + 2],
            act_pos=rest[4 * i + 3],
        )
        for i, m in enumerate(spec.motors)
    )

    return ClockState(
        phase_hz=clock[0],
        servo_div=int(clock[1]),
        servo_period_ms=clock[2],
        rti_period=int(clock[3]),
        servo_delta_us=sum(deltas) / len(deltas),
        busy=clock[4],
        errors=clock[5],
        motors=motors,
    )


def plan_servo_rate(
    state: ClockState, spec: Ck3mSpec, rate_hz: float, save: bool = False
) -> RatePlan:
    """
    The statements that put the servo at rate_hz, or ValueError if the
    phase clock cannot be divided to it or a motor would kick when its loop
    closes again. An unchanged clock plans nothing (but 'save', if asked).
    """

    if not spec.motors:
        raise ValueError(
            "The CK3M config lists no motors; name the ones to stop and "
            "restart around the change (motors = [1, 2, 3])"
        )
    div = round(state.phase_hz / rate_hz) - 1
    if div < 0 or abs(state.phase_hz / (div + 1) - rate_hz) > 0.005 * rate_hz:
        rates = ", ".join(f"{state.phase_hz / (d + 1):,.0f}" for d in _DIVISORS)
        raise ValueError(
            f"{rate_hz:,.0f} Hz is not the {state.phase_hz:,.1f} Hz phase clock "
            f"divided by a whole number; the servo can run at {rates} Hz"
        )

    servo_hz = state.phase_hz / (div + 1)
    period_ms = 1000.0 * (div + 1) / state.phase_hz
    # rti_max_hz is nominal: the phase clock is not exactly round (20,000.34
    # Hz here), so a nominal 10 kHz interrupt runs a touch over 10,000.
    rti = max(0, math.ceil(servo_hz / (spec.rti_max_hz * (1 + RATE_SLACK))) - 1)
    running = [m for m in state.motors if m.running]
    for m in running:
        if abs(m.output) > spec.max_reclose_output:
            raise ValueError(
                f"Motor[{m.number}] would give {m.output:,.0f} DAC counts the "
                f"moment its loop closes again (Servo.Kp {m.kp:g} x ActPos "
                f"{m.act_pos:,.0f}), more than max_reclose_output "
                f"{spec.max_reclose_output:g}: zero its input first (its OUTENC "
                "on the PandA), then try again"
            )

    unchanged = (
        div == state.servo_div
        and rti == state.rti_period
        and abs(period_ms - state.servo_period_ms) < 1e-6
    )
    statements: list[str] = []
    if not unchanged:
        g = spec.clock_gate
        clock = [
            f"Gate3[{g}].ServoClockDiv={div}",
            f"Sys.ServoPeriod={period_ms:.9f}",
        ]
        rti_line = [f"Sys.RtIntPeriod={rti}"]
        faster = rti > state.rti_period
        statements += [f"#{m.number}k" for m in running]
        statements += rti_line + clock if faster else clock + rti_line
        statements += [f"#{m.number}j/" for m in running]
    if save:
        statements.append("save")

    return RatePlan(
        servo_div=div,
        servo_hz=servo_hz,
        servo_period_ms=period_ms,
        rti_period=rti,
        reclose=tuple(m.number for m in running),
        statements=tuple(statements),
    )


def describe(state: ClockState, plan: RatePlan) -> list[str]:
    """
    The change, for the operator to confirm.
    """

    lines = [
        f"Phase clock {state.phase_hz:,.1f} Hz.",
        f"Servo: {state.servo_hz:,.0f} Hz (ServoClockDiv {state.servo_div}) -> "
        f"{plan.servo_hz:,.0f} Hz (ServoClockDiv {plan.servo_div}).",
        f"Real-time interrupt: {state.rti_hz:,.0f} Hz (RtIntPeriod "
        f"{state.rti_period}) -> {plan.rti_hz:,.0f} Hz (RtIntPeriod "
        f"{plan.rti_period}).",
    ]
    stopping = any(s.endswith("k") for s in plan.statements)
    for m in state.motors:
        if not m.running:
            what = "not running; left alone"
        elif stopping:
            out = round(m.output) + 0  # an int, so never "-0"
            what = f"stopped and restarted; output on restart {out:,.0f} counts"
        else:
            what = "running; untouched"
        lines.append(f"Motor[{m.number}]: {what}.")
    if plan.statements:
        lines.append("Sends, in order: " + "; ".join(plan.statements))
    else:
        lines.append("Already at that rate: nothing to send.")

    return lines


def check_change(
    before: ClockState, plan: RatePlan, after: ClockState
) -> tuple[str, ...]:
    """
    Whatever about the CK3M after the change is not as planned.
    """

    problems: list[str] = []
    if after.servo_div != plan.servo_div:
        problems.append(f"ServoClockDiv is {after.servo_div}, not {plan.servo_div}")
    if abs(after.servo_period_ms - plan.servo_period_ms) > 1e-6:
        problems.append(
            f"Sys.ServoPeriod is {after.servo_period_ms:g} ms, "
            f"not {plan.servo_period_ms:g}"
        )
    if after.rti_period != plan.rti_period:
        problems.append(f"RtIntPeriod is {after.rti_period}, not {plan.rti_period}")
    expected_us = 1e6 / plan.servo_hz
    if abs(after.servo_delta_us - expected_us) > DELTA_TOLERANCE * expected_us:
        problems.append(
            f"the servo runs every {after.servo_delta_us:.1f} us, not {expected_us:.1f}"
        )
    if after.busy > before.busy or after.errors > before.errors:
        problems.append(
            f"servo overruns since the change: busy {before.busy:g} -> "
            f"{after.busy:g}, errors {before.errors:g} -> {after.errors:g}"
        )
    for m in after.motors:
        if m.number in plan.reclose and not m.running:
            problems.append(f"Motor[{m.number}] is not running again")

    return tuple(problems)


async def set_servo_rate(
    spec: Ck3mSpec,
    rate_hz: float,
    *,
    save: bool = False,
    dry_run: bool = False,
    confirm: Callable[[ClockState, RatePlan], bool] = lambda _s, _p: True,
    open_session: Callable[[Ck3mSpec], Ck3mSession] = Ck3mSession.for_spec,
) -> RateResult:
    """
    Read the CK3M, plan the change, and unless dry_run (or 'confirm'
    declines) make it and check it. A statement the CK3M refuses stops the
    change there; the error says what was sent before it.
    """

    async with open_session(spec) as session:
        before = await read_clock_state(session, spec)
        plan = plan_servo_rate(before, spec, rate_hz, save)
        if dry_run or not plan.statements or not confirm(before, plan):
            return RateResult(before, plan, (), None, ())

        sent: list[str] = []
        for statement in plan.statements:
            try:
                await session.send([statement])
            except Ck3mError as exc:
                raise Ck3mError(
                    f"{exc}. Sent before it: {'; '.join(sent) or 'nothing'}. "
                    + _stopped_note(sent)
                ) from exc
            sent.append(statement)

        await asyncio.sleep(SETTLE_S)
        after = await read_clock_state(session, spec)

    problems = check_change(before, plan, after)

    return RateResult(before, plan, tuple(sent), after, problems)


def _stopped_note(sent: Sequence[str]) -> str:
    killed = [s[1:-1] for s in sent if s.endswith("k")]
    restarted = {s[1:-2] for s in sent if s.endswith("j/")}
    left = [m for m in killed if m not in restarted]
    if not left:
        return "No motor was left stopped."

    return (
        f"Motors {', '.join(left)} are left stopped (amps off); check with "
        "ck3m read before restarting them."
    )
