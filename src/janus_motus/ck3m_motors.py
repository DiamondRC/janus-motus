"""
The CK3M's motors: their state, killing them and arming them.

Every function takes the motors it acts on from the CK3M config ('motors',
and 'axis_motors' to tie them to rig axes), never a count: a CK3M carries as
many as its project sets up.

Kill (#n k) opens the loop and drops the amplifier enable. It is never
refused, and is read back. On this spring-loaded flexure stage a killed axis
relaxes to rest.

Arm (#n j/) closes the loop where the motor stands. The pass-through then
sends the amplifier Servo.Kp * ActPos at once, ActPos being what the PandA's
encoder output carries. So arming is refused unless, for each motor:
  - the project is the locked one (ck3m verify: Kp 1, MaxDac and the rest),
  - its amplifier reports no fault,
  - the output it would give on closing is within max_reclose_output,
  - and, where it drives a rig axis, that axis's PandA output is idle (ZERO,
    or a source carrying near 0) and its encoder healthy.

Ck3mKill keeps one gpascii session open through a run so a watchdog trip
kills every configured motor with one write, independently of the PandA.
"""

from __future__ import annotations

import asyncio
from collections.abc import Awaitable, Callable, Sequence
from dataclasses import dataclass
from pathlib import Path

from janus_motus.ck3m import Ck3mError, Ck3mSession, Ck3mSpec
from janus_motus.panda import Connection, source_value
from janus_motus.rig import RigSpec

# Per motor, in this order.
STATUS_FIELDS = ("ClosedLoop", "AmpEna", "AmpFault", "ServoOut", "ActPos", "Servo.Kp")


@dataclass(frozen=True)
class MotorStatus:
    number: int
    closed_loop: bool | None
    amp_enabled: bool | None
    amp_fault: bool | None
    servo_out: float | None
    act_pos: float | None
    kp: float | None

    @property
    def running(self) -> bool:
        return bool(self.closed_loop) and bool(self.amp_enabled)

    @property
    def killed(self) -> bool:
        return self.closed_loop is False and self.amp_enabled is False

    @property
    def reclose_output(self) -> float | None:
        """
        What the pass-through (Servo.Kp * ActPos) gives once its loop closes.
        """

        if self.kp is None or self.act_pos is None:
            return None
        return self.kp * self.act_pos

    def line(self) -> str:
        def show(v: object) -> str:
            if v is None:
                return "?"
            if isinstance(v, bool):
                return "yes" if v else "no"
            return f"{v:g}" if isinstance(v, float) else str(v)

        state = "running" if self.running else "killed" if self.killed else "partial"
        return (
            f"Motor[{self.number}] {state}: loop {show(self.closed_loop)}, "
            f"amp {show(self.amp_enabled)}, fault {show(self.amp_fault)}, "
            f"ServoOut {show(self.servo_out)}, ActPos {show(self.act_pos)}, "
            f"Kp {show(self.kp)}"
        )


def check_motors(spec: Ck3mSpec, motors: Sequence[int] | None) -> tuple[int, ...]:
    """
    The motors to act on: those named, each one the config sets up, or every
    configured one when none are named.
    """

    if not spec.motors:
        raise ValueError("the CK3M config lists no motors")
    if not motors:
        return spec.motors
    unknown = [m for m in motors if m not in spec.motors]
    if unknown:
        raise ValueError(
            f"Motor {', '.join(map(str, unknown))} is not in the CK3M config's "
            f"motors ({', '.join(map(str, spec.motors))})"
        )
    return tuple(dict.fromkeys(motors))


def axis_of(spec: Ck3mSpec, motor: int) -> str | None:
    return next((a for a, m in spec.axis_motors.items() if m == motor), None)


async def read_status(session: Ck3mSession, motors: Sequence[int]) -> list[MotorStatus]:
    names = [f"Motor[{m}].{f}" for m in motors for f in STATUS_FIELDS]
    values = await session.read(names)
    out: list[MotorStatus] = []
    for i, m in enumerate(motors):
        v = [
            values[i * len(STATUS_FIELDS) + k].number for k in range(len(STATUS_FIELDS))
        ]

        def flag(x: float | None) -> bool | None:
            return None if x is None else bool(x)

        out.append(MotorStatus(m, flag(v[0]), flag(v[1]), flag(v[2]), v[3], v[4], v[5]))
    return out


async def kill(session: Ck3mSession, motors: Sequence[int]) -> list[MotorStatus]:
    """
    #n k for every motor, then read back: Ck3mError if any is not killed.
    """

    await session.send([f"#{m}k" for m in motors])
    status = await read_status(session, motors)
    alive = [s.number for s in status if not s.killed]
    if alive:
        raise Ck3mError(
            f"Motor {', '.join(map(str, alive))} still reads closed or enabled after #k"
        )
    return status


def arm_problems(spec: Ck3mSpec, status: Sequence[MotorStatus]) -> list[str]:
    """
    Why the CK3M side refuses to close these motors' loops.
    """

    problems: list[str] = []
    for s in status:
        name = f"Motor[{s.number}]"
        if s.amp_fault:
            problems.append(f"{name} reports an amplifier fault: clear it first")
        if s.kp is None or s.act_pos is None:
            problems.append(f"{name}: could not read Servo.Kp and ActPos")
            continue
        if s.kp != 1.0:
            problems.append(
                f"{name} has Servo.Kp {s.kp:g}, not 1: not the locked "
                "pass-through (ck3m verify)"
            )
        out = s.reclose_output
        if out is not None and abs(out) > spec.max_reclose_output:
            problems.append(
                f"{name} would output {out:,.0f} on closing (Kp x ActPos "
                f"{s.act_pos:,.0f}), more than max_reclose_output "
                f"{spec.max_reclose_output:g}: its PandA output must carry ~0"
            )
    return problems


async def panda_arm_problems(
    panda: Connection, rig: RigSpec, spec: Ck3mSpec, motors: Sequence[int]
) -> list[str]:
    """
    Why the PandA side refuses: each armed motor's rig axis must have its
    command output idle and its encoder healthy. A motor tied to no rig axis
    is refused too: janus cannot tell what it would be sent.
    """

    problems: list[str] = []
    for m in motors:
        axis = axis_of(spec, m)
        if axis is None:
            problems.append(
                f"Motor[{m}] drives no rig axis (axis_motors): janus cannot "
                "check what its PandA output carries"
            )
            continue
        wiring = rig.axis(axis)
        if wiring.dac is None:
            problems.append(f"{axis} has no dac (command output) in the rig")
            continue
        report = str(wiring.dac)
        source = await panda.get(report)
        if source != "ZERO":
            carried = await source_value(panda, source)
            if abs(carried) > spec.max_reclose_output:
                problems.append(
                    f"{report} reads {source} ({carried:,.0f}): set it to ZERO "
                    f"before arming Motor[{m}] ({axis})"
                )
        block = wiring.encoder.split(".", 1)[0]
        health = await panda.get(f"{block}.HEALTH")
        if health != "OK":
            problems.append(f"{block} ({axis}'s encoder) reports {health!r}")
    return problems


async def arm(session: Ck3mSession, motors: Sequence[int]) -> list[MotorStatus]:
    """
    #n j/ for every motor, then read back: Ck3mError if any is not running.
    Call only after arm_problems and panda_arm_problems are empty.
    """

    await session.send([f"#{m}j/" for m in motors])
    status = await read_status(session, motors)
    stopped = [s.number for s in status if not s.running]
    if stopped:
        raise Ck3mError(f"Motor {', '.join(map(str, stopped))} did not close after #j/")
    return status


class Ck3mKill:
    """
    A gpascii session held open through a run, so a watchdog trip kills every
    configured motor with one write. Use as an async context manager; call it
    with the trip's reason. Safe to call more than once.
    """

    def __init__(self, spec: Ck3mSpec, session: Ck3mSession | None = None):
        self.spec = spec
        self._session = session or Ck3mSession.for_spec(spec)
        self.killed: str | None = None

    async def __aenter__(self) -> Ck3mKill:
        await self._session.__aenter__()
        return self

    async def __aexit__(self, *exc: object) -> None:
        await self._session.__aexit__(*exc)  # pyright: ignore[reportArgumentType]

    async def __call__(self, why: str) -> None:
        if self.killed is None:
            self.killed = why
        await kill(self._session, self.spec.motors)


Action = Callable[[str], Awaitable[None]]


def trip_actions(*actions: Action) -> Action:
    """
    One on_trip from several, run in order. Each runs even if one before it
    failed (a hand-back that cannot reach the PandA must not stop the CK3M
    kill, nor the other way round); the first failure is raised after all.
    """

    async def run(why: str) -> None:
        first: BaseException | None = None
        for action in actions:
            try:
                await action(why)
            except asyncio.CancelledError:
                raise
            except Exception as exc:  # noqa: BLE001 - every action must run
                first = first or exc
        if first is not None:
            raise first

    return run


async def arm_checked(
    session: Ck3mSession,
    spec: Ck3mSpec,
    motors: Sequence[int],
    panda: Connection,
    rig: RigSpec,
    verify_problems: Sequence[str] = (),
) -> tuple[list[MotorStatus], list[str]]:
    """
    Every check, then arm. Returns (status, problems): problems non-empty
    means nothing was sent.
    """

    status = await read_status(session, motors)
    problems = [*verify_problems, *arm_problems(spec, status)]
    problems += await panda_arm_problems(panda, rig, spec, motors)
    if problems:
        return status, problems
    return await arm(session, motors), []


def motors_for_axes(spec: Ck3mSpec, axes: Sequence[str]) -> tuple[int, ...]:
    missing = [a for a in axes if a not in spec.axis_motors]
    if missing:
        raise ValueError(
            f"The CK3M config names no motor for {', '.join(missing)} (axis_motors)"
        )
    return tuple(dict.fromkeys(spec.axis_motors[a] for a in axes))


# Arm the motors behind some rig axes: (lines, problems). Injectable, so the
# automations that take an 'arm' can run against fakes.
ArmAxes = Callable[[Sequence[str]], Awaitable[tuple[list[str], list[str]]]]


def axes_armer(spec: Ck3mSpec, rig: RigSpec, expected: str | Path) -> ArmAxes:
    """
    For an automation's --arm: arm the motors behind the axes it will drive
    that are not already running, after every check (ck3m verify included).
    """

    async def arm_axes(axes: Sequence[str]) -> tuple[list[str], list[str]]:
        from janus_motus.ck3m_verify import verify
        from janus_motus.panda import Panda

        motors = motors_for_axes(spec, axes)
        locked = await verify(spec, expected)
        async with Ck3mSession.for_spec(spec) as session:
            idle = [
                s.number for s in await read_status(session, motors) if not s.running
            ]
            if not idle:
                return [f"CK3M: Motor {', '.join(map(str, motors))} already armed."], []
            async with Panda(rig.panda_address) as panda:
                status, problems = await arm_checked(
                    session, spec, idle, panda, rig, locked.problems
                )
        lines = [s.line() for s in status]
        if not problems:
            lines.append(f"CK3M: armed Motor {', '.join(map(str, idle))}.")
        return lines, problems

    return arm_axes
