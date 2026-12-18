"""
PandA control for open-loop excitation capture.
"""

# pyright: reportUnknownVariableType=false, reportUnknownMemberType=false

from __future__ import annotations

import asyncio
import json
import sys
import time
from collections.abc import Awaitable, Callable, Sequence
from dataclasses import dataclass, field
from typing import TYPE_CHECKING, Any, Protocol

from janus_motus.following import (
    dataset_names,
    stamp_bit_names,
    stamp_capture_scales,
    stamp_lqr_shadow,
)
from janus_motus.rig import LqrSpec, PidSpec, RigSpec

if TYPE_CHECKING:
    from janus_motus.guard import WatchRecord


class Connection(Protocol):
    """
    The PandA operations the orchestration needs.
    """

    async def put(self, field: str, value: str | list[str]) -> None: ...

    async def get(self, field: str) -> str: ...

    async def get_list(self, field: str) -> list[str]:
        """
        A multi-line field, one entry per line (e.g. PCAP.BITS0.BITS).
        """
        ...

    async def disarm(self) -> None: ...

    async def capture(
        self, file_path: str, start: Callable[[], Awaitable[None]]
    ) -> list[str]:
        """
        Open the data port, arm, call 'start',
        stream to HDF5 until the run ends,
        and return the files written.
        """
        ...


# How long the client buffers captured data before handing it to the writer.
# Anything still buffered is lost if the capture is cancelled: at 1 s a
# Ctrl-C 0.46 s into a run kept nothing (2026-10-09 13:16).
CAPTURE_FLUSH_S = 0.1

# Longest a control-port command may wait for its answer. Without a limit a
# lost answer hangs the run for good, part way through putting the board
# back (2026-10-09 13:48). The server's worst stall since its fix is 41 ms;
# before it, ~1.9 s. A table can be a million lines, so it gets longer.
COMMAND_TIMEOUT_S = 5.0
TABLE_TIMEOUT_S = 60.0

# pos_mux values that are constants, not fields with a value to read.
POS_MUX_CONSTANTS = {"ZERO": 0.0}

# Largest report step tolerated when a different source takes over an encoder
# output. The stage's own ring is a few hundred counts, so anything past this
# means the report would jump and the controller downstream slam the motor.
MAX_SWITCH_STEP = 2000.0


async def source_value(panda: Connection, source: str) -> float:
    """
    The number a pos_mux source is currently carrying.

    A mux reads back the NAME of its source ("PID.REAL_OUTPUT"), and has no
    attribute holding that source's value, so the value must be read from the
    source field itself.
    """

    if source in POS_MUX_CONSTANTS:
        return POS_MUX_CONSTANTS[source]

    return float(await panda.get(source))


async def put_mux(panda: Connection, mux: str, source: str) -> str:
    """
    Point a mux at 'source', in whichever spelling the board takes.

    A single-instance block drops its number in mux values ("PID.REAL_OUTPUT"
    for PID1), as it does in capture datasets. Returns the spelling used.
    """

    names = [n.removesuffix(".Value") for n in dataset_names(source)]
    for name in names[:-1]:
        try:
            await panda.put(mux, name)
            return name
        except Exception:  # noqa: BLE001 (the board refuses an unknown label)
            continue
    await panda.put(mux, names[-1])
    return names[-1]


def _period_micros(sample_rate_hz: float) -> str:
    return f"{1e6 / sample_rate_hz:g}"


def _format(value: float) -> str:
    """
    Render a gain for the PandA, keeping whole numbers free of a ".0".
    """

    return str(int(value)) if float(value).is_integer() else repr(float(value))


# One FPGA clock cycle (125 MHz), in us: the width of a tick.
TICK_WIDTH_US = "0.008"


async def configure_clock(
    panda: Connection, block: str, rate_hz: float, tick: bool = False
) -> None:
    """
    Run a CLOCK block at 'rate_hz' with a 50% duty cycle, or, with 'tick', a
    one-cycle pulse per period.

    A controller's TICK (servo_pid, the NN) is level-sensitive: it starts a
    tick whenever TICK is high and it is idle. On a 50% clock it ran many
    ticks per period, each over a few hundred ns, so its velocity and the
    setpoint differences its feedforward uses were ~0 and the loop went
    unstable (SERVO_PID1, 2026-12-08). Rising-edge consumers (PGEN's TRIG)
    see the same edges either way.
    """

    await panda.put(f"{block}.PERIOD.UNITS", "us")
    await panda.put(f"{block}.PERIOD", _period_micros(rate_hz))
    await panda.put(f"{block}.WIDTH.UNITS", "us")
    await panda.put(
        f"{block}.WIDTH", TICK_WIDTH_US if tick else _period_micros(2.0 * rate_hz)
    )


async def start_clocks(
    panda: Connection, clocks: list[tuple[str, float]], sync: str = ""
) -> None:
    """
    Run each (CLOCK block, rate) given.

    A CLOCK restarts whenever its period is set, so clocks set one after
    another run at an arbitrary offset from each other, a new one each run.
    For PGEN's clock and PCAP's that offset is when, within a capture period,
    a command step is recorded: up to 25 us at 40 kHz, 45 degrees at 5 kHz,
    different every run. With 'sync' (a BITS block) they are all parked on
    its OUTA, set while stopped, and started by one write on the same tick;
    as their periods are whole multiples of each other they stay locked.
    """

    if not sync:
        for block, rate in clocks:
            await configure_clock(panda, block, rate)
            await panda.put(f"{block}.ENABLE", "ONE")
        return

    await panda.put(f"{sync}.A", "0")
    for block, _ in clocks:
        await panda.put(f"{block}.ENABLE", f"{sync}.OUTA")
    for block, rate in clocks:
        await configure_clock(panda, block, rate)
    await panda.put(f"{sync}.A", "1")


async def configure_pid(panda: Connection, pid: PidSpec) -> dict[str, str]:
    """
    Route the loop and load its gains, leaving it held in reset.

    Returns every gain read back afterwards, so the record says what the
    hardware actually took rather than what the rig file asked for.
    """

    # INIT high holds the loop in reset: gains and muxes must only move while
    # the integrator is clamped, or the first enabled sample sees a stale term.
    kind = pid.loop_kind
    await panda.put(f"{pid.block}.INIT", "ONE")
    await panda.put(f"{pid.block}.SETPOINT", pid.setpoint_source)
    await panda.put(pid.feedback_field, pid.feedback_source)
    if kind.ticked:
        await panda.put(f"{pid.block}.TICK", pid.tick_source)
    for name, source in kind.wiring.items():
        await panda.put(f"{pid.block}.{name}", source)

    gains = pid.all_gains()
    for name, value in gains.items():
        await panda.put(f"{pid.block}.{name}", _format(value))

    return {name: await panda.get(f"{pid.block}.{name}") for name in gains}


async def run_trajectory_capture(
    panda: Connection,
    rig: RigSpec,
    table: list[str],
    file_path: str,
    repeats: int = 1,
    shadow_lqr: bool = False,
    release_loop: bool = True,
    close_lqr: bool = False,
    lqr_watchdog: bool = True,
    stop: asyncio.Event | None = None,
    trip_kill: Callable[[str], Awaitable[None]] | None = None,
) -> tuple[list[str], dict[str, str]]:
    """
    Play a setpoint trajectory through the PID loop and capture the response.

    With 'release_loop' False the PID stays in reset throughout, so PGEN
    only times the capture: a noise run with the loop open.

    With 'close_lqr' the LQR drives instead: the PID stays in reset and the
    driven axis's encoder output reports the LQR's output for the run, under
    a watchdog (see engage_lqr). Everything goes back to the PID after.
    'trip_kill' (the CK3M's motors, ck3m_motors.Ck3mKill) runs first when
    the watchdog trips or the run fails with the LQR driving; an operator
    stop (Ctrl-C) only hands back to the PID.
    'lqr_watchdog' False leaves the watchdog only recording: nothing hands
    back until the run ends, fails or is interrupted.

    Setting 'stop' ends the run early and keeps what was captured: a closed
    LQR is handed back first, then PCAP is disarmed, which ends the capture
    normally, so the data is written and stamped as for a full run.

    Returns the files written and the PID gains as the hardware reports them.
    """

    pid = rig.require_pid()
    before: dict[str, float] = {}
    shadow: LqrShadow | None = None
    stopper: asyncio.Future[None] | None = None

    async def _stop_when_asked(event: asyncio.Event) -> None:
        await event.wait()
        if shadow is not None and shadow.closed:
            await hand_back(panda, rig, shadow, "operator stop (Ctrl-C)")
        await panda.disarm()  # the capture ends as normal, data intact

    async def _start() -> None:
        nonlocal stopper
        # Release the trajectory and the loop together, after PCAP is armed.
        await panda.put(f"{rig.pgen_block}.ENABLE", "ONE")
        if release_loop and not close_lqr:
            await panda.put(f"{pid.block}.INIT", "ZERO")
        if shadow is not None and shadow.closed:
            await engage_lqr(panda, rig, shadow)
        elif shadow is not None:
            await release_lqr_shadow(panda, rig, shadow)
        if stop is not None:
            stopper = asyncio.ensure_future(_stop_when_asked(stop))

    try:
        # Load the trajectory with PGEN stopped and the loop in reset.
        await panda.put(f"{rig.pgen_block}.ENABLE", "ZERO")
        gains = await configure_pid(panda, pid)

        await panda.put(f"{rig.pgen_block}.TABLE", table)
        await panda.put(f"{rig.pgen_block}.REPEATS", str(repeats))
        await panda.put(f"{rig.pgen_block}.TRIG", f"{rig.clock_block}.OUT")

        # PGEN steps one setpoint per loop iteration; PCAP samples faster so
        # the captured response is not itself the band limit.
        # A ticked loop steps on this clock: one pulse per period.
        ticks = pid.loop_kind.ticked and pid.tick_source == f"{rig.clock_block}.OUT"
        await configure_clock(panda, rig.clock_block, rig.pgen_rate_hz, tick=ticks)
        await configure_clock(panda, rig.capture_clock, rig.sample_rate_hz)
        await panda.put(f"{rig.clock_block}.ENABLE", "ONE")
        await panda.put(f"{rig.capture_clock}.ENABLE", "ONE")

        await _arm_capture_fields(panda, rig, pid)
        words = await arm_bit_words(panda, link_bits(rig))

        # Capture position in the PID's own units, as it compares them.
        scale = rig.encoder_capture_scale()
        before = await scale_encoder_capture(panda, rig, scale)
        if shadow_lqr or close_lqr:
            shadow = await arm_lqr_shadow(panda, rig, table, repeats, close_lqr)
            shadow.watch.armed = lqr_watchdog
            shadow.kill = trip_kill

        files = await panda.capture(file_path, _start)
        if stopper is not None and stopper.done():
            await stopper  # surface a failed hand-back
        stamp_bit_names(file_path, words)
        stamp_capture_scales(file_path, dict.fromkeys(before, scale), before)
        if shadow is not None:
            await finish_lqr_shadow(panda, rig, shadow)
            stamp_lqr_shadow(file_path, shadow.as_json())
            shadow = None  # finished and restored

        return files, gains
    finally:
        # Each step runs whatever the others did: a stuck or refused command,
        # or a second Ctrl-C, once left the LQR wired and the encoders
        # scaled (2026-10-09 13:48).
        steps = Steps()
        if shadow is not None and shadow.closed:  # before anything else
            if shadow.kill is not None and sys.exc_info()[1] is not None:
                # The run failed with the LQR driving: kill as a trip would.
                await steps.run(shadow.kill("the run failed part way"))
            await steps.run(hand_back(panda, rig, shadow, "the run failed part way"))
        # Let a stop in progress finish its disarm, rather than cancel it with
        # the command in flight.
        await steps.run(settle(stopper, COMMAND_TIMEOUT_S))
        await steps.put(panda, f"{rig.pgen_block}.ENABLE", "ZERO")
        await steps.put(panda, f"{pid.block}.INIT", "ONE")
        if shadow is not None:  # the run failed part way: restore regardless
            await steps.run(finish_lqr_shadow(panda, rig, shadow))
        await steps.run(restore_encoder_capture(panda, before))
        await steps.run(panda.disarm())
        if sys.exc_info()[1] is None:  # never mask the error that ended the run
            steps.raise_first()


async def scale_encoder_capture(
    panda: Connection, rig: RigSpec, scale: float
) -> dict[str, float]:
    """
    Set every encoder's capture SCALE, returning what each one was.

    SCALE is applied by the PandA server as data is read out and captured;
    the PID takes the raw encoder inside the FPGA, so the loop never sees
    it. Each value is read before anything is written, so a failure part
    way leaves nothing to restore that was not first recorded.
    """

    before = {
        axis.encoder: float(await panda.get(f"{axis.encoder}.SCALE"))
        for axis in rig.axes
    }
    for name in before:
        await panda.put(f"{name}.SCALE", _format(scale))

    return before


async def restore_encoder_capture(panda: Connection, before: dict[str, float]) -> None:
    """
    Put every encoder's capture SCALE back as it was found.
    """

    steps = Steps()
    for name, value in before.items():
        await steps.put(panda, f"{name}.SCALE", _format(value))
    steps.raise_first()


# ---------------------------------------------------------------------------
# LQR shadow: the LQR computes on the PID run's own inputs, output unwired.
# Closed (drive --lqr): the same, but the LQR's output drives the stage.

# GEN is polled for the whole run so the report can say when commits began
# and how steadily they came: densely at first, where the onset is, then
# sparsely. 50 ms is far inside a 16-bit wrap even at the full 10 kHz. Each
# read is timed when sent and when answered: the value is from somewhere in
# between, and a slow answer is the server stalling, not the bridge.
GEN_FAST_S = 0.005
GEN_FAST_FOR_S = 0.1
GEN_SLOW_S = 0.05


class Steps:
    """
    Teardown steps that each run whatever the ones before did.

    A put that fails (or waits past its timeout) is noted and the rest still
    go ahead; the first failure is raised once all have been tried. A
    cancellation (a second Ctrl-C) is noted the same way, so it cannot cut
    the putting-back short; it is raised again at the end.
    """

    def __init__(self) -> None:
        self.first: BaseException | None = None

    async def run(self, step: Awaitable[Any]) -> None:
        try:
            await step
        except BaseException as e:  # noqa: BLE001 (keep going; raised at the end)
            if self.first is None:
                self.first = e

    async def put(self, panda: Connection, field: str, value: str | list[str]) -> None:
        await self.run(panda.put(field, value))

    def raise_first(self) -> None:
        if self.first is not None:
            raise self.first


# The closed-loop watchdog polls as fast as the control port answers (~1 ms
# a read, three reads a poll), resting this long between polls.
WATCH_S = 0.002


def _new_watch() -> WatchRecord:
    from janus_motus.guard import WatchRecord

    return WatchRecord()


@dataclass
class LqrShadow:
    """
    What a shadow (or closed-loop) run changed, and what the LQR showed.
    """

    saved: dict[str, str]  # field -> value before the run, for restoring
    saved_table: list[str] = field(default_factory=lambda: [])
    holds: list[int] = field(default_factory=lambda: [])  # per-axis start, counts
    driven: int = 0  # LQR axis following the trajectory
    # (sent s, answered s, GEN), both times from release
    gen: list[tuple[float, float, int]] = field(default_factory=lambda: [])
    export_status: int | None = None
    released_at: float | None = None
    poller: Any = None  # the task polling GEN while the run goes on
    stop: Any = None
    # Closed loop only: the LQR's output reports the driven axis.
    closed: bool = False
    report: str = ""  # the encoder output block it drives, e.g. OUTENC1
    report_source: str = ""  # that output's source before, given back after
    handover: float | None = None  # first U the watchdog saw, counts
    # s from release to the switch landing. Negative: switched in before the
    # release (from 2026-10-09). On 2026-10-08 it was after, and the LQR ran
    # unconnected for the control-port round trips in between (~1.5 ms).
    handed_over_at: float | None = None
    handed_back: str | None = None  # why the PID's source was put back
    handed_back_at: float | None = None  # s from release to that put answered
    watch: WatchRecord = field(default_factory=_new_watch)
    # Run first on a trip or a failed run (the CK3M's motors), if any.
    kill: Any = None

    def as_json(self) -> str:
        record: dict[str, Any] = {
            "holds": self.holds,
            "holds_units": "counts",
            "setpoint_reference": "absolute",
            "driven": self.driven,
            "gen": self.gen,
            "export_status": self.export_status,
        }
        if self.closed:
            record |= {
                "closed": True,
                "others": "ZERO",
                "report": self.report,
                "report_source": self.report_source,
                "handover": self.handover,
                "handed_over_at": self.handed_over_at,
                "handed_back": self.handed_back,
                "handed_back_at": self.handed_back_at,
                "watch": self.watch.as_dict(),
            }
        return json.dumps(record)


def _shadow_fields(rig: RigSpec, lqr: LqrSpec) -> list[str]:
    fields = [f"{lqr.block}.INIT"]
    fields += [f"{lqr.block}.{k}{i}" for k in ("POS", "SP", "SV") for i in range(3)]
    fields += [
        f"{h}.{x}"
        for h in lqr.holds[: len(rig.axes)]
        for x in ("ENABLE", "TRIG", "START")
    ]
    fields += [f"{lqr.pgen}.{x}" for x in ("ENABLE", "TRIG", "REPEATS")]
    return fields


def counts_table(rig: RigSpec, table: list[str]) -> list[str]:
    """
    The PID's trajectory (setpoint units, nm) re-expressed in encoder counts.

    The LQR multiplies its setpoints by 0.256, as it does its positions, so
    it must be given counts; 1000 / 256 counts per nm, rounded.
    """

    per_unit = rig.setpoint_counts()
    return [str(round(float(v) * per_unit)) for v in table]


async def arm_lqr_shadow(
    panda: Connection,
    rig: RigSpec,
    table: list[str],
    repeats: int = 1,
    closed: bool = False,
) -> LqrShadow:
    """
    Wire the LQR to the run's inputs, in counts: the driven axis to the
    PID's absolute trajectory, the others held at their starts (in shadow)
    or at zero (closed, as the LQR will be run).

    Everything touched is read before anything is written, and put back if
    arming fails part way. The LQR stays in reset until released; in shadow
    its outputs are captured, never routed. Closed, engage_lqr routes one.
    """

    lqr = rig.require_lqr()
    pid = rig.require_pid()
    shadow = LqrShadow(saved={f: await panda.get(f) for f in _shadow_fields(rig, lqr)})
    shadow.saved_table = await panda.get_list(f"{lqr.pgen}.TABLE")
    shadow.driven = next(
        (i for i, a in enumerate(rig.axes) if a.encoder == pid.feedback_source), 0
    )
    if closed:
        shadow.closed = True
        shadow.report = rig.axes[shadow.driven].require_encoder_out()
        shadow.report_source = await panda.get(f"{shadow.report}.VAL")
        if shadow.report_source.split(".")[0].rstrip("0123456789") == (
            lqr.block.rstrip("0123456789")
        ):
            raise ValueError(
                f"{shadow.report}.VAL already reads from {shadow.report_source}; "
                "refusing to run rather than restore the LQR as its source after"
            )

    try:
        await panda.put(f"{lqr.block}.INIT", "ONE")  # rewired only while in reset

        # The trajectory again, in counts. Started by the PID's generator
        # going active and stepped by the same clock, so the two move on the
        # same edges with no software skew between them.
        await panda.put(f"{lqr.pgen}.ENABLE", "ZERO")
        await panda.put(f"{lqr.pgen}.TABLE", counts_table(rig, table))
        await panda.put(f"{lqr.pgen}.REPEATS", str(repeats))
        await panda.put(f"{lqr.pgen}.TRIG", f"{rig.clock_block}.OUT")
        await panda.put(f"{lqr.pgen}.ENABLE", f"{rig.pgen_block}.ACTIVE")

        for i, axis in enumerate(rig.axes):
            await panda.put(f"{lqr.block}.POS{i}", axis.encoder)
            await panda.put(f"{lqr.block}.SV{i}", "ZERO")  # SV columns of K are zero
            if closed and i != shadow.driven:
                await panda.put(f"{lqr.block}.SP{i}", "ZERO")
                continue

            hold = lqr.holds[i]
            start = round(float(await panda.get(axis.encoder)))  # raw counts
            shadow.holds.append(start)

            # A counter that never counts is a settable constant: ENABLE's
            # rising edge loads START into OUT. Read back, because the run is
            # meaningless if it did not take.
            await panda.put(f"{hold}.TRIG", "ZERO")
            await panda.put(f"{hold}.START", str(start))
            await panda.put(f"{hold}.ENABLE", "ZERO")
            await panda.put(f"{hold}.ENABLE", "ONE")
            held = round(float(await panda.get(f"{hold}.OUT")))
            if held != start:
                raise ValueError(
                    f"{hold}.OUT reads {held} after loading {start}; "
                    "the hold did not take, so the shadow run would be meaningless"
                )

            if i == shadow.driven:
                # Absolute, as the PID's setpoint is: the PID pulls the stage
                # from wherever it sits onto the trajectory as the run starts.
                await panda.put(f"{lqr.block}.SP{i}", f"{lqr.pgen}.OUT")
            else:
                await panda.put(f"{lqr.block}.SP{i}", f"{hold}.OUT")

        for output in lqr.outputs(len(rig.axes)):
            await panda.put(f"{output}.CAPTURE", "Value")
        await panda.put(f"{lqr.pgen}.OUT.CAPTURE", "Value")
    except BaseException:
        await _restore_lqr_shadow(panda, lqr, shadow)
        raise

    return shadow


async def release_lqr_shadow(
    panda: Connection, rig: RigSpec, shadow: LqrShadow
) -> None:
    """
    Release the LQR and start polling GEN for the rest of the run.
    """

    lqr = rig.require_lqr()
    await panda.put(f"{lqr.block}.INIT", "ZERO")
    shadow.released_at = time.monotonic()
    # Read once here, not only in the poller: the poller may not get a turn
    # before a short run ends, and the report needs a start and an end.
    await _read_gen(panda, lqr, shadow)
    shadow.stop = asyncio.Event()
    shadow.poller = asyncio.ensure_future(_poll_gen(panda, lqr, shadow))


async def engage_lqr(panda: Connection, rig: RigSpec, shadow: LqrShadow) -> None:
    """
    Hand the LQR the driven axis's encoder output, then release it.

    In reset the LQR's output reads 0, as the reset PID's does, so it is
    switched in first with no step, and takes over at the release: the
    moment U leaves 0 in the capture, on the FPGA's clock, not after however
    many control-port round trips. Refused if the reset LQR does not read
    what the report carries now. The release itself steps the report to K.x;
    the watchdog's first poll trips past MAX_SWITCH_STEP.

    The LQR's output has no clamp, so from then on the watchdog hands the
    report back if the following error, the output or the travel passes its
    limit. It reacts in milliseconds, not within a servo cycle: it stops a
    runaway, it does not prevent one.
    """

    lqr = rig.require_lqr()
    output = lqr.outputs(len(rig.axes))[shadow.driven]

    reported = await source_value(panda, shadow.report_source)
    u = float(await panda.get(output))
    if abs(u - reported) > MAX_SWITCH_STEP:
        raise ValueError(
            f"The LQR's {output} reads {u:,.0f} in reset, so switching it into "
            f"{shadow.report} would step the report from {reported:,.0f} by "
            f"{abs(u - reported):,.0f} counts, past the {MAX_SWITCH_STEP:,.0f} "
            "limit. Expected 0: check the LQR is in reset."
        )

    await put_mux(panda, f"{shadow.report}.VAL", output)
    switched = time.monotonic()
    await release_lqr_shadow(panda, rig, shadow)
    if shadow.released_at is not None:
        shadow.handed_over_at = round(switched - shadow.released_at, 4)  # < 0
    shadow.watch.stop = asyncio.Event()
    shadow.watch.task = asyncio.ensure_future(_watch_lqr(panda, rig, shadow))


async def hand_back(
    panda: Connection, rig: RigSpec, shadow: LqrShadow, why: str
) -> None:
    """
    Give the encoder output back to its own source and stop the LQR.

    The two puts go back to back. A GEN read once sat between them and the
    server took 41 ms to answer it, so the LQR ran on for that long
    (2026-10-09 13:06). GEN polling is told to stop instead; INIT resets GEN
    to 0, and the report cuts its timeline at that drop. Safe to call more
    than once; only the first reason and time are kept.
    """

    if not shadow.closed:
        return
    lqr = rig.require_lqr()
    await panda.put(f"{shadow.report}.VAL", shadow.report_source)
    back = time.monotonic()
    await panda.put(f"{lqr.block}.INIT", "ONE")
    if shadow.stop is not None:
        shadow.stop.set()
    if shadow.handed_back is None:
        shadow.handed_back = why
        if shadow.released_at is not None:
            shadow.handed_back_at = round(back - shadow.released_at, 4)


async def _watch_lqr(panda: Connection, rig: RigSpec, shadow: LqrShadow) -> None:
    from janus_motus.guard import Channel, Guard, Limits

    lqr = rig.require_lqr()
    axis = rig.axes[shadow.driven]
    channel = Channel(
        axis.name,
        axis.encoder,
        lqr.outputs(len(rig.axes))[shadow.driven],
        setpoint=f"{lqr.pgen}.OUT",  # counts too
        nm_per_count=rig.nm_per_count,
        window=(
            None if axis.safe_travel is None else (-axis.safe_travel, axis.safe_travel)
        ),
    )

    def first(readings: list[Any]) -> None:
        shadow.handover = readings[0].output  # the first U seen after release

    async def trip(why: str) -> None:
        async def back(reason: str) -> None:
            await hand_back(panda, rig, shadow, reason)

        if shadow.kill is None:
            await back(why)
            return
        from janus_motus.ck3m_motors import trip_actions

        await trip_actions(shadow.kill, back)(why)

    guard = Guard(
        panda,
        [channel],
        Limits(max_error_nm=lqr.abort_error, max_output=lqr.abort_output),
        trip,
        record=shadow.watch,
        on_first=first,
    )
    await guard.run(shadow.released_at)


async def settle(task: asyncio.Future[Any] | None, timeout: float = 1.0) -> None:
    """
    Let a helper task finish, then forget it: whatever it raised, and even if
    it was cancelled, it must not stop the board being put back. One still
    running after 'timeout' (stuck on a command) is cancelled.
    """

    if task is None:
        return
    if not task.done():
        await asyncio.wait([task], timeout=timeout)
    if not task.done():
        task.cancel()
        await asyncio.wait([task], timeout=timeout)
    if task.done() and not task.cancelled():
        task.exception()  # retrieved, so asyncio does not log it as lost


async def _stop_watch(shadow: LqrShadow) -> None:
    watch = shadow.watch
    if watch.task is None:
        return
    watch.stop.set()
    await settle(watch.task)
    watch.task = None


async def _read_gen(panda: Connection, lqr: LqrSpec, shadow: LqrShadow) -> float:
    t0 = shadow.released_at or time.monotonic()
    sent = time.monotonic() - t0
    gen = int(float(await panda.get(f"{lqr.block}.GEN")))
    answered = time.monotonic() - t0
    shadow.gen.append((round(sent, 4), round(answered, 4), gen))
    return sent


async def _poll_gen(panda: Connection, lqr: LqrSpec, shadow: LqrShadow) -> None:
    while not shadow.stop.is_set():
        elapsed = await _read_gen(panda, lqr, shadow)
        gap = GEN_FAST_S if elapsed < GEN_FAST_FOR_S else GEN_SLOW_S
        try:
            await asyncio.wait_for(shadow.stop.wait(), timeout=gap)
        except TimeoutError:
            pass


async def _stop_polling(shadow: LqrShadow) -> None:
    if shadow.poller is None:
        return
    shadow.stop.set()
    await settle(shadow.poller)
    shadow.poller = None


async def finish_lqr_shadow(panda: Connection, rig: RigSpec, shadow: LqrShadow) -> None:
    """
    Stop polling, read the LQR's end state, and put back everything it changed.
    """

    lqr = rig.require_lqr()
    steps = Steps()
    await steps.run(hand_back(panda, rig, shadow, "the run ended"))
    await steps.run(_stop_watch(shadow))
    await steps.run(_stop_polling(shadow))
    if shadow.released_at is not None and not shadow.closed:
        await steps.run(_read_gen(panda, lqr, shadow))

    async def export_status() -> None:
        status = await panda.get(f"{lqr.block}.EXPORT_STATUS")
        shadow.export_status = int(float(status))

    await steps.run(export_status())
    await steps.run(_restore_lqr_shadow(panda, lqr, shadow))
    steps.raise_first()


async def _restore_lqr_shadow(
    panda: Connection, lqr: LqrSpec, shadow: LqrShadow
) -> None:
    """
    Put back every field the shadow read, stopping the LQR first (and, closed,
    taking the encoder output off it before that).
    """

    steps = Steps()
    if shadow.closed:
        await steps.put(panda, f"{shadow.report}.VAL", shadow.report_source)
    await steps.run(_stop_watch(shadow))
    await steps.run(_stop_polling(shadow))
    await steps.put(panda, f"{lqr.block}.INIT", "ONE")
    await steps.put(panda, f"{lqr.pgen}.ENABLE", "ZERO")  # before its table goes back
    await steps.put(panda, f"{lqr.pgen}.TABLE", shadow.saved_table)
    for name, value in shadow.saved.items():
        if not name.endswith(".INIT"):
            await steps.put(panda, name, value)
    await steps.put(panda, f"{lqr.block}.INIT", shadow.saved[f"{lqr.block}.INIT"])
    steps.raise_first()


# PCAP carries bit_out signals packed into 32-bit words, PCAP.BITS0..3.
PCAP_BIT_WORDS = 4


def link_bits(rig: RigSpec) -> tuple[str, ...]:
    """
    The bit signals that say whether an axis's feedback link is healthy.

    INENCn.CONN drops when the encoder raises its error bit or stops
    answering, and OUTENC's ENABLE is wired to it, so the controller loses
    its feedback at the same moment. OUTENCn.CLK is the controller clocking
    the BISS slave; a stretch with no activity means it stopped reading.
    """

    bits: list[str] = []
    for axis in rig.axes:
        block = axis.encoder.split(".", 1)[0]
        bits.append(f"{block}.CONN")
        if axis.encoder_out is not None:
            bits.append(f"{axis.encoder_out}.CLK")

    return tuple(bits)


async def arm_bit_words(
    panda: Connection, wanted: tuple[str, ...]
) -> dict[int, list[str]]:
    """
    Capture every PCAP bit word carrying one of 'wanted'.

    Returns {word: bit names in order} so the capture can be decoded by name.
    Positions are image-dependent, so they are read from the board rather
    than assumed.
    """

    words: dict[int, list[str]] = {}
    for word in range(PCAP_BIT_WORDS):
        names = await panda.get_list(f"PCAP.BITS{word}.BITS")
        if any(name in names for name in wanted):
            words[word] = names
            await panda.put(f"PCAP.BITS{word}.CAPTURE", "Value")

    found = {name for names in words.values() for name in names}
    missing = sorted(set(wanted) - found)
    if missing:
        raise ValueError(f"No PCAP bit word carries {missing} on this image")

    return words


async def _arm_capture_fields(
    panda: Connection, rig: RigSpec, pid: PidSpec | None
) -> None:
    """
    Select the datasets PCAP records and gate it on the trajectory window.
    """

    for axis in rig.axes:
        await panda.put(f"{axis.encoder}.CAPTURE", "Value")
    await panda.put(f"{rig.command_source}.CAPTURE", "Value")
    if pid is not None:
        for output in pid.outputs():
            await panda.put(f"{output}.CAPTURE", "Value")
    await panda.put("PCAP.TS_START.CAPTURE", "Value")

    # ENABLE frames the run, TRIG paces the samples inside it. Triggering on
    # PGEN.ACTIVE instead would fire once and capture a single sample.
    await panda.put("PCAP.ENABLE", f"{rig.pgen_block}.ACTIVE")
    await panda.put("PCAP.GATE", "ONE")
    await panda.put("PCAP.TRIG", f"{rig.capture_clock}.OUT")
    await panda.put("PCAP.TRIG_EDGE", "Rising")


# Encoder-output settings a driven output must share with the first axis's:
# the CK3M reads each as an amplifier command, so they must all be one kind.
OUTPUT_CONFIG_FIELDS = ("PROTOCOL", "BITS", "ENCODING")

# Polls of PGEN's output, 10 ms apart, while it plays its zeroing table.
ZERO_POLLS = 50


async def check_output_config(panda: Connection, rig: RigSpec, dac: str) -> None:
    """
    Refuse an encoder output that is not set up like the first axis's.

    OUTENC2/3 started as quadrature with BITS = 0, passing their encoders
    through (2026-10-06); driving one before it is set up as a command output
    like OUTENC1 would send the CK3M nothing it can read.
    """

    block = dac.split(".", 1)[0]
    reference = next(a.dac for a in rig.axes if a.dac is not None).split(".", 1)[0]
    if block == reference or not block.startswith("OUTENC"):
        return

    wrong: list[str] = []
    for name in OUTPUT_CONFIG_FIELDS:
        want = await panda.get(f"{reference}.{name}")
        have = await panda.get(f"{block}.{name}")
        if have != want:
            wrong.append(f"{block}.{name} is {have!r} ({reference}'s is {want!r})")
    if wrong:
        raise ValueError(
            f"{block} is not set up as a command output like {reference}: "
            + "; ".join(wrong)
        )


async def open_loop_problems(
    panda: Connection, rig: RigSpec, axes: Sequence[str]
) -> list[str]:
    """
    What would stop run_axis_capture on any of 'axes', found before the first
    drive rather than part way through a long run: an axis with no command
    output, an output not set up like the first, or one carrying a value
    that switching it to ZERO (or PGEN) would step the amplifier by.
    """

    problems: list[str] = []
    for axis in axes:
        try:
            await check_output_config(panda, rig, rig.axis(axis).require_dac())
        except ValueError as exc:
            problems.append(str(exc))
    for wiring in rig.axes:
        if wiring.dac is None:
            continue
        source = await panda.get(wiring.dac)
        value = await source_value(panda, source)
        if abs(value) > MAX_SWITCH_STEP:
            problems.append(
                f"{wiring.dac} carries {source} ({value:g} counts); switching it "
                f"would step {wiring.name}'s amplifier command by more than "
                f"{MAX_SWITCH_STEP:g}: set it to ZERO first"
            )

    return problems


async def zero_pgen(panda: Connection, rig: RigSpec, pgen: str = "") -> None:
    """
    Play a one-line zero table so PGEN's output is 0 before it is wired in.

    PGEN holds its last value when it stops or is disabled (pgen.vhd only
    writes OUT on a trigger), so whatever the previous table ended on would
    otherwise step onto the amplifier at the switch. Needs the PGEN clock
    running.
    """

    pgen = pgen or rig.pgen_block
    out = rig.command_source if pgen == rig.pgen_block else f"{pgen}.OUT"
    await panda.put(f"{pgen}.ENABLE", "ZERO")
    await panda.put(f"{pgen}.TABLE", ["0"])
    await panda.put(f"{pgen}.REPEATS", "1")
    await panda.put(f"{pgen}.ENABLE", "ONE")
    try:
        for _ in range(ZERO_POLLS):
            if await source_value(panda, out) == 0.0:
                return
            await asyncio.sleep(0.01)
    finally:
        await panda.put(f"{pgen}.ENABLE", "ZERO")

    raise RuntimeError(f"{out} did not reach 0 after a zero table")


def drive_pgens(rig: RigSpec, axes: Sequence[str]) -> dict[str, str]:
    """
    The PGEN each of 'axes' is driven from, in order: the rig's own PGEN
    first, then its extra_pgens. Raises ValueError for more axes than PGENs.
    """

    pgens = (rig.pgen_block, *rig.extra_pgens)
    if len(axes) > len(pgens):
        raise ValueError(
            f"Driving {len(axes)} axes at once needs {len(axes)} PGENs; rig "
            f"{rig.name!r} has {', '.join(pgens)} (add extra_pgens to the rig)"
        )
    if len(set(axes)) != len(axes):
        raise ValueError(f"An axis is named twice in {list(axes)}")

    return dict(zip(axes, pgens, strict=False))


async def run_multi_capture(
    panda: Connection,
    rig: RigSpec,
    tables: dict[str, list[str]],
    file_path: str,
) -> dict[str, str]:
    """
    Drive one or more axes together open loop, each from its own PGEN, and
    capture the response; returns {axis: PGEN}. Each table plays once.

    The rig's PGEN starts the run; every other PGEN is enabled by its
    ACTIVE and stepped by the same clock, so the tables advance on the same
    edges (as the LQR shadow's PGEN does). Every axis not driven is held at
    ZERO, every PGEN's output is captured, and every output gets its source
    back afterwards. No early stop: a table always plays to its end (they
    all end at zero), so the stage is never stepped back from a large
    command.
    """

    axes = list(tables)
    pgens = drive_pgens(rig, axes)
    lengths = {len(t) for t in tables.values()}
    if len(lengths) != 1:
        raise ValueError(f"Tables played together must be one length, not {lengths}")
    dacs = {axis: rig.axis(axis).require_dac() for axis in axes}
    sources = {dacs[a]: f"{pgens[a]}.OUT" for a in axes}
    sources[dacs[axes[0]]] = rig.command_source
    outputs = list(sources) + [
        a.dac for a in rig.axes if a.dac is not None and a.dac not in sources
    ]
    for dac in dacs.values():
        await check_output_config(panda, rig, dac)
    original = {output: await panda.get(output) for output in outputs}
    extras = [pgens[a] for a in axes[1:]]
    switched: list[str] = []

    async def _start() -> None:
        await panda.put(f"{rig.pgen_block}.ENABLE", "ONE")

    try:
        if rig.pid is not None:  # its output is off the stage, but keep it reset
            await panda.put(f"{rig.pid.block}.INIT", "ONE")
        for pgen in pgens.values():
            await panda.put(f"{pgen}.ENABLE", "ZERO")
            await panda.put(f"{pgen}.TRIG", f"{rig.clock_block}.OUT")
        clocks = [(rig.clock_block, rig.drive_rate_hz)]
        if rig.capture_clock != rig.clock_block:
            clocks.append((rig.capture_clock, rig.sample_rate_hz))
        await start_clocks(panda, clocks, rig.clock_sync)

        for axis in axes:
            pgen = pgens[axis]
            await zero_pgen(panda, rig, pgen)
            await panda.put(f"{pgen}.TABLE", tables[axis])
            await panda.put(f"{pgen}.REPEATS", "1")
        for pgen in extras:
            await panda.put(f"{pgen}.ENABLE", f"{rig.pgen_block}.ACTIVE")

        for output in outputs:
            source = sources.get(output, "ZERO")
            was = await source_value(panda, original[output])
            now = await source_value(panda, source)
            if abs(now - was) > MAX_SWITCH_STEP:
                raise ValueError(
                    f"Switching {output} from {original[output]} ({was:g}) to "
                    f"{source} ({now:g}) would step the amplifier command by "
                    f"{abs(now - was):g} counts"
                )
            await put_mux(panda, output, source)
            switched.append(output)

        await _arm_capture_fields(panda, rig, None)
        for pgen in extras:
            await panda.put(f"{pgen}.OUT.CAPTURE", "Value")
        words = await arm_bit_words(panda, link_bits(rig))

        await panda.capture(file_path, _start)
        stamp_bit_names(file_path, words)

        return pgens
    finally:
        steps = Steps()
        for output in switched:
            await steps.run(put_mux(panda, output, original[output]))
        await steps.put(panda, f"{rig.pgen_block}.ENABLE", "ZERO")
        for pgen in extras:
            await steps.put(panda, f"{pgen}.ENABLE", "ZERO")
            await steps.put(panda, f"{pgen}.TRIG", "ZERO")
            await steps.put(panda, f"{pgen}.OUT.CAPTURE", "No")
        await steps.put(panda, f"{rig.clock_block}.ENABLE", "ZERO")
        if rig.clock_sync:
            await steps.put(panda, f"{rig.clock_sync}.A", "0")
        await steps.run(panda.disarm())
        if sys.exc_info()[1] is None:  # never mask the error that ended the run
            steps.raise_first()


async def run_axis_capture(
    panda: Connection,
    rig: RigSpec,
    axis: str,
    table: list[str],
    repeats: int,
    file_path: str,
    stop: asyncio.Event | None = None,
) -> list[str]:
    """
    Drive a single axis in open-loop and capture the response.

    PGEN is muxed straight into the axis's command output (its OUTENC, which
    the CK3M passes to the amplifier) and every other axis's output is held
    at ZERO, so only this axis is driven. Each output gets its original
    source back afterwards, so a recon leaves the rig wired as it found it.
    Neither switch may step an output by more than MAX_SWITCH_STEP.

    Setting 'stop' takes the drive off at once (the output to ZERO) and ends
    the capture normally, keeping the data.
    """

    wiring = rig.axis(axis)
    dac = wiring.require_dac()
    outputs = [dac] + [a.dac for a in rig.axes if a.dac is not None and a.dac != dac]
    await check_output_config(panda, rig, dac)
    original = {output: await panda.get(output) for output in outputs}
    switched: list[str] = []
    stopper: asyncio.Future[None] | None = None

    async def _stop_when_asked(event: asyncio.Event) -> None:
        await event.wait()
        await put_mux(panda, dac, "ZERO")
        await panda.disarm()  # the capture ends as normal, data intact

    async def _start() -> None:
        nonlocal stopper
        await panda.put(f"{rig.pgen_block}.ENABLE", "ONE")
        if stop is not None:
            stopper = asyncio.ensure_future(_stop_when_asked(stop))

    try:
        if rig.pid is not None:  # its output is off the stage, but keep it reset
            await panda.put(f"{rig.pid.block}.INIT", "ONE")
        await panda.put(f"{rig.pgen_block}.ENABLE", "ZERO")
        await panda.put(f"{rig.pgen_block}.TRIG", f"{rig.clock_block}.OUT")
        clocks = [(rig.clock_block, rig.drive_rate_hz)]
        if rig.capture_clock != rig.clock_block:
            clocks.append((rig.capture_clock, rig.sample_rate_hz))
        await start_clocks(panda, clocks, rig.clock_sync)

        await zero_pgen(panda, rig)
        # Load the waveform with PGEN stopped.
        await panda.put(f"{rig.pgen_block}.TABLE", table)
        await panda.put(f"{rig.pgen_block}.REPEATS", str(repeats))

        for output in outputs:
            source = rig.command_source if output == dac else "ZERO"
            was = await source_value(panda, original[output])
            now = await source_value(panda, source)
            if abs(now - was) > MAX_SWITCH_STEP:
                raise ValueError(
                    f"Switching {output} from {original[output]} ({was:g}) to "
                    f"{source} ({now:g}) would step the amplifier command by "
                    f"{abs(now - was):g} counts"
                )
            await put_mux(panda, output, source)
            switched.append(output)

        # Every encoder is captured, not just this axis's, to show
        # cross-coupling into the axes that are not being driven.
        await _arm_capture_fields(panda, rig, None)
        words = await arm_bit_words(panda, link_bits(rig))

        files = await panda.capture(file_path, _start)
        if stopper is not None and stopper.done():
            await stopper  # surface a failed stop
        stamp_bit_names(file_path, words)

        return files
    finally:
        steps = Steps()
        await steps.run(settle(stopper, COMMAND_TIMEOUT_S))
        # The amplifier commands first, driven axis first.
        for output in switched:
            await steps.run(put_mux(panda, output, original[output]))
        await steps.put(panda, f"{rig.pgen_block}.ENABLE", "ZERO")
        await steps.put(panda, f"{rig.clock_block}.ENABLE", "ZERO")
        if rig.clock_sync:
            await steps.put(panda, f"{rig.clock_sync}.A", "0")
        await steps.run(panda.disarm())
        if sys.exc_info()[1] is None:  # never mask the error that ended the run
            steps.raise_first()


# The API version to assume when the server reports no version number. In
# pandablocks 0.10 the version gates only Arm(last=True), which janus never
# uses, so the conservative floor keeps every command janus does send working
# while still refusing anything that declares a real minimum.
UNVERSIONED_API = (0, 0)

# Attempts at the identify handshake before a timeout is reported.
CONNECT_ATTEMPTS = 3


def _tolerate_unversioned_server() -> None:
    """
    Let pandablocks connect to a server whose *IDN? carries no version.

    A PandABlocks-server built from a working tree reports its git hash where
    a release reports "major.minor" (the deltabot image says "SW: ab0bd2f"),
    and pandablocks asserts on that rather than degrading. Without this the
    client cannot open a connection to the rig at all.
    """

    from pandablocks.responses import API_EXTRACT, Identification

    def software_api(self: Identification) -> tuple[int, int]:
        match = API_EXTRACT.match(self.software)
        if match is None:
            return UNVERSIONED_API

        major, minor = match.groups()

        return (int(major), int(minor))

    Identification.software_api = software_api  # type: ignore[method-assign]


class Panda:
    """
    Async pandablocks client wrapper.
    - "pandablocks" is imported lazily so importing
    this module needs neither the library nor a live PandA.
    """

    def __init__(self, address: str):
        self._address = address
        self._client: Any = None

    async def __aenter__(self) -> Panda:
        from pandablocks.asyncio import AsyncioClient

        _tolerate_unversioned_server()

        # pandablocks allows the identify handshake only 1 s, and a cold
        # connection to this rig has been measured at 0.63 s and seen to miss
        # it outright, so a timeout here is retried before it is believed.
        for attempt in range(CONNECT_ATTEMPTS):
            self._client = AsyncioClient(self._address)
            try:
                await self._client.__aenter__()
                return self
            except TimeoutError:
                if attempt == CONNECT_ATTEMPTS - 1:
                    raise

        raise AssertionError("unreachable")

    async def __aexit__(self, *exc: object) -> None:
        assert self._client is not None
        await self._client.__aexit__(*exc)
        self._client = None

    async def put(self, field: str, value: str | list[str]) -> None:
        from pandablocks.commands import Put

        assert self._client is not None
        timeout = COMMAND_TIMEOUT_S if isinstance(value, str) else TABLE_TIMEOUT_S
        await self._client.send(Put(field, value), timeout)

    async def get(self, field: str) -> str:
        from pandablocks.commands import Get

        assert self._client is not None
        result = await self._client.send(Get(field), COMMAND_TIMEOUT_S)

        return result if isinstance(result, str) else str(result)

    async def get_list(self, field: str) -> list[str]:
        from pandablocks.commands import Get

        assert self._client is not None
        result = await self._client.send(Get(field), TABLE_TIMEOUT_S)

        items: list[Any] = result if isinstance(result, list) else [result]

        return [str(v) for v in items]

    async def query(self, line: str) -> list[str]:
        """
        A raw read-only query ('*BLOCKS?', 'PID.*?'): the reply's lines,
        without their leading '!' and the closing '.'. Anything that is not
        a query is refused.
        """

        from pandablocks.commands import Raw

        if not line.endswith("?"):
            raise ValueError(f"Only queries may be sent raw, not {line!r}")
        assert self._client is not None
        reply: list[str] = await self._client.send(Raw([line]), COMMAND_TIMEOUT_S)
        if reply and reply[0].startswith("ERR"):
            raise ValueError(f"{line} -> {reply[0]}")
        return [r.removeprefix("!") for r in reply if r not in (".", "")]

    async def disarm(self) -> None:
        from pandablocks.commands import Disarm

        assert self._client is not None
        await self._client.send(Disarm(), COMMAND_TIMEOUT_S)

    async def capture(
        self, file_path: str, start: Callable[[], Awaitable[None]]
    ) -> list[str]:
        from pandablocks.commands import Arm
        from pandablocks.hdf import create_default_pipeline, stop_pipeline
        from pandablocks.responses import EndData, ReadyData

        assert self._client is not None
        pipeline = create_default_pipeline(iter([file_path]), {})
        started = False
        try:
            async for data in self._client.data(
                scaled=False, flush_period=CAPTURE_FLUSH_S
            ):
                if isinstance(data, ReadyData):
                    await self._client.send(Arm())
                    if not started:
                        await start()
                        started = True
                else:
                    pipeline[0].queue.put_nowait(data)
                    if isinstance(data, EndData):
                        break
        finally:
            stop_pipeline(pipeline)

        return [file_path]


# ---------------------------------------------------------------------------
# Reset: the board as janus leaves it between runs.


def _same(current: str, wanted: str) -> bool:
    """
    Whether a field already reads what reset would write.

    Mux values may come back in the single-instance spelling ("PID.REAL_OUTPUT"
    for "PID1.REAL_OUTPUT"), and numbers in another format ("1" for "1.0").
    """

    spellings = {n.removesuffix(".Value") for n in dataset_names(wanted)}
    if current in spellings:
        return True
    try:
        return float(current) == float(wanted)
    except ValueError:
        return False


def idle_state(rig: RigSpec) -> list[tuple[str, str]]:
    """
    Every field a drive, shadow or closed-loop LQR run changes, with its idle
    value, in the order to put them back: the controller's report first,
    then every other axis's amplifier command at ZERO, then the loops into
    reset, then the rest.

    Every axis's command output is idle, not only the PID's: the CK3M's
    pass-through sends each amplifier Kp x what its OUTENC carries the moment
    its loop closes, and a reflash once left OUTENC2/3 on their own encoders
    (2026-10, again 2026-12-08), which would kick y and z.
    """

    pid = rig.require_pid()
    fields: list[tuple[str, str]] = []
    reports: set[str] = set()
    for axis in rig.axes:
        if axis.encoder != pid.feedback_source:
            continue
        # The PID's axis (rig.with_pid_axis picks it): its amplifier command
        # carries the PID's output, 0 while INIT holds it.
        command = axis.dac or (
            f"{axis.encoder_out}.VAL" if axis.encoder_out is not None else None
        )
        if command is not None:
            fields.append((command, pid.output_field))
            reports.add(command)
    for axis in rig.axes:
        if axis.dac is not None and axis.dac not in reports:
            fields.append((axis.dac, "ZERO"))
    fields += [(f"{pid.block}.INIT", "ONE"), (f"{rig.pgen_block}.ENABLE", "ZERO")]
    fields += [(f"{loop.block}.INIT", "ONE") for loop in rig.loops.values()]
    if rig.lqr is not None:
        lqr = rig.lqr
        fields += [(f"{lqr.block}.INIT", "ONE"), (f"{lqr.pgen}.ENABLE", "ZERO")]
        fields += [(f"{lqr.pgen}.TRIG", "ZERO")]
        fields += [
            (f"{lqr.block}.{k}{i}", "ZERO")
            for k in ("POS", "SP", "SV")
            for i in range(3)
        ]
        for hold in lqr.holds:
            fields += [
                (f"{hold}.ENABLE", "ZERO"),
                (f"{hold}.TRIG", "ZERO"),
                (f"{hold}.START", "0"),
            ]
    fields += [(f"{axis.encoder}.SCALE", "1") for axis in rig.axes]

    return fields


async def reset_board(
    panda: Connection, rig: RigSpec, dry_run: bool = False
) -> list[tuple[str, str, str]]:
    """
    Put the board back to its idle state; returns (field, was, now) for each
    field that was not already idle. With 'dry_run' nothing is written.

    For a board a run left part way (2026-10-09 13:48). Every field is tried
    whatever the others did; the first failure is raised at the end. PCAP is
    disarmed too, in case a capture was left armed.
    """

    changes: list[tuple[str, str, str]] = []
    steps = Steps()
    for name, wanted in idle_state(rig):
        current = await panda.get(name)
        if _same(current, wanted):
            continue
        changes.append((name, current, wanted))
        if dry_run:
            continue
        if name.endswith(".VAL") and not name.startswith("INENC"):
            await steps.run(put_mux(panda, name, wanted))
        else:
            await steps.put(panda, name, wanted)
    if not dry_run:
        await steps.run(panda.disarm())
    steps.raise_first()

    return changes
