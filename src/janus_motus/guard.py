"""
One closed-loop watchdog for every controller janus hands the stage to (the
LQR, PID1, SERVO_PID1, the NN): a software guard, polling over the control
port.

What it watches is a list of Channels, one per driven axis: the encoder
(counts), the controller's output, and optionally the setpoint. What it
allows is Limits: following error, output, an absolute window on position,
and status fields (an encoder's HEALTH, a block's OVERRUN) read every Nth
poll. The first poll after the handover also checks the output has not
stepped. Past any limit it calls on_trip once (armed) or only records it
(disarmed, a watch-only run).

Handover is the switch itself: route each command output (OUTENCn.VAL) to
the controller's output, refusing if that would step what the amplifier is
sent; hand back to the saved sources, back to back, then put the
controller's reset.

It reacts in milliseconds, not within a servo cycle: it stops a runaway, it
does not prevent one. Behind it: the CK3M's MaxDac clamp and the stage's
springs returning it to rest.
"""

from __future__ import annotations

import asyncio
import time
from collections.abc import Awaitable, Callable, Sequence
from dataclasses import dataclass, field
from typing import Any

from janus_motus.panda import (
    MAX_SWITCH_STEP,
    WATCH_S,
    Connection,
    put_mux,
    settle,
    source_value,
)
from janus_motus.rig import RigSpec


@dataclass(frozen=True)
class Channel:
    """
    One watched axis.
    """

    name: str
    position: str  # encoder field, counts
    output: str  # the controller's output field
    setpoint: str | None = None  # a field (None: no error check)
    nm_per_count: float = 0.256
    window: tuple[float, float] | None = None  # absolute counts allowed
    # Encoder counts per setpoint unit: 1 for a reference in counts (the NN,
    # the LQR), setpoint_pm / pm_per_count for a PID's (nm: 3.90625).
    setpoint_scale: float = 1.0


@dataclass(frozen=True)
class StatusCheck:
    """
    A field that must read one of 'ok' (e.g. INENC1.HEALTH: OK).
    """

    field: str
    ok: tuple[str, ...]


@dataclass(frozen=True)
class Growth:
    """
    A slowly growing oscillation: the peak |following error| per 'window_s'
    window, over the last 'windows' of them, never falling below 'slack' x
    the one before and ending 'ratio' x where it began, past 'floor_nm'.
    An error limit sees such a mode only once it is large (y's 122 Hz grew
    at +0.09/s for minutes under a 20 um limit, 2026-12-15).
    """

    window_s: float = 0.5
    windows: int = 12
    ratio: float = 1.6
    floor_nm: float = 200.0
    slack: float = 0.9


@dataclass
class GrowthTracker:
    rule: Growth
    peaks: list[float] = field(default_factory=lambda: [])
    window_start: float | None = None
    current: float = 0.0

    def update(self, t: float, error_nm: float) -> str | None:
        """Note |error| at t (s); why it is growing, once it is."""

        if self.window_start is None:
            self.window_start = t
        if t - self.window_start >= self.rule.window_s:
            self.peaks.append(self.current)
            self.current = 0.0
            self.window_start = t
            return self.verdict()
        self.current = max(self.current, abs(error_nm))
        return None

    def verdict(self) -> str | None:
        r = self.rule
        w = self.peaks[-r.windows :]
        if len(w) < r.windows or w[-1] < r.floor_nm or w[-1] < r.ratio * w[0]:
            return None
        if any(b < r.slack * a for a, b in zip(w, w[1:], strict=False)):
            return None
        return (
            f"following error growing: peak {w[0]:,.0f} -> {w[-1]:,.0f} nm over "
            f"{r.windows * r.window_s:g} s"
        )


@dataclass(frozen=True)
class Limits:
    max_error_nm: float | None = None
    max_output: float | None = None
    max_switch_step: float = MAX_SWITCH_STEP
    status: tuple[StatusCheck, ...] = ()
    status_every: int = 10  # polls between status reads
    growth: Growth | None = None


@dataclass
class Reading:
    channel: Channel
    position: float
    output: float
    setpoint: float | None
    # The setpoint read again just after the position: the reads are
    # separate round trips, milliseconds apart, so on a moving reference the
    # setpoint at the position's instant lies between the two. The error is
    # measured to the nearer end of that bracket (zero inside it). Comparing
    # one read against the other raw tripped NN runs at 2 mm/s on phantom
    # 27-84 um errors while the capture showed 1-8 um.
    setpoint_after: float | None = None

    @property
    def error_nm(self) -> float | None:
        if self.setpoint is None:
            return None
        k = self.channel.setpoint_scale
        if self.setpoint_after is None:
            return (self.setpoint * k - self.position) * self.channel.nm_per_count
        lo = min(self.setpoint, self.setpoint_after) * k
        hi = max(self.setpoint, self.setpoint_after) * k
        if lo <= self.position <= hi:
            return 0.0
        nearest = lo if self.position < lo else hi
        return (nearest - self.position) * self.channel.nm_per_count


def check(readings: Sequence[Reading], limits: Limits, first: bool) -> str | None:
    """
    Why these readings break the limits, or None. Per channel, in order:
    the handover step (first poll only), following error, output, window.
    """

    for r in readings:
        c = r.channel
        u = r.output
        if first and abs(u) > limits.max_switch_step:
            return (
                f"{c.output} {u:,.0f} just after release, a report step past "
                f"the {limits.max_switch_step:,.0f} count limit"
            )
        e = r.error_nm
        if e is not None and limits.max_error_nm is not None:
            if abs(e) > limits.max_error_nm:
                return (
                    f"following error {e:,.0f} nm past the "
                    f"{limits.max_error_nm:,.0f} nm limit"
                    + (f" ({c.name})" if len(readings) > 1 else "")
                )
        if limits.max_output is not None and abs(u) > limits.max_output:
            return f"{c.output} {u:,.0f} past the {limits.max_output:,.0f} limit"
        if c.window is not None:
            low, high = c.window
            if not low <= r.position <= high:
                return (
                    f"{c.name} at {r.position:,.0f} counts, outside its window "
                    f"{low:,.0f} to {high:,.0f}"
                )
    return None


def check_status(values: dict[str, str], limits: Limits) -> str | None:
    for s in limits.status:
        got = values.get(s.field)
        if got not in s.ok:
            return f"{s.field} reads {got!r}, not {' or '.join(s.ok)}"
    return None


@dataclass
class WatchRecord:
    """
    What the watchdog saw, and whether it tripped. as_dict keeps the LQR
    record's keys (polls, max_error, max_output, trip, tripped_at, armed).
    """

    polls: int = 0
    max_error: float = 0.0  # |following error| seen, nm, any channel
    max_output: float = 0.0  # |output| seen, counts, any channel
    trip: str | None = None
    tripped_at: float | None = None  # s from the watch's start
    armed: bool = True
    first_outputs: dict[str, float] = field(default_factory=lambda: {})
    per_axis: dict[str, dict[str, float]] = field(default_factory=lambda: {})
    # |following error| seen before the reference started (the loop holding
    # still after release): what the stage was doing before the run moved it.
    # Counted only while still_armed: closed runs disarm it over the first
    # part of the settle, where the loop pulls the stage in after release
    # (a low-integral loop's pull-in once read 281 nm against a 30 nm run,
    # 2026-12-16); ringing that persists still shows after it.
    reference_started: bool = False
    still_armed: bool = True
    still_max_error: float = 0.0
    growth: GrowthTracker | None = None
    task: Any = None
    stop: Any = None

    def as_dict(self) -> dict[str, Any]:
        out: dict[str, Any] = {
            "polls": self.polls,
            "max_error": round(self.max_error, 1),
            "max_output": round(self.max_output, 1),
            "trip": self.trip,
            "tripped_at": self.tripped_at,
            "armed": self.armed,
            "still_max_error": round(self.still_max_error, 1),
        }
        if len(self.per_axis) > 1:
            out["axes"] = {
                k: {m: round(v, 1) for m, v in d.items()}
                for k, d in self.per_axis.items()
            }
        return out

    def note(self, readings: Sequence[Reading]) -> None:
        self.polls += 1
        for r in readings:
            e = abs(r.error_nm or 0.0)
            u = abs(r.output)
            self.max_error = max(self.max_error, e)
            self.max_output = max(self.max_output, u)
            if self.still_armed and not self.reference_started:
                self.still_max_error = max(self.still_max_error, e)
            d = self.per_axis.setdefault(
                r.channel.name, {"max_error": 0.0, "max_output": 0.0}
            )
            d["max_error"] = max(d["max_error"], e)
            d["max_output"] = max(d["max_output"], u)


class Guard:
    """
    Polls the channels until stopped or tripped. start() runs it as a task.
    """

    def __init__(
        self,
        panda: Connection,
        channels: Sequence[Channel],
        limits: Limits,
        on_trip: Callable[[str], Awaitable[None]],
        record: WatchRecord | None = None,
        on_first: Callable[[list[Reading]], None] | None = None,
    ):
        if not channels:
            raise ValueError("a guard needs at least one channel to watch")
        self.panda = panda
        self.channels = list(channels)
        self.limits = limits
        self.on_trip = on_trip
        self.record = record if record is not None else WatchRecord()
        self.on_first = on_first

    async def read(self) -> list[Reading]:
        out: list[Reading] = []
        for c in self.channels:
            if c.setpoint is None:
                position = float(await self.panda.get(c.position))
                output = float(await self.panda.get(c.output))
                out.append(Reading(c, position, output, None))
                continue
            # Setpoint, position, setpoint: the position's instant bracketed.
            before = float(await self.panda.get(c.setpoint))
            position = float(await self.panda.get(c.position))
            after = float(await self.panda.get(c.setpoint))
            output = float(await self.panda.get(c.output))
            out.append(Reading(c, position, output, before, after))
        return out

    async def read_status(self) -> dict[str, str]:
        return {s.field: await self.panda.get(s.field) for s in self.limits.status}

    def start(self, t0: float | None = None) -> asyncio.Future[None]:
        self.record.stop = asyncio.Event()
        self.record.task = asyncio.ensure_future(self.run(t0))
        return self.record.task

    async def stop(self) -> None:
        rec = self.record
        if rec.task is None:
            return
        rec.stop.set()
        await settle(rec.task)
        rec.task = None

    async def run(self, t0: float | None = None) -> None:
        """
        Watch until stopped or tripped. A watchdog that fails (a read the
        server refuses, a value that is not a number) trips too: the
        controller must never keep the stage with nothing watching it.
        """

        rec = self.record
        if rec.stop is None:
            rec.stop = asyncio.Event()
        t0 = t0 if t0 is not None else time.monotonic()
        try:
            await self._watch(t0)
        except asyncio.CancelledError:
            raise
        except Exception as exc:  # noqa: BLE001 - any failure hands back
            if rec.stop.is_set():
                return
            why = f"the watchdog failed: {type(exc).__name__}: {exc}"
            if rec.trip is None:
                rec.trip = why
                rec.tripped_at = round(time.monotonic() - t0, 4)
            await self.on_trip(f"watchdog: {why}")  # armed or not
            raise

    async def _watch(self, t0: float) -> None:
        rec = self.record
        while not rec.stop.is_set():
            readings = await self.read()
            first = rec.polls == 0
            rec.note(readings)
            if first:
                rec.first_outputs = {r.channel.name: r.output for r in readings}
                if self.on_first is not None:
                    self.on_first(readings)

            trip = check(readings, self.limits, first)
            if trip is None and self.limits.growth is not None:
                if rec.growth is None:
                    rec.growth = GrowthTracker(self.limits.growth)
                worst = max(abs(r.error_nm or 0.0) for r in readings)
                trip = rec.growth.update(time.monotonic() - t0, worst)
            if (
                trip is None
                and self.limits.status
                and (first or rec.polls % self.limits.status_every == 0)
            ):
                trip = check_status(await self.read_status(), self.limits)

            if trip is not None and rec.trip is None and not rec.stop.is_set():
                rec.trip = trip
                rec.tripped_at = round(time.monotonic() - t0, 4)
                if rec.armed:
                    await self.on_trip(f"watchdog: {trip}")
                    return

            try:
                await asyncio.wait_for(rec.stop.wait(), timeout=WATCH_S)
            except TimeoutError:
                pass


@dataclass
class Route:
    """
    One command output handed to a controller: report (e.g. OUTENC1.VAL)
    takes 'output' (e.g. NN1.OUT0); 'saved' is what it carried before.
    """

    report: str
    output: str
    saved: str = ""


@dataclass
class Handover:
    """
    Switching command outputs to a controller and back.

    reset: the puts that stop the controller after the hand-back (e.g.
    NN1.ENABLE ZERO, NN1.INIT ONE), in order.
    """

    routes: list[Route]
    reset: list[tuple[str, str]] = field(default_factory=lambda: [])
    max_switch_step: float = MAX_SWITCH_STEP
    engaged: bool = False
    handed_back: str | None = None
    handed_back_at: float | None = None  # time.monotonic()

    async def save(self, panda: Connection) -> None:
        """
        Read each report's current source. Refused if a report already reads
        from its controller's block: hand-back would then restore it.
        """

        for r in self.routes:
            r.saved = await panda.get(r.report)
            if _block(r.saved) == _block(r.output):
                raise ValueError(
                    f"{r.report} already reads from {r.saved}; refusing to run "
                    "rather than restore the controller as its source after"
                )

    async def check_step(self, panda: Connection) -> None:
        for r in self.routes:
            reported = await source_value(panda, r.saved)
            u = float(await panda.get(r.output))
            if abs(u - reported) > self.max_switch_step:
                raise ValueError(
                    f"{r.output} reads {u:,.0f}, so switching it into {r.report} "
                    f"would step it from {reported:,.0f} by {abs(u - reported):,.0f} "
                    f"counts, past the {self.max_switch_step:,.0f} limit"
                )

    async def engage(self, panda: Connection) -> None:
        """
        save, check_step, then route every report. All or nothing: a failed
        put hands back what was already switched.
        """

        if not all(r.saved for r in self.routes):
            await self.save(panda)
        await self.check_step(panda)
        self.engaged = True
        try:
            for r in self.routes:
                await put_mux(panda, r.report, r.output)
        except BaseException:
            await self.hand_back(panda, "engage failed")
            raise

    async def hand_back(self, panda: Connection, why: str) -> None:
        """
        Every report back to its saved source, back to back, then the reset
        puts. Safe to call more than once; the first reason and time are kept.
        """

        if not self.engaged:
            return
        for r in self.routes:
            await panda.put(r.report, r.saved)
        back = time.monotonic()
        for f, v in self.reset:
            await panda.put(f, v)
        if self.handed_back is None:
            self.handed_back = why
            self.handed_back_at = back


def _block(source: str) -> str:
    return source.split(".", 1)[0].rstrip("0123456789")


def health_checks(
    rig: RigSpec, axes: Sequence[str] | None = None
) -> tuple[StatusCheck, ...]:
    """
    Every (or each named) axis's encoder must stay healthy: a dropped
    encoder freezes its position, and its OUTENC stops answering the CK3M.
    """

    names = set(axes) if axes is not None else {a.name for a in rig.axes}
    return tuple(
        StatusCheck(a.encoder.split(".", 1)[0] + ".HEALTH", ("OK",))
        for a in rig.axes
        if a.name in names
    )


def rest_window(rig: RigSpec, axis: str, rest_counts: float) -> tuple[float, float]:
    """
    The absolute window, in ENCODER counts, an axis may move in under closed
    loop: the rig's allowed displacement (usable fraction of the stops, less
    the margin, in um) around the measured rest. (Not um_per_count: that is
    um per amplifier COMMAND count, the stage's static gain.)
    """

    rig.axis(axis)  # a KeyError for an unknown axis
    counts_per_um = 1e6 / rig.pm_per_count
    low, high = rig.allowed_um(axis)
    return (rest_counts + low * counts_per_um, rest_counts + high * counts_per_um)
