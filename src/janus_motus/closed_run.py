"""
One guarded closed-loop run, the same for every controller (loops.Loop).

In order:
  1. The loop held (in reset); the clock ticking at the loop's rate as a
     one-cycle pulse, the PGENs stepped by it.
  2. The rest measured (encoder means); the reference tables built around
     it (rest + motion, in the loop's units) and the moves checked against
     the stage's allowed window; each PGEN primed to its first value, so
     the reference starts where the stage is.
  3. The loop wired (its inputs, rest, gains) and, where it can, tracking
     while still not driving.
  4. Its command outputs checked or switched to it (Handover: refused if
     that steps what the amplifier is sent); the watchdog started (window
     around the rest and the moves, following error against the reference,
     output, encoder HEALTH, the loop's status); the loop released.
  5. A short hold, the tables (the capture framed by them, one sample per
     tick), a short hold.
  6. Hand back: outputs to their saved sources, then the loop's reset. A
     trip does the same and kills the CK3M's motors; a failure while
     engaged kills them too; Ctrl-C hands back.

The per-axis statistics: following error RMS and the |error| percentile
sweep (p50, p95, p99, worst), and the output's range.
"""

from __future__ import annotations

import asyncio
import json
import sys
import time
from collections.abc import Callable, Sequence
from dataclasses import dataclass
from pathlib import Path
from typing import Any

import numpy as np

from janus_motus.ck3m_motors import trip_actions
from janus_motus.config import new_run_dir
from janus_motus.guard import (
    Channel,
    Growth,
    Guard,
    Handover,
    Limits,
    WatchRecord,
    health_checks,
    rest_window,
)
from janus_motus.loops import Loop
from janus_motus.nn_shadow import load_columns, measure_rest, prime_pgen
from janus_motus.panda import Connection, Steps, configure_clock, drive_pgens, put_mux
from janus_motus.rig import RigSpec

# Seconds the loop holds the stage at rest after release, before the tables.
SETTLE_S = 0.3
STILL_PART = 0.5  # the settle's last part, where the still error counts
# After the tables: a hold before the hand-back.
AFTER_S = 0.2
PERCENTILES = (50.0, 95.0, 99.0)


@dataclass(frozen=True)
class GuardSettings:
    max_error_um: float = 5.0
    max_output: float = 200.0  # DAC counts
    window_margin_um: float = 20.0  # past the moves, either way
    armed: bool = True
    # Trip on a slowly growing following error (guard.Growth); None: off.
    growth: Growth | None = Growth()


@dataclass
class ClosedResult:
    record: Path
    loop: str  # the controller block
    kind: str  # nn | servo
    rest: list[int]
    watch: WatchRecord
    handed_back: str | None
    tripped: bool
    killed: str | None
    stats: dict[str, dict[str, float]]
    counts_per_unit: float

    @property
    def h5(self) -> Path:
        return self.record / "nn_run.h5"

    def lines(self) -> list[str]:
        out: list[str] = []
        if self.tripped:
            out.append(f"TRIPPED: {self.watch.trip} (at {self.watch.tripped_at} s)")
        if self.killed:
            out.append(f"CK3M motors killed: {self.killed}")
        out.append(f"Handed back: {self.handed_back}")
        for axis, s in self.stats.items():
            out.append(
                f"{axis}: following error RMS {s['rms_error_nm']:,.1f} nm, "
                f"p50 {s['p50_error_nm']:,.1f}, p95 {s['p95_error_nm']:,.1f}, "
                f"p99 {s['p99_error_nm']:,.1f}, max {s['max_error_nm']:,.1f} nm; "
                f"output {s['min_output']:,.0f} to {s['max_output']:,.0f} counts"
            )
        out.append(f"Watchdog: {self.watch.polls} polls")
        return out


def counts_per_um(rig: RigSpec) -> float:
    return 1e6 / rig.pm_per_count


def window_counts(
    rig: RigSpec,
    axis: str,
    rest: float,
    span_um: tuple[float, float],
    margin_um: float,
) -> tuple[float, float]:
    """
    The watchdog's window: the reference's span (um from rest) plus the
    margin, inside the stage's allowed window around the rest; encoder counts.
    """

    k = counts_per_um(rig)
    low = rest + (min(span_um[0], 0.0) - margin_um) * k
    high = rest + (max(span_um[1], 0.0) + margin_um) * k
    allowed = rest_window(rig, axis, rest)
    return max(low, allowed[0]), min(high, allowed[1])


def move_problems(
    rig: RigSpec, axes: Sequence[str], motion_um: np.ndarray
) -> list[str]:
    """
    Why the motion cannot run: an axis asked past the stage's allowed travel.
    """

    problems: list[str] = []
    for i, axis in enumerate(axes):
        lo, hi = float(motion_um[:, i].min()), float(motion_um[:, i].max())
        low, high = rig.allowed_um(axis)
        if lo < low or hi > high:
            problems.append(
                f"{axis}: moves span {lo:g} to {hi:g} um, past the allowed "
                f"{low:g} to {high:g} um"
            )
    return problems


def error_stats(error_nm: np.ndarray, output: np.ndarray) -> dict[str, float]:
    """
    One axis: RMS, the |error| percentile sweep and worst case (nm), and the
    output's range.
    """

    e = np.abs(error_nm)
    out = {"rms_error_nm": float(np.sqrt(np.mean(error_nm**2)))}
    for p in PERCENTILES:
        out[f"p{p:g}_error_nm"] = float(np.percentile(e, p))
    out["max_error_nm"] = float(e.max())
    out["min_output"] = float(output.min())
    out["max_output"] = float(output.max())
    return out


def following_stats(
    h5: Path,
    rig: RigSpec,
    loop: Loop,
    pgens: Sequence[str],
    counts_per_unit: float,
    samples: slice | np.ndarray | None = None,
) -> dict[str, dict[str, float]]:
    """
    Per axis, over 'samples' (default all): the reference (in counts) less
    the position, as the loop ticked on them (the reference sample s
    is ticked with the position at s).
    """

    axes = loop.axes
    pos = load_columns(h5, [rig.axis(a).encoder for a in axes]).astype(np.float64)
    ref = load_columns(h5, [f"{p}.OUT" for p in pgens]).astype(np.float64)
    out = load_columns(h5, loop.outputs())
    sl: slice | np.ndarray = slice(None) if samples is None else samples
    if isinstance(sl, np.ndarray):
        # The capture can end a sample short of the table.
        sl = sl[sl < len(pos)]
    stats: dict[str, dict[str, float]] = {}
    for i, axis in enumerate(axes):
        err = (ref[sl, i] * counts_per_unit - pos[sl, i]) * rig.nm_per_count
        if err.size:
            stats[axis] = error_stats(err, out[sl, i].astype(np.float64))
    return stats


def path_score(
    h5: Path,
    rig: RigSpec,
    loop: Loop,
    counts_per_unit: float,
    path_slice: slice,
) -> dict[str, float]:
    """
    Over a path's samples, the error norm across the loop's axes: RMS, the
    percentile sweep and worst (nm); and the largest |output|. Capture sample
    s holds the reference ticked on at s, table row s - 1, so the
    path's rows a..b are samples a + 1 .. b + 1.
    """

    axes = loop.axes
    pgens = list(drive_pgens(rig, axes).values())
    pos = load_columns(h5, [rig.axis(a).encoder for a in axes]).astype(np.float64)
    ref = load_columns(h5, [f"{p}.OUT" for p in pgens]).astype(np.float64)
    out = load_columns(h5, loop.outputs())
    sl = slice(path_slice.start + 1, path_slice.stop + 1)
    diff = (ref[sl] * counts_per_unit - pos[sl]) * rig.nm_per_count
    err: np.ndarray = np.sqrt((diff**2).sum(axis=1))
    nan = float("nan")
    if err.size == 0:
        keys = ["rms_nm", *[f"p{p:g}_nm" for p in PERCENTILES], "max_nm", "max_output"]
        return dict.fromkeys(keys, nan)
    score = {"rms_nm": float(np.sqrt(np.mean(err**2)))}
    for p in PERCENTILES:
        score[f"p{p:g}_nm"] = float(np.percentile(err, p))
    score["max_nm"] = float(err.max())
    score["max_output"] = float(np.abs(out[sl]).max())
    return score


async def run_closed(
    panda: Connection,
    rig: RigSpec,
    loop: Loop,
    motion_um: np.ndarray,
    record_root: Path,
    rate_hz: float,
    guard_settings: GuardSettings,
    echo: Callable[[str], None] = print,
    kill: Callable[[str], Any] | None = None,
    extra: dict[str, Any] | None = None,
) -> ClosedResult:
    """
    The guarded run (module docstring) of 'motion_um' [N, len(loop.axes)],
    um from rest, one row per tick, under 'loop'. Writes record_root/<stamp>
    with nn_run.h5 and result.json.
    """

    axes = loop.axes
    motion_um = np.asarray(motion_um, np.float64)
    if motion_um.ndim != 2 or motion_um.shape[1] != len(axes):
        raise ValueError(
            f"{loop.block} drives {', '.join(axes)}: the motion must be "
            f"[N, {len(axes)}], not {motion_um.shape}"
        )
    problems = move_problems(rig, axes, motion_um)
    if problems:
        raise ValueError("; ".join(problems))
    spans = {
        a: (float(motion_um[:, i].min()), float(motion_um[:, i].max()))
        for i, a in enumerate(axes)
    }
    pgens = list(drive_pgens(rig, axes).values())
    encoders = [rig.axis(x).encoder for x in axes]
    k = loop.counts_per_unit

    record = new_run_dir(record_root)
    h5 = record / "nn_run.h5"
    before = {f: await panda.get(f) for f in loop.touched()}
    handover = Handover(routes=loop.routes(), reset=loop.reset)
    await handover.save(panda)  # refuses if an output already reads the loop
    await loop.check_routes(panda)

    killed: list[str] = []

    async def _kill(why: str) -> None:
        if kill is not None and not killed:
            killed.append(why)
            await kill(why)

    async def _hand_back(why: str) -> None:
        await handover.hand_back(panda, why)

    _trip = trip_actions(_kill, _hand_back)  # each runs even if one fails

    watch = WatchRecord(armed=guard_settings.armed)
    guard: Guard | None = None
    clock = rig.clock_block
    rest: list[int] = []
    released = False
    try:
        await loop.hold(panda)
        for p in pgens:
            await panda.put(f"{p}.ENABLE", "ZERO")
            await panda.put(f"{p}.TRIG", f"{clock}.OUT")
        await configure_clock(panda, clock, rate_hz, tick=True)
        await panda.put(f"{clock}.ENABLE", "ONE")

        rest = await measure_rest(panda, encoders)
        echo(f"Rest (encoder mean): {rest} counts")
        played = [loop.table(rest[i], motion_um[:, i]) for i in range(len(axes))]
        for i, p in enumerate(pgens):
            await prime_pgen(panda, p, played[i][0])

        await loop.wire(panda, encoders, pgens, rest, clock)
        for i, p in enumerate(pgens):
            await panda.put(f"{p}.TABLE", [str(v) for v in played[i]])
            await panda.put(f"{p}.REPEATS", "1")
            if i:
                await put_mux(panda, f"{p}.ENABLE", f"{pgens[0]}.ACTIVE")

        for enc in encoders:
            await panda.put(f"{enc}.CAPTURE", "Value")
        for p in pgens:
            await panda.put(f"{p}.OUT.CAPTURE", "Value")
        for out in loop.outputs():
            await panda.put(f"{out}.CAPTURE", "Value")
        await panda.put("PCAP.TS_START.CAPTURE", "Value")
        await put_mux(panda, "PCAP.ENABLE", f"{pgens[0]}.ACTIVE")
        await panda.put("PCAP.GATE", "ONE")
        await panda.put("PCAP.TRIG", f"{clock}.OUT")
        await panda.put("PCAP.TRIG_EDGE", "Rising")

        await loop.track(panda)
        await asyncio.sleep(0.05)

        channels = [
            Channel(
                name=axes[i],
                position=encoders[i],
                output=loop.outputs()[i],
                setpoint=f"{pgens[i]}.OUT",
                nm_per_count=rig.nm_per_count,
                window=window_counts(
                    rig,
                    axes[i],
                    rest[i],
                    spans[axes[i]],
                    guard_settings.window_margin_um,
                ),
                setpoint_scale=k,
            )
            for i in range(len(axes))
        ]
        limits = Limits(
            max_error_nm=guard_settings.max_error_um * 1000.0,
            max_output=guard_settings.max_output,
            status=(*health_checks(rig, axes), *loop.status()),
            growth=guard_settings.growth,
        )
        guard = Guard(panda, channels, limits, _trip, watch)

        await handover.engage(panda)
        routes = ", ".join(r.report for r in handover.routes) or "its own output"
        echo(f"Engaged: {routes} <- {loop.block}")
        watch.still_armed = False  # the release's pull-in is not ringing
        guard.start()
        await loop.release(panda)
        released = True
        echo(f"{loop.block} driving; holding {SETTLE_S:g} s, then the reference plays.")
        await asyncio.sleep(SETTLE_S * (1.0 - STILL_PART))
        watch.still_armed = True
        await asyncio.sleep(SETTLE_S * STILL_PART)

        async def _start() -> None:
            watch.reference_started = True
            await panda.put(f"{pgens[0]}.ENABLE", "ONE")

        if watch.trip is None:
            await panda.capture(str(h5), _start)
            await asyncio.sleep(AFTER_S)
    except BaseException as exc:
        if (handover.engaged or released) and isinstance(exc, Exception):
            await Steps().run(_kill(f"run failed: {type(exc).__name__}: {exc}"))
        raise
    finally:
        steps = Steps()
        if guard is not None:
            await steps.run(guard.stop())
        await steps.run(handover.hand_back(panda, watch.trip or "end of run"))
        for f, v in loop.reset:  # whether or not it was engaged
            await steps.put(panda, f, v)
        for p in pgens:
            await steps.put(panda, f"{p}.ENABLE", "ZERO")
            await steps.put(panda, f"{p}.OUT.CAPTURE", "No")
        for out in loop.outputs():
            await steps.put(panda, f"{out}.CAPTURE", "No")
        resets = {f for f, _ in loop.reset}
        for f, v in before.items():
            if f not in resets:
                await steps.put(panda, f, v)
        await steps.put(panda, f"{clock}.ENABLE", "ZERO")
        await steps.run(panda.disarm())
        if sys.exc_info()[1] is None:
            steps.raise_first()

    stats = following_stats(h5, rig, loop, pgens, k) if h5.exists() else {}
    result = ClosedResult(
        record=record,
        loop=loop.block,
        kind=loop.kind,
        rest=rest,
        watch=watch,
        handed_back=handover.handed_back,
        tripped=watch.trip is not None,
        killed=killed[0] if killed else None,
        stats=stats,
        counts_per_unit=k,
    )
    (record / "result.json").write_text(
        json.dumps(
            {
                "loop": loop.block,
                "kind": loop.kind,
                "axes": axes,
                "counts_per_unit": k,
                "rest_counts": rest,
                "handed_back": result.handed_back,
                "killed": result.killed,
                "watch": watch.as_dict(),
                "stats": stats,
                **(extra or {}),
                "finished": time.strftime("%Y-%m-%dT%H:%M:%S"),
            },
            indent=2,
            default=str,
        )
    )
    return result
