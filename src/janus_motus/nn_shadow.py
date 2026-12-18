"""
The NN on the board in shadow, checked bit for bit against nn_model.

The NN block runs on known inputs while every amplifier output stays where
it is: POS0-2 from PGEN1-3 (tables of encoder counts), REF0-2 at ZERO, HELD
at ZERO, REST0-2 test values, TICK a one-cycle pulse at the NN's rate,
ENABLE on PGEN1.ACTIVE. Until the tables start the PGENs sit at their zeroed
0, so the block tracks a known input and holds; it enables on the edge the
tables start. PCAP records NN.OUT0-2 and the PGEN outputs once per tick.

The capture is then replayed through NnBlock. The only unknowns are fixed
offsets of a few ticks (does a tick see this step's PGEN value or the last;
which capture sample follows which tick), so each is tried and the run
passes only if, at one of them, every tick's DAC word matches.

mode "live" puts the real stage on the inputs, still driving nothing:
POS0-2 from the axes' encoders, REST0-2 their measured mean, REF0-2 from
PGEN1-3 (that rest plus the tables' motion, primed to the rest before the
start so the reference does not jump). PCAP records the encoders too, and
the replay is fed the captured POS and REF: on the exact run a sample's
inputs are the ones the NN ticked on, its output showing one sample later.
An encoder that updates between PCAP's read and the NN's (a few cycles
apart) gives the NN a reading PCAP never saw; its velocity and memory carry
that for a few ticks. On the rig this beats at one tick in 1,023, on y. So
the live check explains each difference as such a slip: one reading on one
axis, changed by at most MAX_SLIP counts, after which the replay matches
the board for SLIP_CONFIRM ticks. It passes when every difference after the
first START_TICKS (the NN's history before the capture is unknown) is
explained, and the slips are rare.
"""

from __future__ import annotations

import asyncio
import copy
import dataclasses
import json
import math
import sys
from collections.abc import Callable, Sequence
from dataclasses import dataclass
from pathlib import Path
from typing import Any

import h5py
import numpy as np

from janus_motus.config import new_run_dir
from janus_motus.nn_model import NnBlock, NnConstants
from janus_motus.panda import (
    Connection,
    Steps,
    configure_clock,
    drive_pgens,
    put_mux,
    source_value,
    zero_pgen,
)
from janus_motus.rig import RigSpec

ROOT = Path(__file__).resolve().parents[2]
CONTROLLERS = ROOT / "nn" / "controllers"
NN_FIELDS = ("INIT", "TICK", "ENABLE")
# Ticks the block tracks the zeroed PGENs before the tables start.
TRACK_S = 0.05
# Offsets tried: PGEN value seen a tick late (0/1), capture sample lag.
INPUT_LAGS = (0, 1)
OUTPUT_LAGS = (0, 1, 2, 3)
# Rest ticks after the designed ones, so the capture (framed by PGEN1.ACTIVE)
# still holds every designed tick at the largest offsets.
PAD_TICKS = 8
# Live: encoder reads averaged for the rest, and the sample lags tried
# (output sample s against the inputs captured at s - lag).
REST_READS = 20
LIVE_LAGS = (0, 1, 2, 3)
START_TICKS = 4
MAX_SLIP = 25
# A slip found further back than the tick before (through an input history)
# moved its own tick's command by under a count, so it is small.
MAX_LATE_SLIP = 3
SLIP_CONFIRM = 12
MODES = ("exact", "live")


@dataclass(frozen=True)
class NnShadowConfig:
    name: str
    rig: RigSpec
    controller: str
    out_dir: Path
    block: str = "NN1"
    rate_hz: float = 10_000.0
    duration_s: float = 2.0
    # Encoder counts; positions are these plus the tables' motion.
    rest_counts: tuple[int, ...] = (1500, -2500, 800)
    # Per axis, counts: a sine's amplitude and frequency, and a step.
    amplitude: tuple[int, ...] = (400, 300, 200)
    frequency_hz: tuple[float, ...] = (3.0, 5.0, 7.0)
    step: tuple[int, ...] = (150, -120, 90)
    # "exact": POS from the tables, bit for bit. "live": POS from the
    # encoders, REF from the tables around the measured rest.
    mode: str = "exact"
    # Live: the most input-read slips per 1,000 ticks that still passes.
    max_slips_per_1000: float = 5.0

    def __post_init__(self) -> None:
        if self.mode not in MODES:
            raise ValueError(f"mode must be one of {MODES}, not {self.mode!r}")

    @classmethod
    def from_json(cls, path: str | Path) -> NnShadowConfig:
        path = Path(path)
        raw: dict[str, Any] = json.loads(path.read_text())

        def rel(p: str) -> Path:
            q = Path(p)
            return q if q.is_absolute() else path.parent / q

        known = {f for f in cls.__dataclass_fields__}  # noqa: C416
        unknown = sorted(set(raw) - known)
        if unknown:
            raise ValueError(f"{path}: unknown fields {unknown}")
        rig = RigSpec.from_toml(rel(raw["rig"]))
        kwargs: dict[str, Any] = {}
        for key, value in raw.items():
            if key not in ("rig", "out_dir"):
                kwargs[key] = tuple(value) if isinstance(value, list) else value  # pyright: ignore[reportUnknownArgumentType]
        return cls(rig=rig, out_dir=rel(raw.get("out_dir", "runs")), **kwargs)

    @property
    def controller_dir(self) -> Path:
        return CONTROLLERS / self.controller

    def record_dir(self) -> Path:
        return self.out_dir / self.name

    def ticks(self) -> int:
        return round(self.duration_s * self.rate_hz)


def tables(
    cfg: NnShadowConfig, n_axes: int, rest: Sequence[int] | None = None
) -> list[list[int]]:
    """
    Per axis, the counts the PGENs play each tick (positions when exact, the
    reference when live): the rest ('rest', else the config's), plus a sine,
    plus a step halfway, ending at rest.
    """

    rest = cfg.rest_counts if rest is None else rest
    n = cfg.ticks()
    t = np.arange(n + PAD_TICKS) / cfg.rate_hz
    out: list[list[int]] = []
    for a in range(n_axes):
        motion = cfg.amplitude[a] * np.sin(2 * math.pi * cfg.frequency_hz[a] * t)
        motion = motion + np.where(t >= cfg.duration_s / 2, cfg.step[a], 0)
        motion[n - 1 :] = 0  # end at rest, and stay there through the pad
        out.append([int(rest[a] + round(m)) for m in motion])
    return out


@dataclass(frozen=True)
class ShadowCheck:
    ticks: int
    matched: int
    input_lag: int | None
    output_lag: int | None
    first_mismatch: str | None
    not_captured: int = 0  # designed ticks past the capture's end

    @property
    def exact(self) -> bool:
        return (
            self.first_mismatch is None
            and self.matched == self.ticks
            and self.not_captured == 0
        )

    def lines(self) -> list[str]:
        if self.exact:
            return [
                f"Bit-exact: all {self.ticks} ticks' DAC words match nn_model "
                f"(input lag {self.input_lag}, output lag {self.output_lag})."
            ]
        lines = [
            f"NOT exact: {self.matched} of {self.ticks} ticks matched at the best "
            f"offsets (input lag {self.input_lag}, output lag {self.output_lag})."
        ]
        if self.first_mismatch is not None:
            lines.append(f"First mismatch: {self.first_mismatch}")
        if self.not_captured:
            lines.append(
                f"{self.not_captured} ticks were past the capture's end (not a "
                "mismatch: the capture was short)"
            )
        return lines


def replay(
    k: NnConstants, rest: Sequence[int], positions: np.ndarray, input_lag: int
) -> np.ndarray:
    """
    The DAC words [N, A] the block gives after each tick, fed 'positions'
    [N, A] (counts) 'input_lag' ticks late, the zeroed PGENs before them.
    """

    a = k.n_axes
    block = NnBlock(k, np.asarray(rest, np.int64))
    zero = np.zeros(a, np.int64)
    block.tick(zero, zero, enable=False, held=zero)  # tracking the zeroed PGENs
    out = np.zeros_like(positions)
    for n in range(len(positions)):
        src = n - input_lag
        pos = positions[src] if src >= 0 else zero
        out[n] = block.tick(pos, zero, enable=True, held=zero)
    return out


def check(
    k: NnConstants,
    rest: Sequence[int],
    positions: np.ndarray,
    captured: np.ndarray,
    ticks: int | None = None,
) -> ShadowCheck:
    """
    The capture's NN outputs [M, A] against the replay of 'positions' [N, A]
    over the first 'ticks' (default all), at the offsets that match best. A
    tick past the capture's end is counted as not captured, not a mismatch.
    """

    n = len(positions) if ticks is None else ticks
    best: tuple[int, int, int, str | None, int] = (-1, 0, 0, "nothing compared", n)
    for il in INPUT_LAGS:
        want = replay(k, rest, positions, il)[:n]
        for ol in OUTPUT_LAGS:
            got = captured[ol : ol + n]
            m = min(len(got), n)
            if m == 0:
                continue
            same = np.all(got[:m] == want[:m], axis=1)
            matched = int(same.sum())
            first = None
            if not same.all():
                i = int(np.argmin(same))
                first = (
                    f"tick {i}: board {got[i].tolist()}, nn_model {want[i].tolist()}"
                )
            if matched > best[0]:
                best = (matched, il, ol, first, n - m)
    matched, il, ol, first, short = best
    return ShadowCheck(n, matched, il, ol, first, short)


@dataclass(frozen=True)
class Slip:
    tick: int
    axis: int
    captured: int  # the reading PCAP recorded
    seen: int  # the reading that makes the replay match the board


@dataclass(frozen=True)
class LiveCheck:
    ticks: int
    exact_ticks: int
    max_diff: int
    rms_diff: float
    lag: int
    slips: tuple[Slip, ...]
    unexplained: tuple[int, ...]  # ticks after the start no slip explains
    max_slips_per_1000: float

    @property
    def slip_rate(self) -> float:
        return 1000.0 * len(self.slips) / max(self.ticks, 1)

    @property
    def passed(self) -> bool:
        return not self.unexplained and self.slip_rate <= self.max_slips_per_1000

    @property
    def exact(self) -> bool:  # the command's pass/fail
        return self.passed

    def slip_period(self) -> int | None:
        """The commonest gap between slips, if they repeat."""

        if len(self.slips) < 3:
            return None
        gaps = np.diff([sl.tick for sl in self.slips])
        values, counts = np.unique(gaps, return_counts=True)
        return int(values[int(np.argmax(counts))])

    def lines(self) -> list[str]:
        verdict = "PASS" if self.passed else "FAIL"
        lines = [
            f"Live {verdict}: {self.exact_ticks} of {self.ticks} ticks exact as "
            f"captured (largest DAC difference {self.max_diff}, RMS "
            f"{self.rms_diff:.3f}, sample lag {self.lag})."
        ]
        if self.slips:
            axes = sorted({sl.axis for sl in self.slips})
            period = self.slip_period()
            lines.append(
                f"Every other difference is explained by {len(self.slips)} encoder "
                f"reads the NN saw differently from PCAP (axis "
                f"{', '.join(map(str, axes))}; {self.slip_rate:.2f} per 1000 ticks, "
                f"limit {self.max_slips_per_1000:g}"
                + (f"; every {period} ticks" if period else "")
                + ")."
            )
        if self.unexplained:
            lines.append(
                f"{len(self.unexplained)} ticks NOT explained by a read slip, "
                f"first at {list(self.unexplained[:5])}: the NN and nn_model differ"
            )
        return lines


def replay_inputs(
    k: NnConstants, rest: Sequence[int], positions: np.ndarray, references: np.ndarray
) -> np.ndarray:
    """
    The DAC words [N, A] after each enabled tick fed positions[n] and
    references[n] (counts), having tracked the first of them disabled.
    """

    block = NnBlock(k, np.asarray(rest, np.int64))
    zero = np.zeros(k.n_axes, np.int64)
    block.tick(positions[0], references[0], enable=False, held=zero)
    out = np.zeros_like(positions)
    for n in range(len(positions)):
        out[n] = block.tick(positions[n], references[n], enable=True, held=zero)
    return out


def explain_slips(
    k: NnConstants,
    rest: Sequence[int],
    positions: np.ndarray,
    references: np.ndarray,
    board: np.ndarray,
) -> tuple[list[Slip], list[int]]:
    """
    Replay tick by tick against the board's outputs [N, A] (already aligned:
    board[n] follows the tick on inputs[n]). At a mismatch, look for one
    reading, at this tick or the one before (or, within MAX_LATE_SLIP, up to
    the history span before), on one axis, within MAX_SLIP counts, that
    makes the board match through SLIP_CONFIRM ticks, and carry on with it.
    Returns the slips and the ticks after START_TICKS none explains.

    With an input history the board's lines hold readings from before the
    capture, so the first START_TICKS + span ticks are not judged, and a
    slip may first show up to span ticks later, when the history reads it
    again (its own tick's command having moved by less than a count).
    """

    n = min(len(positions), len(board))
    start_ticks = START_TICKS + k.hist_span
    confirm = SLIP_CONFIRM
    lookback = 1 + k.hist_span
    p = positions[:n].copy()
    zero = np.zeros(k.n_axes, np.int64)
    block = NnBlock(k, np.asarray(rest, np.int64))
    block.tick(p[0], references[0], enable=False, held=zero)
    before: dict[int, NnBlock] = {0: copy.deepcopy(block)}  # state before tick n

    def matches(start: int, q: np.ndarray, end: int) -> bool:
        b = copy.deepcopy(before[start])
        for u in range(start, end):
            if not np.array_equal(b.tick(q[u], references[u], True, zero), board[u]):
                return False
        return True

    slips: list[Slip] = []
    unexplained: list[int] = []
    t = 0
    while t < n:
        b = copy.deepcopy(before[t])
        if np.array_equal(b.tick(p[t], references[t], True, zero), board[t]):
            before[t + 1] = b
            before.pop(t - lookback - 1, None)  # keep the last few only
            t += 1
            continue
        found: tuple[int, int, int] | None = None
        if t >= start_ticks:
            # Smallest slips first, nearest first; each must make the board
            # match from its tick through the confirmation after this one.
            end = min(t + confirm, n)
            earliest = max(t - lookback, start_ticks)
            for size in range(1, MAX_SLIP + 1):
                last = t - 1 if size > MAX_LATE_SLIP else earliest
                for at in range(t, max(last, earliest) - 1, -1):
                    for delta in (size, -size):
                        for axis in range(k.n_axes):
                            p[at, axis] += delta
                            hit = matches(at, p, end)
                            p[at, axis] -= delta
                            if hit:
                                found = (at, axis, delta)
                                break
                        if found:
                            break
                    if found:
                        break
                if found:
                    break
        if found is None:
            if t >= start_ticks:
                unexplained.append(t)
            before[t + 1] = b
            t += 1
            continue
        at, axis, delta = found
        slips.append(Slip(at, axis, int(positions[at, axis]), int(p[at, axis] + delta)))
        p[at, axis] += delta
        t = at
    return slips, unexplained


def check_live(
    k: NnConstants,
    rest: Sequence[int],
    positions: np.ndarray,
    references: np.ndarray,
    captured: np.ndarray,
    max_slips_per_1000: float,
) -> LiveCheck:
    """
    Captured outputs [M, A] against the replay of the captured inputs: output
    sample s + lag against the tick on sample s, at the lag that fits best;
    then every difference at that lag explained as read slips, or not.
    """

    want = replay_inputs(k, rest, positions, references)
    best: tuple[int, int, int] | None = None  # exact ticks, -max diff, lag
    for lag in LIVE_LAGS:
        m = min(len(captured) - lag, len(want))
        if m <= 0:
            continue
        diff = np.abs(captured[lag : lag + m] - want[:m])
        score = (int(np.all(diff == 0, axis=1).sum()), -int(diff.max()), lag)
        if best is None or score[:2] > best[:2]:
            best = score
    if best is None:
        raise ValueError("The capture holds no samples")
    lag = best[2]
    board = captured[lag:]
    m = min(len(board), len(want))
    diff = np.abs(board[:m] - want[:m])
    slips, unexplained = explain_slips(
        k, rest, positions[:m], references[:m], board[:m]
    )
    return LiveCheck(
        ticks=m,
        exact_ticks=int(np.all(diff == 0, axis=1).sum()),
        max_diff=int(diff.max()),
        rms_diff=float(np.sqrt(np.mean(diff.astype(np.float64) ** 2))),
        lag=lag,
        slips=tuple(slips),
        unexplained=tuple(unexplained),
        max_slips_per_1000=max_slips_per_1000,
    )


async def measure_rest(panda: Connection, encoders: Sequence[str]) -> list[int]:
    """
    Each encoder's mean over a few reads, rounded: the stage's rest.
    """

    sums = [0.0] * len(encoders)
    for _ in range(REST_READS):
        for i, enc in enumerate(encoders):
            sums[i] += await source_value(panda, enc)
        await asyncio.sleep(0.005)
    return [round(v / REST_READS) for v in sums]


async def prime_pgen(panda: Connection, pgen: str, value: int) -> None:
    """
    Play a one-line table so the PGEN outputs 'value' before its run (it
    holds its last value). Needs its clock running.
    """

    await panda.put(f"{pgen}.ENABLE", "ZERO")
    await panda.put(f"{pgen}.TABLE", [str(value)])
    await panda.put(f"{pgen}.REPEATS", "1")
    await panda.put(f"{pgen}.ENABLE", "ONE")
    try:
        for _ in range(50):
            if await source_value(panda, f"{pgen}.OUT") == value:
                return
            await asyncio.sleep(0.01)
    finally:
        await panda.put(f"{pgen}.ENABLE", "ZERO")
    raise RuntimeError(f"{pgen}.OUT did not reach {value}")


async def run_shadow(
    panda: Connection,
    cfg: NnShadowConfig,
    file_path: str,
    echo: Callable[[str], None] = lambda _line: None,
) -> tuple[list[list[int]], list[int]]:
    """
    Wire the NN to the tables (and, live, the encoders), run it, capture its
    outputs; every field touched is put back. Returns the tables played and
    the rest used. No amplifier output is written.
    """

    rig, nn = cfg.rig, cfg.block
    k = NnConstants.from_export(cfg.controller_dir)
    a = k.n_axes
    axes = [ax.name for ax in rig.axes][:a]
    pgens = list(drive_pgens(rig, axes).values())
    live = cfg.mode == "live"
    encoders = [rig.axis(name).encoder for name in axes]

    touched = [f"{nn}.{f}" for f in NN_FIELDS]
    touched += [
        f"{nn}.{f}{i}" for f in ("POS", "REF", "HELD", "REST") for i in range(a)
    ]
    before = {f: await panda.get(f) for f in touched}
    for out in (ax.dac for ax in rig.axes if ax.dac):
        source = await panda.get(str(out))
        if source.split(".")[0].rstrip("0123456789") == nn.rstrip("0123456789"):
            raise ValueError(f"{out} reads {source}: a shadow must not drive the stage")

    clock = rig.clock_block
    try:
        await panda.put(f"{nn}.INIT", "ONE")
        await panda.put(f"{nn}.ENABLE", "ZERO")
        for p in pgens:
            await panda.put(f"{p}.ENABLE", "ZERO")
            await panda.put(f"{p}.TRIG", f"{clock}.OUT")
        await configure_clock(panda, clock, cfg.rate_hz, tick=True)
        await panda.put(f"{clock}.ENABLE", "ONE")
        if live:
            rest = await measure_rest(panda, encoders)
            echo(f"Rest (encoder mean): {rest} counts")
        else:
            rest = list(cfg.rest_counts[:a])
        played = tables(cfg, a, rest)
        for i, p in enumerate(pgens):
            if live:  # the reference starts where the tables do
                await prime_pgen(panda, p, played[i][0])
            else:
                await zero_pgen(panda, rig, p)

        for i in range(a):
            if live:
                await put_mux(panda, f"{nn}.POS{i}", encoders[i])
                await put_mux(panda, f"{nn}.REF{i}", f"{pgens[i]}.OUT")
            else:
                await put_mux(panda, f"{nn}.POS{i}", f"{pgens[i]}.OUT")
                await panda.put(f"{nn}.REF{i}", "ZERO")
            await panda.put(f"{nn}.HELD{i}", "ZERO")
            await panda.put(f"{nn}.REST{i}", str(rest[i]))
        await panda.put(f"{nn}.TICK", f"{clock}.OUT")
        await put_mux(panda, f"{nn}.ENABLE", f"{pgens[0]}.ACTIVE")
        for i, p in enumerate(pgens):
            await panda.put(f"{p}.TABLE", [str(v) for v in played[i]])
            await panda.put(f"{p}.REPEATS", "1")
            if i:
                await put_mux(panda, f"{p}.ENABLE", f"{pgens[0]}.ACTIVE")

        # Capture once per tick, framed by the tables playing.
        for p in pgens:
            await panda.put(f"{p}.OUT.CAPTURE", "Value")
        for i in range(a):
            await panda.put(f"{nn}.OUT{i}.CAPTURE", "Value")
        if live:
            for enc in encoders:
                await panda.put(f"{enc}.CAPTURE", "Value")
        await panda.put("PCAP.TS_START.CAPTURE", "Value")
        await put_mux(panda, "PCAP.ENABLE", f"{pgens[0]}.ACTIVE")
        await panda.put("PCAP.GATE", "ONE")
        await panda.put("PCAP.TRIG", f"{clock}.OUT")
        await panda.put("PCAP.TRIG_EDGE", "Rising")

        await panda.put(f"{nn}.INIT", "ZERO")
        await asyncio.sleep(TRACK_S)  # ticks tracking the zeroed PGENs

        async def _start() -> None:
            await panda.put(f"{pgens[0]}.ENABLE", "ONE")

        echo(
            f"Shadow ({cfg.mode}): {cfg.ticks()} ticks on {nn}, amplifier "
            "outputs untouched."
        )
        await panda.capture(file_path, _start)
        return played, rest
    finally:
        steps = Steps()
        # Out of the loop first: in reset and disabled, its output 0.
        await steps.put(panda, f"{nn}.INIT", "ONE")
        await steps.put(panda, f"{nn}.ENABLE", "ZERO")
        for p in pgens:
            await steps.put(panda, f"{p}.ENABLE", "ZERO")
            await steps.put(panda, f"{p}.OUT.CAPTURE", "No")
        for i in range(a):
            await steps.put(panda, f"{nn}.OUT{i}.CAPTURE", "No")
        # Its inputs as found; it stays in reset and disabled whatever it was.
        for f, v in before.items():
            if f not in (f"{nn}.INIT", f"{nn}.ENABLE"):
                await steps.put(panda, f, v)
        await steps.put(panda, f"{clock}.ENABLE", "ZERO")
        await steps.run(panda.disarm())
        if sys.exc_info()[1] is None:
            steps.raise_first()


def _spellings(field: str) -> tuple[str, str]:
    """A field and its single-instance spelling (NN1.OUT0 and NN.OUT0)."""

    block, rest = field.split(".", 1)
    return f"{field}.Value", f"{block.rstrip('0123456789')}.{rest}.Value"


def load_columns(
    path: str | Path, fields: Sequence[str], dtype: Any = np.int64
) -> np.ndarray:
    """
    Captured fields [M, len(fields)], each under either spelling; integers
    unless 'dtype' says otherwise (PCAP.TS_START is seconds).
    """

    with h5py.File(path) as f:
        keys: Any = f.keys()
        names = [str(n) for n in keys]
        cols: list[np.ndarray] = []
        for field in fields:
            wanted = _spellings(field)
            name = next((n for n in names if n in wanted), None)
            if name is None:
                raise KeyError(f"{path} has no capture of {field}")
            data: Any = f[name]
            cols.append(np.asarray(data[()], dtype=dtype))
    return np.stack(cols, axis=1)


def load_outputs(path: str | Path, block: str, n_axes: int) -> np.ndarray:
    """
    The captured NN outputs [M, A] (single-instance blocks drop the number).
    """

    return load_columns(path, [f"{block}.OUT{i}" for i in range(n_axes)])


async def shadow(
    panda: Connection, cfg: NnShadowConfig, echo: Callable[[str], None] = print
) -> tuple[Path, ShadowCheck | LiveCheck]:
    """
    Run the shadow, check it, write check.json; returns (run dir, result).
    """

    record = new_run_dir(cfg.record_dir())
    h5 = record / "nn_shadow.h5"
    played, rest = await run_shadow(panda, cfg, str(h5), echo)
    k = NnConstants.from_export(cfg.controller_dir)
    a = k.n_axes
    outputs = load_outputs(h5, cfg.block, a)
    summary: dict[str, Any] = {"controller": cfg.controller, "mode": cfg.mode}
    summary["rest_counts"] = rest
    result: ShadowCheck | LiveCheck
    if cfg.mode == "live":
        axes = [ax.name for ax in cfg.rig.axes][:a]
        pgens = list(drive_pgens(cfg.rig, axes).values())
        pos = load_columns(h5, [cfg.rig.axis(n).encoder for n in axes])
        ref = load_columns(h5, [f"{p}.OUT" for p in pgens])
        result = check_live(k, rest, pos, ref, outputs, cfg.max_slips_per_1000)
        summary |= dataclasses.asdict(result) | {
            "passed": result.passed,
            "slip_period": result.slip_period(),
        }
    else:
        result = check(
            k, rest, np.asarray(played, np.int64).T, outputs, ticks=cfg.ticks()
        )
        summary |= dataclasses.asdict(result) | {"exact": result.exact}
    (record / "check.json").write_text(json.dumps(summary, indent=2))
    return record, result
