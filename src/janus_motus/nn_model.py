"""
The NN controller in numpy integers, bit for bit as the FPGA computes it.

A port of nn-motion-control's deploy/fixed_point.py (its 'step'), loaded from
a controller's export in janus's nn/ library, the very constants the image was
built with: nn_consts.vhd for every scale, the layers' weight codes from
export.json and their biases (accumulator units) from layer<k>_bias.mem.

Around it, NnBlock models what the PandA NN block adds: encoder counts to
Q.10 nm (nm_conversion), the rest subtracted from position and reference,
HELD (whole DAC counts) as the command while disabled, INIT zeroing it, and
the DAC word.

For checking a shadow run against the board, not for control: the numbers
are exact, the speed is not a concern.
"""

from __future__ import annotations

import json
import math
import re
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np
from numpy.typing import NDArray

Ints = NDArray[np.int64]

# nm_conversion: counts * round(0.256 * 2^15), rounded half away by 2^5: Q.10.
NM_MULT = 8389
NM_SHIFT = 5
# The NN block's command and DAC words (nn_types).
CMD_W = 24
DAC_W = 16
TANH_RANGE = 8.0


def round_shift(x: Ints | int, shift: Ints | int) -> Ints:
    """
    'x / 2^shift' rounded half away from zero (fp_utils.round_half_away);
    a non-positive integer shift scales up exactly.
    """

    x = np.asarray(x, dtype=np.int64)
    s = np.asarray(shift, dtype=np.int64)
    if s.ndim == 0 and int(s) <= 0:
        return x << -int(s)
    half = np.int64(1) << (s - 1)
    return np.where(x >= 0, (x + half) >> s, -((half - x) >> s))


def saturate(x: Ints, bits: int) -> Ints:
    top = (1 << (bits - 1)) - 1
    return np.clip(x, -top - 1, top)


def _constants(text: str) -> dict[str, object]:
    out: dict[str, object] = {}
    for name, value in re.findall(r"constant NN_(\w+)\s*:\s*\w+\s*:=\s*([^;]+);", text):
        v = value.strip()
        if v.startswith("("):
            out[name] = [int(x) for x in re.findall(r"-?\d+", v)]
        elif re.fullmatch(r"-?\d+", v):
            out[name] = int(v)
        else:
            out[name] = v
    return out


def _mem(path: Path, bits: int) -> list[int]:
    words = [int(w, 16) for w in path.read_text().split()]
    return [w - (1 << bits) if w >= 1 << (bits - 1) else w for w in words]


def _lane_weights(hdl: Path, c: dict[str, object], rows: list[int]) -> list[Ints]:
    """
    Each layer's weights [out, in] from the FPGA's weights_lane<L>.mem: row r
    in lane r % LANES, its group r // LANES at the layer's base, column by
    column. (export.json's weight_codes differ from these by one in a few
    words; the image is built from the .mem files.)
    """

    lanes_n = int(c["LANES"])  # type: ignore[arg-type]
    width = int(c["WEIGHT_BITS"])  # type: ignore[arg-type]
    cols: list[int] = c["LAYER_COLS"]  # type: ignore[assignment]
    bases: list[int] = c["LAYER_BASE"]  # type: ignore[assignment]
    lanes = [
        np.asarray(_mem(hdl / f"weights_lane{lane}.mem", width), np.int64)
        for lane in range(lanes_n)
    ]
    out: list[Ints] = []
    for n, (base, ncol) in enumerate(zip(bases, cols, strict=True)):
        w = np.zeros((rows[n], ncol), np.int64)
        for r in range(rows[n]):
            start = base + (r // lanes_n) * ncol
            w[r] = lanes[r % lanes_n][start : start + ncol]
        out.append(w)
    return out


@dataclass
class NnConstants:
    """
    A controller's integer constants, as its export and the image have them.
    """

    n_axes: int
    n_taps: int
    n_features: int
    pos_frac: int
    tap_frac: int
    coef_frac: int
    input_frac: int
    raw_frac: int
    tanh_frac: int
    output_frac: int
    cmd_frac: int
    hold_gain_frac: int
    input_bits: int
    tap_bits: int
    raw_bits: int
    acc_bits: int
    tanh_segments: int
    decay: Ints
    gain: Ints
    integral_gain: int
    integral_limit: int
    clip_to: tuple[int, int]
    clip_from: tuple[int, int]
    input_mean: Ints
    input_mult: Ints
    input_shift: Ints
    weights: list[Ints]
    biases: list[Ints]
    requant: list[tuple[int, int]]
    out_bits: list[int]
    integral_mult: Ints
    integral_shift: Ints
    safe_lo: Ints
    safe_hi: Ints
    hold_gain: Ints  # [A, A]
    # Input history per axis (nn_history): past readings and past commands,
    # hist_stride ticks apart, each minus the latest. 0 taps without one.
    hist_taps: int = 0
    hist_stride: int = 1
    hist_bits: int = 32
    tanh_values: Ints = field(default_factory=lambda: np.zeros(0, np.int64))
    tanh_slopes: Ints = field(default_factory=lambda: np.zeros(0, np.int64))

    @classmethod
    def from_export(cls, root: str | Path) -> NnConstants:
        """
        From a controller in nn/controllers/<name>: hdl/nn_consts.vhd, the
        weight codes in export.json and the biases in hdl/layer<k>_bias.mem.
        """

        root = Path(root)
        c = _constants((root / "hdl" / "nn_consts.vhd").read_text())
        layers = json.loads((root / "export.json").read_text())["bram_export"]["layers"]
        n = int(c["LAYERS"])  # type: ignore[arg-type]
        if len(layers) != n:
            raise ValueError(f"export.json has {len(layers)} layers, nn_consts {n}")
        acc = int(c["ACC_BITS"])  # type: ignore[arg-type]
        a = int(c["AXES"])  # type: ignore[arg-type]

        def vec(name: str) -> Ints:
            return np.asarray(c[name], dtype=np.int64)

        built = cls(
            n_axes=a,
            n_taps=int(c["TAPS"]),  # type: ignore[arg-type]
            n_features=int(c["FEATURES"]),  # type: ignore[arg-type]
            pos_frac=int(c["POS_FRAC"]),  # type: ignore[arg-type]
            tap_frac=int(c["TAP_FRAC"]),  # type: ignore[arg-type]
            coef_frac=int(c["COEF_FRAC"]),  # type: ignore[arg-type]
            input_frac=int(c["INPUT_FRAC"]),  # type: ignore[arg-type]
            raw_frac=int(c["RAW_FRAC"]),  # type: ignore[arg-type]
            tanh_frac=int(c["TANH_FRAC"]),  # type: ignore[arg-type]
            output_frac=int(c["OUTPUT_FRAC"]),  # type: ignore[arg-type]
            cmd_frac=int(c["CMD_FRAC"]),  # type: ignore[arg-type]
            hold_gain_frac=int(c["HOLD_GAIN_FRAC"]),  # type: ignore[arg-type]
            input_bits=int(c["INPUT_BITS"]),  # type: ignore[arg-type]
            tap_bits=int(c["TAP_BITS"]),  # type: ignore[arg-type]
            raw_bits=int(c["RAW_BITS"]),  # type: ignore[arg-type]
            acc_bits=acc,
            tanh_segments=int(c["TANH_SEGMENTS"]),  # type: ignore[arg-type]
            decay=vec("DECAY"),
            gain=vec("GAIN"),
            integral_gain=int(c["INTEGRAL_GAIN"]),  # type: ignore[arg-type]
            integral_limit=int(c["INTEGRAL_LIMIT"]),  # type: ignore[arg-type]
            clip_to=(int(c["CLIP_TO_MULT"]), int(c["CLIP_TO_SHIFT"])),  # type: ignore[arg-type]
            clip_from=(int(c["CLIP_FROM_MULT"]), int(c["CLIP_FROM_SHIFT"])),  # type: ignore[arg-type]
            input_mean=vec("INPUT_MEAN"),
            input_mult=vec("INPUT_MULT"),
            input_shift=vec("INPUT_SHIFT"),
            weights=_lane_weights(
                root / "hdl", c, [len(lay["weight_codes"]) for lay in layers]
            ),
            biases=[
                np.asarray(_mem(root / "hdl" / f"layer{k}_bias.mem", acc), np.int64)
                for k in range(n)
            ],
            requant=list(
                zip(
                    vec("LAYER_MULT").tolist(), vec("LAYER_SHIFT").tolist(), strict=True
                )
            ),
            out_bits=vec("LAYER_OUT_BITS").tolist(),
            integral_mult=vec("INTEGRAL_MULT"),
            integral_shift=vec("INTEGRAL_SHIFT"),
            safe_lo=vec("SAFE_LO"),
            safe_hi=vec("SAFE_HI"),
            hold_gain=vec("HOLD_GAIN").reshape(a, a),
            hist_taps=int(c.get("HIST_TAPS", 0)),  # type: ignore[arg-type]
            hist_stride=int(c.get("HIST_STRIDE", 1)),  # type: ignore[arg-type]
            hist_bits=int(c.get("HIST_BITS", 32)),  # type: ignore[arg-type]
        )
        # The FPGA's own tables: computing them again here (numpy's tanh, not
        # the exporter's) differs by an LSB at a few segments.
        table_w = int(c["TANH_BITS"])  # type: ignore[arg-type]
        built.tanh_values = np.asarray(
            _mem(root / "hdl" / "tanh_values.mem", table_w), np.int64
        )
        built.tanh_slopes = np.asarray(
            _mem(root / "hdl" / "tanh_slopes.mem", table_w), np.int64
        )
        return built

    @property
    def hist_span(self) -> int:
        return self.hist_taps * self.hist_stride

    def tanh(self, x: Ints) -> Ints:
        seg_bits = int(math.log2(self.tanh_segments / TANH_RANGE))
        seg_shift = self.raw_frac - seg_bits
        mag = np.abs(x)
        index = np.minimum(mag >> seg_shift, self.tanh_segments - 1)
        within = mag - (index << seg_shift)
        values, slopes = self.tanh_values, self.tanh_slopes
        end = values[-1] + round_shift(slopes[-1] << seg_shift, self.raw_frac)
        y = values[index] + round_shift(slopes[index] * within, self.raw_frac)
        y = np.where(mag >> seg_shift >= self.tanh_segments, end, y)
        return np.where(x < 0, -y, y)


@dataclass
class NnState:
    """
    What the controller carries between ticks (per axis).
    """

    position: Ints  # Q.pos_frac, last tick's, rest frame
    reference: Ints
    command: Ints  # Q.cmd_frac, before DAC rounding
    taps: Ints  # [A, T] Q.tap_frac, the integral last
    # History lines [A, span], newest first: slot i holds tick k-1-i. None
    # until the first enabled tick fills them with its reading and the held
    # command (nn_history's fill), so every history input starts at zero.
    reads: Ints | None = None  # Q.pos_frac
    commands: Ints | None = None  # Q.cmd_frac, before DAC rounding


def initial_state(
    k: NnConstants, position: Ints, reference: Ints, command: Ints
) -> NnState:
    return NnState(
        np.asarray(position, np.int64).copy(),
        np.asarray(reference, np.int64).copy(),
        np.asarray(command, np.int64).copy(),
        np.zeros((k.n_axes, k.n_taps), np.int64),
    )


def step(
    k: NnConstants, state: NnState, position: Ints, reference: Ints
) -> tuple[Ints, NnState]:
    """
    One enabled tick: position and reference [A] in Q.pos_frac nm (rest
    frame) to the whole-count DAC command [A] and the next state.
    """

    position = np.asarray(position, np.int64)
    reference = np.asarray(reference, np.int64)
    error = reference - position
    to_mult, to_shift = k.clip_to
    from_mult, from_shift = k.clip_from
    clipped = round_shift(
        k.tanh(round_shift(error * to_mult, to_shift)) * from_mult, from_shift
    )
    velocity = position - state.position
    ref_velocity = reference - state.reference

    hold = round_shift(
        (reference[None, :] * k.hold_gain).sum(axis=-1),
        k.hold_gain_frac + k.pos_frac - k.cmd_frac,
    )
    lo = k.safe_lo << k.cmd_frac
    hi = k.safe_hi << k.cmd_frac
    hold = np.maximum(np.minimum(hold, hi), lo)

    taps = state.taps
    state_up = max(k.pos_frac - k.tap_frac, 0)
    error_up = max(k.tap_frac - k.pos_frac, 0)
    common = max(k.pos_frac, k.tap_frac) + k.coef_frac
    leaky = round_shift(
        ((taps[:, :-1] * k.decay) << state_up)
        + ((clipped[:, None] * k.gain) << error_up),
        common - k.tap_frac,
    )
    integral = taps[:, -1] + round_shift(
        (clipped * k.integral_gain) << error_up, common - k.tap_frac
    )
    integral = np.clip(integral, -k.integral_limit, k.integral_limit)
    taps = saturate(np.concatenate([leaky, integral[:, None]], axis=1), k.tap_bits)

    residual = state.command - hold
    feats = np.stack([velocity, ref_velocity, clipped, residual], axis=-1)
    parts = [feats, taps]
    reads, commands = state.reads, state.commands
    span = k.hist_span
    if span:
        if reads is None or commands is None:
            reads = np.repeat(position[:, None], span, axis=1)
            commands = np.repeat(state.command[:, None], span, axis=1)
        # Slot i holds tick k-1-i, so tick k-stride*j sits at stride*j-1.
        picks = np.arange(k.hist_stride - 1, span, k.hist_stride)
        parts.append(saturate(reads[:, picks] - position[:, None], k.hist_bits))
        parts.append(saturate(commands[:, picks] - state.command[:, None], k.hist_bits))
    x = np.concatenate(parts, axis=1).reshape(-1)
    x = (x - k.input_mean) * k.input_mult
    x = saturate(round_shift(x, k.input_shift), k.input_bits)

    n = len(k.weights)
    for i in range(n):
        # Exact in int64: each product is under 2^40, a row's sum under 2^48.
        accum = k.weights[i] @ x + k.biases[i]
        mult, shift = k.requant[i]
        if i + 1 < n:
            accum = np.maximum(accum, 0)  # ReLU
            x = saturate(round_shift(accum * mult, shift), k.out_bits[i])
        else:
            x = round_shift(accum * mult, shift)
    integral_raw = round_shift(taps[:, -1] * k.integral_mult, k.integral_shift)
    raw = saturate(x + integral_raw, k.raw_bits)

    t = round_shift(k.tanh(raw), k.tanh_frac - k.output_frac)
    limit = np.where(t >= 0, hi >> k.cmd_frac, -(lo >> k.cmd_frac))
    command = round_shift(t * limit, k.output_frac - k.cmd_frac) + hold
    command = np.maximum(np.minimum(command, hi), lo)
    dac = round_shift(command, k.cmd_frac)
    if span:
        assert reads is not None and commands is not None
        reads = np.concatenate([position[:, None], reads[:, :-1]], axis=1)
        commands = np.concatenate([command[:, None], commands[:, :-1]], axis=1)

    return dac, NnState(position, reference, command, taps, reads, commands)


def counts_to_nm(counts: Ints | int) -> Ints:
    """
    nm_conversion: encoder counts to Q.10 nm, as the NN block's inputs are.
    """

    return round_shift(np.asarray(counts, np.int64) * NM_MULT, NM_SHIFT)


@dataclass
class NnBlock:
    """
    The PandA NN block around the controller, tick by tick: counts in, the
    rest subtracted after conversion, HELD while disabled, INIT zeroing.
    """

    k: NnConstants
    rest_counts: Ints
    state: NnState | None = None
    command: Ints | None = None  # Q.cmd_frac, the block's current command

    def __post_init__(self) -> None:
        self.reset()

    def reset(self) -> None:
        """INIT: the command zeroed, nothing remembered."""

        zero = np.zeros(self.k.n_axes, np.int64)
        self.state = initial_state(self.k, zero, zero, zero)
        self.command = zero.copy()

    def frame(self, counts: Ints) -> Ints:
        return counts_to_nm(counts) - counts_to_nm(self.rest_counts)

    def tick(
        self, position_counts: Ints, reference_counts: Ints, enable: bool, held: Ints
    ) -> Ints:
        """
        One tick; returns the DAC word (whole counts) the block outputs after it.
        """

        assert self.state is not None
        pos = self.frame(np.asarray(position_counts, np.int64))
        ref = self.frame(np.asarray(reference_counts, np.int64))
        if not enable:
            # Track and hold, ready to take over bumplessly.
            self.command = (
                saturate(np.asarray(held, np.int64), DAC_W) << self.k.cmd_frac
            )
            self.state = initial_state(self.k, pos, ref, self.command)
        else:
            _, self.state = step(self.k, self.state, pos, ref)
            self.command = self.state.command
        return self.dac()

    def dac(self) -> Ints:
        assert self.command is not None
        return saturate(round_shift(self.command, self.k.cmd_frac), DAC_W)


def read_vectors(path: str | Path) -> tuple[list[int], list[list[int]]]:
    """
    An exported vector file: the take-over line (previous position, previous
    reference, held command) and each tick (position, reference in; command,
    DAC out), integers in their formats.
    """

    rows = [
        [int(v) for v in line.split()]
        for line in Path(path).read_text().splitlines()
        if line.strip() and not line.startswith("#")
    ]
    return rows[0], rows[1:]
