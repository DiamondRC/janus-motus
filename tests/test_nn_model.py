"""
The numpy port of the NN controller against its exported vectors (bit for
bit, as the VHDL is), and the NN block's wrapper around it.
"""

from __future__ import annotations

from pathlib import Path

import numpy as np
import pytest

from janus_motus.nn_model import (
    NnBlock,
    NnConstants,
    counts_to_nm,
    initial_state,
    read_vectors,
    round_shift,
    step,
)

LIBRARY = Path(__file__).resolve().parents[1] / "nn" / "controllers"
CONTROLLER = LIBRARY / "v13t-stage46"
# A controller with an input history (8 taps, stride 5): 72 inputs.
HISTORY = LIBRARY / "v14d-e1"
VECTORS = [
    pytest.param(root, path, id=f"{root.name}-{path.stem}")
    for root in (CONTROLLER, HISTORY)
    for path in sorted((root / "vectors").glob("*.txt"))
]
_CONSTANTS: dict[Path, NnConstants] = {}


def _load(root: Path) -> NnConstants:
    if root not in _CONSTANTS:
        _CONSTANTS[root] = NnConstants.from_export(root)
    return _CONSTANTS[root]


@pytest.fixture(scope="module")
def k() -> NnConstants:
    return _load(CONTROLLER)


@pytest.mark.parametrize(("root", "path"), VECTORS)
def test_the_port_reproduces_every_exported_tick(root: Path, path: Path):
    k = _load(root)
    head, ticks = read_vectors(path)
    state = initial_state(
        k, np.array(head[0:3]), np.array(head[3:6]), np.array(head[6:9])
    )
    for n, row in enumerate(ticks):
        dac, state = step(k, state, np.array(row[0:3]), np.array(row[3:6]))
        assert state.command.tolist() == row[6:9], f"{path.name} tick {n}: command"
        assert dac.tolist() == row[9:12], f"{path.name} tick {n}: DAC"


def test_round_shift_is_half_away_from_zero():
    assert round_shift(np.array([5, -5, 6, -6, 7, -7]), 1).tolist() == [
        3,
        -3,
        3,
        -3,
        4,
        -4,
    ]
    assert round_shift(np.array([3]), -2).tolist() == [12]


def test_counts_become_q10_nm_as_nm_conversion_does():
    # 1000 counts * 0.256 nm = 256 nm = 262144 in Q.10 (8389/32 = 262.16).
    assert counts_to_nm(1000).tolist() == round_shift(np.array(1000 * 8389), 5).tolist()
    assert abs(int(counts_to_nm(1000)) / 1024 - 256.0) < 0.1


def test_disabled_ticks_hold_held_and_enabling_takes_over_from_rest(k: NnConstants):
    rest = np.array([-14000, 2000, 500])
    block = NnBlock(k, rest)
    assert block.dac().tolist() == [0, 0, 0]  # INIT: zeroed
    held = np.array([7, -3, 0])
    for _ in range(3):
        out = block.tick(rest, rest, enable=False, held=held)
        assert out.tolist() == held.tolist()
    # The first enabled tick is the controller's step from the tracked
    # samples and HELD as its last command (Q.8), with empty error memory.
    moved = rest + np.array([40, -25, 10])
    out = block.tick(moved, rest, enable=True, held=held)
    zero = np.zeros(3, np.int64)
    start = initial_state(k, zero, zero, held << k.cmd_frac)
    want, _ = step(k, start, block.frame(moved), zero)
    assert out.tolist() == want.tolist()
    lo, hi = k.safe_lo.tolist(), k.safe_hi.tolist()
    assert all(lo[a] <= out[a] <= hi[a] for a in range(3))
    block.reset()
    assert block.dac().tolist() == [0, 0, 0]


def test_the_rest_frame_is_converted_then_subtracted(k: NnConstants):
    block = NnBlock(k, np.array([1001, 0, 0]))
    assert block.frame(np.array([1001, 0, 0])).tolist() == [0, 0, 0]
    assert block.frame(np.array([1002, 0, 0]))[0] == counts_to_nm(1002) - counts_to_nm(
        1001
    )


def test_the_history_starts_at_zero_and_follows_the_stride():
    k = _load(HISTORY)
    assert (k.hist_taps, k.hist_stride, len(k.input_mean)) == (8, 5, 72)
    held = np.array([3, -2, 1]) << k.cmd_frac
    zero = np.zeros(3, np.int64)
    state = initial_state(k, zero, zero, held)
    pos = np.array([1000, -500, 250])
    _, state = step(k, state, pos, zero)
    # Filled on the first enabled tick with its reading and the held
    # command, then this tick shifted in: slot 0 is the newest.
    assert state.reads is not None and state.commands is not None
    assert state.reads.shape == (3, 40)
    assert (state.reads == pos[:, None]).all()
    assert (state.commands[:, 1:] == held[:, None]).all()
    assert (state.commands[:, 0] == state.command).all()
    first = state.command.copy()
    for n in range(4):
        _, state = step(k, state, pos + n + 1, zero)
    # Five ticks in, the first tick's command sits at slot 4 (stride - 1),
    # the first history tap.
    assert (state.commands[:, 4] == first).all()
