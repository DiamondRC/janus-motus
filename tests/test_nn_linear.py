import math

import numpy as np

from janus_motus.nn_linear import OperatingPoint, closed_loop, lines


def test_operating_points() -> None:
    ops = OperatingPoint.all()
    assert len(ops) == 1 + 6 * 3
    assert ops[0].speed_mm_s == 0.0
    assert {op.name for op in ops} >= {"+x 0.5 mm/s", "-z 3 mm/s"}


def test_lines_are_whole_hz_up_to_the_limit() -> None:
    f = lines(np.array([0.5, 5.0, 12.5, 64.0, 449.0, 451.0]))
    assert f.tolist() == [5.0, 64.0, 449.0]


def test_closed_loop_matches_scalar_sensitivity() -> None:
    """Diagonal P and C: the peak singular value is the worst axis's |1/(1+PK)|."""

    f = np.array([10.0, 100.0])
    p = np.zeros((2, 3, 3), complex)
    c = np.zeros((2, 3, 3), complex)
    for i, g in enumerate((1.0, 2.0, 0.5)):
        p[:, i, i] = g
        c[:, i, i] = -1.0  # K = -C = +1
    s = closed_loop(p, c, f, tau=0.0)
    assert np.allclose(s, 1 / (1 + 0.5))
    # A delay rotates the loop: at 1/(4 tau) the loop gain 2 is at -90 degrees.
    tau = 1 / (4 * 100.0)
    s = closed_loop(p, c, f, tau)
    assert math.isclose(s[1], max(abs(1 / (1 - 1j * g)) for g in (1.0, 2.0, 0.5)))


def test_encoder_reads_stale_positions_in_counts() -> None:
    from janus_motus.nn_linear import RATE, Encoder

    enc = Encoder()
    t = np.arange(2000) / RATE
    seen = enc.times(len(t))
    stale = t - seen
    assert (stale >= 0).all() and (stale < 1 / enc.update_hz + 1e-12).all()
    assert len(np.unique(np.round(stale, 9))) > 10  # the staleness varies
    assert np.allclose(enc.counts(np.array([0.1, 0.2, 1.0])), [0.0, 0.256, 1.024])
