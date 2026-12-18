"""
The figure helpers: the magnification steps and the gain at a path's line.
"""

from __future__ import annotations

import numpy as np
import pytest

from janus_motus.figures import RATE, main_line, nice


def test_magnification_snaps_down_to_1_2_5():
    assert [nice(v) for v in (27.0, 19.9, 2.3, 0.7, 120.0)] == [20, 10, 2, 0.5, 100]


def test_the_gain_at_the_main_line():
    t = np.arange(10_000) / RATE
    ref = np.sin(2 * np.pi * 25 * t)
    f, gain, pp = main_line(ref, 14.0 * np.sin(2 * np.pi * 25 * t - 1.0))
    assert f == pytest.approx(25.0) and gain == pytest.approx(14.0, rel=1e-3)
    assert pp == pytest.approx(2.0, rel=1e-3)
