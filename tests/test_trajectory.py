"""
Trajectory generation: shape, rate, sign and the travel guard.
"""

import dataclasses

import numpy as np
import pytest

from janus_motus.trajectory import (
    MoveSpec,
    TrapezoidSpec,
    build_trajectory,
    moves,
    trapezoid,
)

TOL = 1e-6

SPEC = TrapezoidSpec(
    duration=10.0,
    zero_pad=1.5,
    slope=1.0,
    amplitude=5e5,
    smoothing=0.0,
    invert=False,
)


def test_trapezoid_holds_its_plateau_and_returns_to_zero():
    y = trapezoid(SPEC, 10000)

    assert abs(y[0]) < TOL
    assert abs(y[-1]) < TOL
    # The plateau spans pad+slope .. duration-pad-slope, so 5 s is mid-plateau.
    assert abs(y[len(y) // 2] - 5e5) < TOL
    assert abs(float(np.max(y)) - 5e5) < TOL


def test_smoothing_rounds_the_corners_without_moving_the_plateau():
    sharp = trapezoid(SPEC, 20000)
    soft = trapezoid(dataclasses.replace(SPEC, smoothing=0.06), 20000)

    # A moving average cannot raise the peak, and the mid-plateau is far
    # enough from either corner that the window sees only plateau.
    assert float(np.max(soft)) <= float(np.max(sharp)) + 1e-6
    assert abs(soft[len(soft) // 2] - 5e5) < TOL
    # The rising corner is genuinely softened.
    corner = int(2.5 / SPEC.duration * len(sharp))
    assert abs(soft[corner] - sharp[corner]) > 1.0


def test_table_length_follows_the_playback_rate():
    built = build_trajectory(SPEC, "x", 10000.0, 6e5)

    assert len(built.table) == 100_000
    assert built.sample_rate == 10000.0
    assert built.duration == 10.0


def test_invert_flips_the_commanded_direction():
    spec = dataclasses.replace(SPEC, invert=True)
    built = build_trajectory(spec, "x", 1000.0, 6e5)

    assert abs(float(np.min(built.setpoint)) + 5e5) < TOL
    assert abs(float(np.max(built.setpoint))) < TOL


def test_trajectory_past_safe_travel_is_refused():
    with pytest.raises(ValueError, match="past its .* safe travel"):
        build_trajectory(SPEC, "x", 1000.0, 1000.0)


def test_a_profile_too_short_for_its_ramps_is_refused():
    with pytest.raises(ValueError, match="cannot hold"):
        TrapezoidSpec(
            duration=2.0, zero_pad=1.0, slope=1.0, amplitude=1.0, smoothing=0.0
        )


def test_table_rows_are_integers():
    built = build_trajectory(SPEC, "x", 500.0, 6e5)

    assert all(row.lstrip("-").isdigit() for row in built.table)


def test_safe_travel_is_checked_in_encoder_counts():
    """
    The trajectory is in setpoint units and safe_travel in encoder counts.
    Compared raw, a 500,000 pm move (1,953,125 counts) slipped under a
    600,000 count limit.
    """

    spec = dataclasses.replace(SPEC, amplitude=500000.0)

    with pytest.raises(ValueError, match="1,953,125 encoder counts"):
        build_trajectory(spec, "x", 1000.0, 600000.0, counts_per_unit=1 / 0.256)

    built = build_trajectory(spec, "x", 1000.0, 2.0e6, counts_per_unit=1 / 0.256)
    assert built.peak == 500000.0


def test_deltabots_timing_is_reproduced_with_140000_points():
    """
    The tuning runs played this 10 s shape over 140,000 points at 10 kHz, so
    for 14 s. Set 'points' to match and the playback time must follow, not
    stay at the shape's nominal 10 s.
    """

    spec = TrapezoidSpec(
        duration=10.0,
        zero_pad=1.5,
        slope=1.0,
        amplitude=500000.0,
        smoothing=0.06,
        invert=True,
        points=140000,
    )
    built = build_trajectory(spec, "x", 10000.0, 1e9)

    assert len(built.table) == 140000
    assert built.duration == 14.0
    assert built.table[0] == "0" and built.table[-1] == "0"
    assert min(int(v) for v in built.table) == -500000


TRAPEZOID_A = MoveSpec(
    waypoints=(0.0, 5e5, 0.0, -5e5, 0.0),
    velocity=75_000.0,
    acceleration=150_000.0,
    dwell=0.5,
    zero_pad=2.0,
)


def test_move_profile_matches_the_ck3m_reports_trapezoid_a():
    rate = 10_000.0
    y = moves(TRAPEZOID_A, int(np.ceil(TRAPEZOID_A.duration * rate)), rate)
    v = np.diff(y) * rate
    a = np.diff(v) * rate

    # 0.5 s ramps, 6.17 s cruise per move, 4 moves + 3 dwells + 2 pads.
    assert TRAPEZOID_A.duration == pytest.approx(
        4 * (1.0 + 462_500 / 75_000) + 1.5 + 4.0
    )
    assert float(np.max(y)) == pytest.approx(5e5)
    assert float(np.min(y)) == pytest.approx(-5e5)
    assert abs(y[0]) < TOL and abs(y[-1]) < TOL
    assert float(np.max(np.abs(v))) == pytest.approx(75_000.0, rel=1e-3)
    # Rectangular acceleration pulses, never above the limit.
    assert float(np.max(np.abs(a))) <= 150_000.0 * 1.01
    # Goes positive first, as the report's reference does.
    assert y[int(5.0 * rate)] > 0


def test_a_move_too_short_to_cruise_is_a_triangle():
    spec = MoveSpec(waypoints=(0.0, 1000.0), velocity=1e6, acceleration=1e6)
    rate = 100_000.0
    y = moves(spec, int(np.ceil(spec.duration * rate)) + 1, rate)

    assert spec.duration == pytest.approx(2 * np.sqrt(1000.0 / 1e6))
    assert float(np.max(np.diff(y))) * rate == pytest.approx(
        np.sqrt(1000.0 * 1e6), rel=1e-2
    )
    assert y[-1] == pytest.approx(1000.0)


def test_move_profile_builds_and_is_held_to_safe_travel():
    built = build_trajectory(TRAPEZOID_A, "x", 10_000.0, 6e5)

    assert built.duration == pytest.approx(TRAPEZOID_A.duration, abs=1e-4)
    with pytest.raises(ValueError, match="safe travel"):
        build_trajectory(TRAPEZOID_A, "x", 10_000.0, 4e5)
