"""
Setpoint trajectories for closed-loop drive runs.

A drive run feeds PGEN a position trajectory and lets the PID block follow it,
unlike a recon run which drives the stage open-loop from an excitation. The
trapezoid here is the profile the deltabot rig has been benchmarked against:
a symmetric bipolar ramp-plateau-ramp, moving-average smoothed so the corners
do not step-excite the stage. The move profile is the CK3M report's
(the CK3M commissioning report): point-to-point moves with a velocity and acceleration
limit, so the acceleration is rectangular pulses.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np
from numpy.typing import NDArray

Array = NDArray[np.float64]


@dataclass(frozen=True)
class TrapezoidSpec:
    """
    A symmetric bipolar trapezoid in encoder counts.
    """

    duration: float  # total profile length in seconds
    zero_pad: float  # seconds held at zero at each end
    slope: float  # seconds spent on each ramp
    amplitude: float  # plateau height in encoder counts
    smoothing: float  # moving-average window as a fraction of the profile
    invert: bool = True  # the stage travels negative for a positive setpoint
    # Table length; defaults to duration x rate. Set it to stretch the shape
    # over a different playback time: deltabot's runs used 140,000.
    points: int | None = None

    def __post_init__(self) -> None:
        if self.duration <= 0.0:
            raise ValueError(f"duration must be positive, got {self.duration}")

        # Both pads and both ramps have to fit inside the profile, or the
        # plateau and falling edge overlap and the shape is not a trapezoid.
        needed = 2.0 * (self.zero_pad + self.slope)
        if needed > self.duration:
            raise ValueError(
                f"A {self.duration:g} s profile cannot hold "
                f"2 x ({self.zero_pad:g} s pad + {self.slope:g} s slope) "
                f"= {needed:g} s"
            )

        if self.slope <= 0.0:
            raise ValueError(f"slope must be positive, got {self.slope}")

        if not 0.0 <= self.smoothing < 1.0:
            raise ValueError(
                f"smoothing is a fraction of the profile, got {self.smoothing}"
            )


@dataclass(frozen=True)
class MoveSpec:
    """
    Point-to-point moves through waypoints, in setpoint units.

    Each move accelerates at 'acceleration' to 'velocity', cruises and
    decelerates (a triangle if it is too short to reach 'velocity'), then
    dwells. The CK3M report's trapezoid A is waypoints 0, 500000, 0, -500000,
    0 nm at 75,000 nm/s and 150,000 nm/s^2 with 0.5 s dwells.
    """

    waypoints: tuple[float, ...]  # positions visited in order; the first is the start
    velocity: float  # peak speed, setpoint units per second
    acceleration: float  # setpoint units per second squared
    dwell: float = 0.0  # seconds held at each waypoint between moves
    zero_pad: float = 0.0  # seconds held at the start and at the end
    invert: bool = False

    def __post_init__(self) -> None:
        if len(self.waypoints) < 2:
            raise ValueError("a move profile needs at least two waypoints")
        if self.velocity <= 0.0 or self.acceleration <= 0.0:
            raise ValueError(
                f"velocity and acceleration must be positive, got "
                f"{self.velocity} and {self.acceleration}"
            )
        if self.dwell < 0.0 or self.zero_pad < 0.0:
            raise ValueError("dwell and zero_pad cannot be negative")

    def move_time(self, distance: float) -> float:
        """
        Seconds one move of 'distance' takes, dwell excluded.
        """

        d = abs(distance)
        ramp = self.velocity / self.acceleration
        if d >= self.velocity * ramp:
            return 2.0 * ramp + (d - self.velocity * ramp) / self.velocity
        return 2.0 * np.sqrt(d / self.acceleration)

    @property
    def duration(self) -> float:
        steps = np.diff(self.waypoints)
        moving = sum(self.move_time(d) for d in steps)
        return 2.0 * self.zero_pad + moving + self.dwell * (len(steps) - 1)


def moves(spec: MoveSpec, points: int, rate_hz: float) -> Array:
    """
    Sample a move profile at 'rate_hz' for 'points' samples.
    """

    t = np.arange(points) / rate_hz
    y = np.full(points, float(spec.waypoints[0]))

    start = spec.zero_pad
    for a, b in zip(spec.waypoints[:-1], spec.waypoints[1:], strict=True):
        d = abs(b - a)
        sign = 1.0 if b >= a else -1.0
        total = spec.move_time(d)
        # Peak speed actually reached: lower for a move too short to cruise.
        v = min(spec.velocity, float(np.sqrt(d * spec.acceleration)))
        ramp = v / spec.acceleration
        tau = t - start

        accel = (tau >= 0.0) & (tau < ramp)
        cruise = (tau >= ramp) & (tau < total - ramp)
        decel = (tau >= total - ramp) & (tau < total)
        after = tau >= total

        y[accel] = a + sign * 0.5 * spec.acceleration * tau[accel] ** 2
        y[cruise] = a + sign * (0.5 * v * ramp + v * (tau[cruise] - ramp))
        left = total - tau[decel]
        y[decel] = b - sign * 0.5 * spec.acceleration * left**2
        y[after] = b

        start += total + spec.dwell

    return y


TrajectorySpec = TrapezoidSpec | MoveSpec


def trapezoid(spec: TrapezoidSpec, points: int) -> Array:
    """
    Sample a bipolar trapezoid on 'points' evenly spaced instants.
    """

    t = np.linspace(0.0, spec.duration, points)
    y = np.zeros_like(t)

    rise_end = spec.zero_pad + spec.slope
    fall_start = spec.duration - spec.zero_pad - spec.slope
    rate = spec.amplitude / spec.slope

    rising = (t >= spec.zero_pad) & (t < rise_end)
    y[rising] = (t[rising] - spec.zero_pad) * rate

    plateau = (t >= rise_end) & (t <= fall_start)
    y[plateau] = spec.amplitude

    falling = (t >= fall_start) & (t <= spec.duration - spec.zero_pad)
    y[falling] = spec.amplitude - (t[falling] - fall_start) * rate

    return smooth(y, spec.smoothing)


def smooth(y: Array, fraction: float) -> Array:
    """
    Moving-average filter with a window set as a fraction of the profile.
    """

    window = int(fraction * y.size)
    if window <= 1:
        return y

    return np.convolve(y, np.ones(window) / window, mode="same")


@dataclass(frozen=True)
class BuiltTrajectory:
    """
    A ready-to-load setpoint trajectory plus the metadata for its record.
    """

    axis: str
    setpoint: Array  # counts, in the sign the PandA will see
    table: list[str]
    sample_rate: float  # the rate PGEN steps the table at
    duration: float

    @property
    def peak(self) -> float:
        return float(np.max(np.abs(self.setpoint)))

    @property
    def peak_velocity(self) -> float:
        """
        Fastest commanded travel in counts per second.
        """

        return float(np.max(np.abs(np.diff(self.setpoint)))) * self.sample_rate


def to_pgen_table(setpoint: Array) -> list[str]:
    """
    Render a setpoint array as PGEN table rows.

    PGEN holds 32-bit signed positions, so the rows are rounded integers.
    """

    return [str(int(round(float(v)))) for v in setpoint]


def build_trajectory(
    spec: TrajectorySpec,
    axis: str,
    rate_hz: float,
    safe_travel: float,
    counts_per_unit: float = 1.0,
) -> BuiltTrajectory:
    """
    Sample the trajectory at the rate PGEN will play it back.

    Refuses a profile that would command the stage past 'safe_travel', so an
    over-large amplitude is caught here rather than against an end stop.
    'safe_travel' is in encoder counts and the trajectory in setpoint units,
    which are NOT the same: 'counts_per_unit' converts one to the other, and
    comparing them raw once let a move 3.9x the limit through.
    """

    if isinstance(spec, MoveSpec):
        points = int(np.ceil(spec.duration * rate_hz))
    elif spec.points is not None:
        points = spec.points
    else:
        points = round(spec.duration * rate_hz)
    if points < 2:
        raise ValueError(
            f"{spec.duration:g} s at {rate_hz:g} Hz is {points} points; "
            "a trajectory needs at least 2"
        )

    if isinstance(spec, MoveSpec):
        setpoint = moves(spec, points, rate_hz)
    else:
        setpoint = trapezoid(spec, points)
    if spec.invert:
        setpoint = -setpoint

    peak = float(np.max(np.abs(setpoint)))
    peak_counts = peak * counts_per_unit
    if peak_counts > safe_travel:
        raise ValueError(
            f"Axis {axis!r} trajectory peaks at {peak:,.0f} setpoint units, "
            f"which is {peak_counts:,.0f} encoder counts -- past its "
            f"{safe_travel:,.0f} count safe travel"
        )

    return BuiltTrajectory(
        axis=axis,
        setpoint=setpoint,
        table=to_pgen_table(setpoint),
        sample_rate=rate_hz,
        # How long it plays, not the shape's nominal length: with 'points'
        # set they differ (deltabot's 10 s shape over 140,000 points at
        # 10 kHz plays for 14 s).
        duration=points / rate_hz,
    )
