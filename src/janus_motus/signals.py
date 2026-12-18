"""
Commands for the plant-data campaign beyond single-axis multisines, and the
check that keeps every one of them inside the stage's travel.

Every builder returns the command per axis at the PGEN rate, in counts,
starting and ending at zero. predict_um plays a set of commands through the
measured response (the baseline profile's stitched FRFs, cross-axis terms
included) to the displacement each axis would see; the campaign refuses any
record whose predicted motion leaves the axis's allowed range. That matters
most for steps and low-frequency noise: the 12 Hz suspension mode rings a
step to well past its held position.
"""

from __future__ import annotations

from collections.abc import Sequence

import numpy as np
from numpy.typing import NDArray

from janus_motus import excitation as ex
from janus_motus.rig.plant import FrfPlant

Array = NDArray[np.float64]
Complex = NDArray[np.complex128]


# --- Simultaneous multisines --------------------------------------------------


def interleaved(freqs: Array, n_axes: int, seed: int) -> list[Array]:
    """
    Split the lines among n_axes so no two axes share one: each run of
    n_axes neighbouring lines is dealt out in a random order. Every output's
    response to each input is then measured at that input's own lines, from
    one record.
    """

    rng = np.random.default_rng(seed)
    owner = np.empty(freqs.size, np.int_)
    for start in range(0, freqs.size, n_axes):
        block = rng.permutation(n_axes)
        owner[start : start + n_axes] = block[: min(n_axes, freqs.size - start)]

    return [freqs[owner == i] for i in range(n_axes)]


# --- Random noise -------------------------------------------------------------


def band_noise(
    n: int,
    sample_rate: float,
    f_lo: float,
    f_hi: float,
    slope_db_oct: float,
    seed: int,
) -> Array:
    """
    Gaussian noise of n samples, band-limited to [f_lo, f_hi] with a spectral
    slope (dB per octave from f_lo), peak 1. Not periodic.
    """

    rng = np.random.default_rng(seed)
    spectrum = np.fft.rfft(rng.standard_normal(n))
    freqs = np.fft.rfftfreq(n, 1.0 / sample_rate)
    inside = (freqs >= f_lo) & (freqs <= f_hi)
    weight = np.zeros_like(freqs)
    weight[inside] = (freqs[inside] / f_lo) ** (slope_db_oct / (20.0 * np.log10(2.0)))
    x = np.fft.irfft(spectrum * weight, n)

    return x / float(np.max(np.abs(x)))


# --- Moves --------------------------------------------------------------------

PROFILES = ("step", "scurve", "trapezoid")


def move_shape(profile: str, n: int) -> Array:
    """
    0 to 1 over n samples: a step (at once), an S-curve (minimum jerk) or a
    trapezoidal velocity (a quarter accelerating, half cruising, a quarter
    braking).
    """

    if profile == "step" or n <= 1:
        return np.ones(max(n, 1))
    t = np.arange(1, n + 1) / n
    if profile == "scurve":
        return 10 * t**3 - 15 * t**4 + 6 * t**5
    if profile == "trapezoid":
        # Velocity rises over 0.25, holds, falls from 0.75; peak v = 1/0.75.
        v = 1.0 / 0.75
        out = np.where(
            t < 0.25,
            0.5 * v / 0.25 * t**2,
            np.where(
                t < 0.75,
                0.5 * v * 0.25 + v * (t - 0.25),
                1.0 - 0.5 * v / 0.25 * (1.0 - t) ** 2,
            ),
        )
        return out
    raise ValueError(f"Unknown move profile {profile!r}; one of {PROFILES}")


def moves(
    sample_rate: float,
    low: float,
    high: float,
    count: int,
    seed: int,
    move_s: tuple[float, float] = (0.005, 0.4),
    dwell_s: tuple[float, float] = (0.15, 0.6),
    profiles: Sequence[str] = PROFILES,
) -> tuple[Array, list[dict[str, float | str]]]:
    """
    A sequence of 'count' point-to-point moves between random targets in
    [low, high] counts, each a random profile, move time (log-uniform in
    move_s; steps take none) and dwell, then back to zero. Returns the
    command and what each move was.
    """

    rng = np.random.default_rng(seed)
    pieces = [np.zeros(int(0.2 * sample_rate))]
    log: list[dict[str, float | str]] = []
    here = 0.0
    for i in range(count + 1):
        target = 0.0 if i == count else float(rng.uniform(low, high))
        profile = str(profiles[int(rng.integers(len(profiles)))])
        lo, hi = float(np.log(move_s[0])), float(np.log(move_s[1]))
        seconds = 0.0 if profile == "step" else float(np.exp(rng.uniform(lo, hi)))
        dwell = float(rng.uniform(*dwell_s))
        n = max(1, int(round(seconds * sample_rate)))
        pieces.append(here + (target - here) * move_shape(profile, n))
        pieces.append(np.full(int(round(dwell * sample_rate)), target))
        log.append({"profile": profile, "from": here, "to": target, "move_s": seconds})
        here = target
    pieces.append(np.zeros(1))

    return np.concatenate(pieces), log


# --- Slow sweep ---------------------------------------------------------------


def sweep(
    sample_rate: float, period_s: float, cycles: int, low: float, high: float
) -> Array:
    """
    A slow sine through the travel: up to 'high', down to 'low' (counts, low
    < 0 < high), 'cycles' times, from and back to zero.
    """

    n = int(round(period_s * sample_rate)) * cycles
    s = np.sin(2.0 * np.pi * np.arange(n) / (period_s * sample_rate))
    out = np.where(s >= 0.0, s * high, -s * low)

    return np.append(out, 0.0)


# --- Prediction ---------------------------------------------------------------


# The measured-response plant moved to janus_motus.rig.plant; the old name
# stays for existing callers.
Plant = FrfPlant


def scale_into(
    commands: dict[str, Array],
    predicted: dict[str, Array],
    limits_um: dict[str, tuple[float, float]],
) -> float:
    """
    The largest factor (at most 1) the commands can be scaled by so every
    axis's predicted motion stays within its (low, high) um limits.
    """

    factor = 1.0
    for axis, y in predicted.items():
        low, high = limits_um[axis]
        top, bottom = float(np.max(y)), float(np.min(y))
        if top > 0.0:
            factor = min(factor, high / top)
        if bottom < 0.0:
            factor = min(factor, low / bottom)

    return max(factor, 0.0)


def table(samples: Array) -> list[str]:
    """
    A command as PGEN's table: whole counts, ending on zero.
    """

    out = np.round(np.asarray(samples, np.float64)).astype(np.int64)
    if out[-1] != 0:
        out = np.append(out, 0)
    return [str(int(v)) for v in out]


def fade_ends(samples: Array, n_fade: int) -> Array:
    return ex.tapered(samples, n_fade)
