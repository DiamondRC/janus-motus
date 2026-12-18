"""
Demonstration paths: planar spirals and a conical helix, as references in µm
from the stage's rest, one row per tick.

Planar spiral: 'winds' turns out from its centre and (out_and_in) as many
back in, the radius following sin(pi p) over the path's progress p, so it
grows from zero, peaks at the edge and shrinks back smoothly; each axis's
projection is then an oscillation inside a smooth envelope (Bessel-like),
not a plain sinusoid. Its size: a radius about the rest, or 'stage': the
middle of each in-plane axis's measured travel, edge_fraction trimmed from
each end (an ellipse when the axes' travel differs, centred mid-travel).

Cone: a helix on a cone's surface, 'winds' turns from the base rim
(base_radius_um) up height_um to the apex, or to a top rim (top_radius_um,
a frustum: no speed can be held around a point), the cone's axis tilted by
tilt_deg from z towards azimuth_deg so every axis moves; the base centred
on the rest. With 'plane' (e.g. "xz") the circles lie in that plane, the
height along the remaining axis, untilted; height 0 makes it a flat disk.

Line: a straight pass along 'direction' (+x .. -z), length_um long and
centred on the rest; with constant timing, a constant speed in one
direction, led in from the rest and back to it.

Timing, 'timing':
  - "min_jerk" (default): the progress p follows a minimum-jerk profile over
    the shape, so it starts and ends at rest with no velocity or
    acceleration step; the duration is set so the peak speed along the path
    is peak_speed_um_s. The speed then varies along the path.
  - "constant": the path is run at speed_um_s along its length, so larger
    winds take longer. Where a turn is too tight to take at that speed
    within max_accel_m_s2 (v^2/r: a spiral's centre, a cone's apex) the
    speed drops to sqrt(a r) there, and it ramps up from rest and down to
    rest at max_accel_m_s2; the result is smoothed over smooth_ms so the
    acceleration has no steps. info reports how much of the shape runs at
    the set speed. Where the shape
does not start or end at the rest, a minimum-jerk move (peak lead_speed_um_s)
joins them, with HOLD_S held either side. Only the shape itself is scored.
"""

from __future__ import annotations

import math
import re
from collections.abc import Mapping
from dataclasses import dataclass
from typing import Any

import numpy as np

from janus_motus.rig import RigSpec

HOLD_S = 0.2
AXES = ("x", "y", "z")
SHAPES = ("spiral", "cone", "line", "drift", "arcs", "suite")
# Samples used to find a shape's peak speed at a unit duration.
PROBE = 200_000


def min_jerk(s: np.ndarray) -> np.ndarray:
    s = np.clip(s, 0.0, 1.0)
    return s**3 * (10.0 - 15.0 * s + 6.0 * s * s)


@dataclass(frozen=True)
class Shape:
    """A built shape: the whole reference and which rows are the shape."""

    motion_um: np.ndarray  # [N, 3]
    scored: slice  # from the first scored row to the last
    info: dict[str, float]
    # The scored stretches, (first row, end row) each: one for most shapes;
    # arcs score each arc and not the hops between them.
    segments: tuple[tuple[int, int], ...] = ()

    def spans(self) -> tuple[tuple[int, int], ...]:
        return self.segments or ((self.scored.start, self.scored.stop),)


def _geometry(spec: Mapping[str, Any], rig: RigSpec):  # type: ignore[no-untyped-def]
    """
    p in [0, 1] -> [n, 3] µm from rest, and a description.
    """

    kind = spec["shape"]
    if kind == "spiral":
        plane = str(spec.get("plane", "xy"))
        a, b = (AXES.index(plane[0]), AXES.index(plane[1]))
        winds = float(spec.get("winds", 10))
        out_and_in = bool(spec.get("out_and_in", True))
        if spec.get("span") == "stage":
            edge = float(spec.get("edge_fraction", 0.2))
            centre = np.zeros(3)
            radii = np.zeros(3)
            for i in (a, b):
                stops = rig.axis(AXES[i]).stops_um
                if stops is None:
                    raise ValueError(f"{AXES[i]} has no stops_um: 'stage' needs them")
                lo, hi = stops
                trim = edge * (hi - lo)
                centre[i] = (lo + hi) / 2.0
                radii[i] = (hi - lo) / 2.0 - trim
        else:
            r = float(spec["radius_um"])
            centre = np.zeros(3)
            radii = np.zeros(3)
            radii[a] = radii[b] = r
        turns = winds * (2.0 if out_and_in else 1.0)

        def path(p: np.ndarray) -> np.ndarray:
            env = np.sin(math.pi * p) if out_and_in else p
            th = 2.0 * math.pi * turns * p
            out = np.tile(centre, (len(p), 1))
            out[:, a] += radii[a] * env * np.cos(th)
            out[:, b] += radii[b] * env * np.sin(th)
            return out

        info = {
            "winds": winds,
            "turns": turns,
            "radius_a_um": float(radii[a]),
            "radius_b_um": float(radii[b]),
            "centre_a_um": float(centre[a]),
            "centre_b_um": float(centre[b]),
        }
        return path, info

    if kind == "cone":
        winds = float(spec.get("winds", 20))
        base = float(spec["base_radius_um"])
        top = float(spec.get("top_radius_um", 0.0))  # 0: to the apex
        height = float(spec["height_um"])
        plane = spec.get("plane")
        tilt = math.radians(float(spec.get("tilt_deg", 0.0 if plane else 30.0)))
        azim = math.radians(float(spec.get("azimuth_deg", 0.0)))
        # Rotate the cone's axis from z by 'tilt' towards 'azim' (about the
        # horizontal axis perpendicular to azim).
        u = np.array([-math.sin(azim), math.cos(azim), 0.0])
        k = np.array(
            [[0, -u[2], u[1]], [u[2], 0, -u[0]], [-u[1], u[0], 0]], dtype=float
        )
        rot = np.eye(3) + math.sin(tilt) * k + (1 - math.cos(tilt)) * (k @ k)

        if plane:
            # The circles in 'plane' (e.g. "xz": x and z), the height along the
            # remaining axis; height 0 flattens it to a disk in the plane.
            a, b = AXES.index(str(plane)[0]), AXES.index(str(plane)[1])
            normal = ({0, 1, 2} - {a, b}).pop()
            rot = np.zeros((3, 3))
            rot[a, 0] = rot[b, 1] = rot[normal, 2] = 1.0

        def path(p: np.ndarray) -> np.ndarray:
            r = base + (top - base) * p
            th = 2.0 * math.pi * winds * p
            local = np.stack([r * np.cos(th), r * np.sin(th), height * p], axis=1)
            return local @ rot.T

        info = {
            "winds": winds,
            "base_radius_um": base,
            "top_radius_um": top,
            "height_um": height,
            "tilt_deg": math.degrees(tilt),
        }
        return path, info

    if kind == "line":
        # Centred on the rest: from -length/2 to +length/2 along 'direction'
        # (an axis with a sign, "+x" .. "-z"), so either sign stays in the
        # same span.
        direction = str(spec["direction"])
        if len(direction) != 2 or direction[0] not in "+-" or direction[1] not in AXES:
            raise ValueError(f"direction {direction!r} is not one of +x .. -z")
        unit = np.zeros(3)
        unit[AXES.index(direction[1])] = 1.0 if direction[0] == "+" else -1.0
        length = float(spec["length_um"])

        def path(p: np.ndarray) -> np.ndarray:
            return (length * (np.asarray(p)[:, None] - 0.5)) * unit

        return path, {"length_um": length, "direction_sign": float(unit.sum())}

    if kind == "suite":
        return _suite_path(spec)

    raise ValueError(f"shape {kind!r} is not one of {SHAPES}")


def _suite_path(spec: Mapping[str, Any]):  # type: ignore[no-untyped-def]
    """
    One case of the controller evaluation suite (nn_suite.py) as a shape:
    its drawn path (case_seconds of it, from rest), through a cubic spline
    over its own time, so another timing (constant: speed_um_s along it)
    can replay its geometry. max_length_um keeps only the path's first that
    many µm.
    """

    import json

    from scipy.interpolate import CubicSpline

    from janus_motus.nn_shadow import CONTROLLERS

    controller = str(spec["controller"])
    refs = (
        CONTROLLERS
        / controller
        / "references"
        / str(spec.get("references", "suite_rest.npz"))
    )
    data = np.load(refs)
    meta = json.loads(str(data["meta"]))
    family, row = str(spec["family"]), int(spec["row"])
    if family not in meta["families"]:
        raise ValueError(f"no family {family!r} in {refs}")
    steps = round(float(meta.get("case_seconds", 1.0)) * float(meta["rate_hz"]))
    pts = data[family][row][:steps].astype(np.float64) / 1000.0
    pts = pts - pts[0]  # anchored at rest: its first row is (nearly) zero
    length = np.concatenate(
        [[0.0], np.cumsum(np.linalg.norm(np.diff(pts, axis=0), axis=1))]
    )
    full = float(length[-1])
    cap = spec.get("max_length_um")
    if cap is not None and full > float(cap):
        pts = pts[: int(np.searchsorted(length, float(cap))) + 1]
    spline = CubicSpline(np.linspace(0.0, 1.0, len(pts)), pts, axis=0)

    def path(p: np.ndarray) -> np.ndarray:
        return spline(np.clip(np.asarray(p, dtype=np.float64), 0.0, 1.0))

    kept = float(np.linalg.norm(np.diff(pts, axis=0), axis=1).sum())
    return path, {"row": float(row), "length_um": kept, "drawn_length_um": full}


def _plane(spec: Mapping[str, Any]) -> tuple[int, int]:
    plane = str(spec.get("plane", "xz"))
    return AXES.index(plane[0]), AXES.index(plane[1])


def _signs(direction: str) -> tuple[float, float]:
    """'+x-z' -> (+1, -1): the drift's sign on the plane's two axes."""

    hit = re.fullmatch(r"([+-])[xyz]([+-])[xyz]", direction)
    if not hit:
        raise ValueError(f"direction {direction!r} is not like '+x-z'")
    return (1.0 if hit.group(1) == "+" else -1.0), (
        1.0 if hit.group(2) == "+" else -1.0
    )


def _drift(spec: Mapping[str, Any], rate_hz: float):  # type: ignore[no-untyped-def]
    """
    Circles drifting along the plane's diagonal: path(p) and info. The
    circle's radius is 'wave' (< 1) of the drift per radian over sqrt(2), so
    the velocity never leaves the drift's quadrant: the loops become waves.
    """

    a, b = _plane(spec)
    sa, sb = _signs(str(spec["direction"]))
    length = float(spec.get("length_um", 1200.0))
    winds = float(spec.get("winds", 10))
    wave = float(spec.get("wave", 0.6))
    if not 0 < wave < 1:
        raise ValueError("wave must be in (0, 1): at 1 the waves become cusps")
    per_radian = length / (2.0 * math.pi * winds)
    radius = wave * per_radian / math.sqrt(2.0)
    unit = np.zeros(3)
    unit[a], unit[b] = sa / math.sqrt(2.0), sb / math.sqrt(2.0)

    def path(p: np.ndarray) -> np.ndarray:
        th = 2.0 * math.pi * winds * p
        out = (length * (p[:, None] - 0.5)) * unit
        # Turning so each axis's circle velocity opposes its drift's least
        # where the drift is: (cos - 1, sin) in the drift's own signs.
        out[:, a] += sa * radius * (np.sin(th))
        out[:, b] += sb * radius * (1.0 - np.cos(th))
        return out

    return path, {
        "length_um": length,
        "winds": winds,
        "radius_um": radius,
        "wave": wave,
    }


def _arcs(spec: Mapping[str, Any], rate_hz: float) -> Shape:
    """
    Quarter arcs of growing radius, each run at constant speed one way (the
    quarter of a wind moving in 'direction', e.g. '+x-z') and scored, each
    followed by a hold and an unscored minimum-jerk hop to the next arc's
    start. Centred on the rest.
    """

    a, b = _plane(spec)
    sa, sb = _signs(str(spec["direction"]))
    n = int(spec.get("arcs", 10))
    r0 = float(spec.get("first_radius_um", 50.0))
    r1 = float(spec.get("last_radius_um", 250.0))
    speed = float(spec["speed_um_s"])
    accel = float(spec.get("max_accel_m_s2", 1.0)) * 1e6
    smooth = float(spec.get("smooth_ms", 10.0)) / 1000.0
    lead_speed = float(spec.get("lead_speed_um_s", 500.0))
    gap = np.zeros((round(float(spec.get("hop_hold_s", 0.1)) * rate_hz), 3))

    def arc(r: float):  # type: ignore[no-untyped-def]
        # The quarter of the circle about the rest whose tangent has the
        # signs (sa, sb): from (-sa r, 0) to (0, sb r) on the plane's axes,
        # e.g. +x-z: from (-r, 0) to (0, -r).
        def path(p: np.ndarray) -> np.ndarray:
            th = 0.5 * math.pi * p
            out = np.zeros((len(p), 3))
            out[:, a] = -sa * r * np.cos(th)
            out[:, b] = sb * r * np.sin(th)
            return out

        return path

    radii = np.linspace(r0, r1, n)
    hold = np.zeros((round(HOLD_S * rate_hz), 3))
    parts: list[np.ndarray] = [hold]
    rows = len(hold)
    segments: list[tuple[int, int]] = []
    here = np.zeros(3)
    for r in radii:
        seg = constant_speed(arc(float(r)), speed, accel, rate_hz, smooth)
        hop = _lead(here, seg[0], lead_speed, rate_hz)
        settle = np.tile(seg[0], (len(gap), 1))
        parts += [hop, settle]
        rows += len(hop) + len(settle)
        parts.append(seg)
        segments.append((rows, rows + len(seg)))
        rows += len(seg)
        here = seg[-1]
        parts.append(np.tile(here, (len(gap), 1)))
        rows += len(gap)
    parts += [_lead(here, np.zeros(3), lead_speed, rate_hz), hold]
    motion = np.vstack(parts)
    scored = sum(e - s for s, e in segments)
    info = {
        "arcs": float(n),
        "first_radius_um": r0,
        "last_radius_um": r1,
        "peak_speed_um_s": speed,
        "timing": "constant",
        "scored_seconds": scored / rate_hz,
        "total_seconds": len(motion) / rate_hz,
    }
    return Shape(motion, slice(segments[0][0], segments[-1][1]), info, tuple(segments))


def _lead(a: np.ndarray, b: np.ndarray, speed: float, rate_hz: float) -> np.ndarray:
    """A minimum-jerk move from a to b (rows 1..n), peak 'speed'."""

    dist = float(np.linalg.norm(b - a))
    if dist < 1e-9:
        return np.zeros((0, 3))
    seconds = 1.875 * dist / speed
    n = max(2, int(math.ceil(seconds * rate_hz)))
    s = min_jerk(np.arange(1, n + 1) / n)
    return a + (b - a) * s[:, None]


# Points along a path when planning its constant-speed timing.
DENSE = 400_000


def constant_speed(
    path: Any, speed: float, accel_um_s2: float, rate_hz: float, smooth_s: float
) -> np.ndarray:
    """
    The path sampled at 'rate_hz' at 'speed' along it (module docstring),
    [n, 3] µm.
    """

    p = np.linspace(0.0, 1.0, DENSE)
    pts = path(p)
    seg = np.linalg.norm(np.diff(pts, axis=0), axis=1)
    s = np.concatenate([[0.0], np.cumsum(seg)])
    d1 = np.gradient(pts, p, axis=0)
    d2 = np.gradient(d1, p, axis=0)
    norm1 = np.linalg.norm(d1, axis=1)
    kappa = np.linalg.norm(np.cross(d1, d2), axis=1) / np.maximum(norm1**3, 1e-30)
    v = np.minimum(speed, np.sqrt(accel_um_s2 / np.maximum(kappa, 1e-12)))
    # From rest, to rest, within the acceleration limit along the path.
    v[0] = v[-1] = 0.0
    for i in range(1, len(v)):
        v[i] = min(v[i], math.sqrt(v[i - 1] ** 2 + 2.0 * accel_um_s2 * seg[i - 1]))
    for i in range(len(v) - 2, -1, -1):
        v[i] = min(v[i], math.sqrt(v[i + 1] ** 2 + 2.0 * accel_um_s2 * seg[i]))
    mean_v = np.maximum((v[1:] + v[:-1]) / 2.0, 1e-9)
    t = np.concatenate([[0.0], np.cumsum(seg / mean_v)])
    n = max(2, int(math.ceil(t[-1] * rate_hz)) + 1)
    tk = np.linspace(0.0, t[-1], n)
    out = path(np.interp(np.interp(tk, t, s), s, p))
    width = max(1, int(round(smooth_s * rate_hz)))
    if width > 1:
        # Held at each end for the window's width, and kept: the smoothing
        # spreads the start and the stop into them, so the shape leaves and
        # reaches rest with no step in velocity.
        w = np.hanning(width + 2)[1:-1]
        w /= w.sum()
        padded = np.vstack(
            [np.repeat(out[:1], width, 0), out, np.repeat(out[-1:], width, 0)]
        )
        out = np.stack(
            [np.convolve(padded[:, i], w, mode="same") for i in range(3)], axis=1
        )
        # 'same' at the very ends averages in zeros: those rows are the held
        # ends exactly.
        half = width // 2 + 1
        out[:half] = padded[0]
        out[-half:] = padded[-1]
    return out


AXES = ("x", "y", "z")


def multisine_lines(spec: Mapping[str, Any]) -> tuple[float, list[float]]:
    """
    An inject spec's period (s) and its lines (Hz, whole multiples of
    1/period; with odd_only, odd multiples: a 0.2 s period then puts lines
    at 45, 55, 65 Hz..., clear of the mains harmonics, every 50 Hz).
    """

    period = float(spec.get("period_s", 0.1))
    lo = float(spec.get("f_lo_hz", 40.0))
    hi = float(spec.get("f_hi_hz", 400.0))
    k0 = max(1, math.ceil(lo * period - 1e-9))
    k1 = math.floor(hi * period + 1e-9)
    ks = [k for k in range(k0, k1 + 1) if not spec.get("odd_only") or k % 2]
    if not ks:
        raise ValueError(f"no multisine lines between {lo:g} and {hi:g} Hz")
    return period, [k / period for k in ks]


def injection(info: Mapping[str, Any], n: int, rate_hz: float) -> np.ndarray:
    """
    The injected multisine (nm) at rows 0..n-1 of an inject shape (its info
    'inject': lines, amplitudes, phases, and the ramp in and out).
    """

    t = np.arange(n) / rate_hz
    f = np.asarray(info["lines_hz"])[:, None]
    amp = np.asarray(info["amp_nm"])[:, None]
    ph = np.asarray(info["phase_rad"])[:, None]
    sig = (amp * np.sin(2 * math.pi * f * t[None, :] + ph)).sum(0)
    ramp = int(info["ramp_rows"])
    env = np.ones(n)
    if ramp > 0:
        w = 0.5 - 0.5 * np.cos(np.linspace(0.0, math.pi, ramp))
        env[:ramp] = w
        env[n - ramp :] = w[::-1]
    return sig * env


def _inject(spec: Mapping[str, Any], rate_hz: float) -> Shape:
    """
    Closed-loop injection: constant-speed
    passes back and forth along 'axis' (or a hold at rest, speed 0), with a
    periodic random-phase multisine added to 'inject_axis' throughout. The
    scored windows are the passes at speed (after 'settle_s'), tagged + or -
    by direction; each holds whole periods' worth of the multisine for the
    loop's response at each line.
    """

    axis = AXES.index(str(spec["axis"]))
    inject_axis = AXES.index(str(spec["inject_axis"]))
    speed = float(spec.get("speed_um_s", 0.0))
    duration = float(spec.get("duration_s", 15.0))
    settle = round(float(spec.get("settle_s", 0.03)) * rate_hz)
    period, lines = multisine_lines(spec)
    if abs(period * rate_hz - round(period * rate_hz)) > 1e-6:
        raise ValueError("period_s must be a whole number of ticks")
    rms = float(spec.get("inject_rms_nm", 200.0))
    rng = np.random.default_rng(int(spec.get("seed", 1)))
    phases = rng.uniform(0.0, 2 * math.pi, len(lines))
    amp = rms * math.sqrt(2.0 / len(lines))
    hold = np.zeros((round(HOLD_S * rate_hz), 3))
    parts: list[np.ndarray] = [hold]
    windows: list[tuple[int, int, str]] = []
    if speed <= 0:
        body = np.zeros((round(duration * rate_hz), 3))
        parts.append(body)
        windows.append((len(hold) + settle, len(hold) + len(body), "rest"))
    else:
        half = float(spec.get("length_um", 1200.0)) / 2.0
        a = np.zeros(3)
        b = np.zeros(3)
        a[axis], b[axis] = -half, half
        accel = float(spec.get("max_accel_m_s2", 1.0)) * 1e6
        smooth = float(spec.get("smooth_ms", 10.0)) / 1000.0
        fwd = constant_speed(
            lambda p: a + (b - a) * np.asarray(p)[:, None],
            speed,
            accel,
            rate_hz,
            smooth,
        )
        v = np.abs(np.gradient(fwd[:, axis])) * rate_hz
        at = np.flatnonzero(v >= 0.98 * speed)
        if len(at) == 0:
            raise ValueError(f"the pass never reaches {speed:g} um/s: lengthen it")
        i0, i1 = int(at[0]) + settle, int(at[-1]) + 1
        lead = float(spec.get("lead_speed_um_s", 500.0))
        parts.append(_lead(np.zeros(3), a, lead, rate_hz))
        row = first = sum(len(x) for x in parts)
        sign = "+"
        # 'duration_s' of passes (from the first; ending on a - pass, back at
        # the start, so + and - are balanced).
        while row - first < duration * rate_hz or sign == "-":
            piece = fwd if sign == "+" else fwd[::-1]
            if sign == "+":
                windows.append((row + i0, row + i1, "+"))
            else:
                n = len(fwd)
                windows.append((row + n - i1 + settle, row + n - i0 + settle, "-"))
            parts.append(piece)
            row += len(piece)
            sign = "-" if sign == "+" else "+"
        parts.append(_lead(a, np.zeros(3), lead, rate_hz))
    parts.append(hold)
    motion = np.vstack(parts)
    info: dict[str, Any] = {
        "axis": AXES[axis],
        "speed_um_s": speed,
        "inject_axis": AXES[inject_axis],
        "period_s": period,
        "lines_hz": lines,
        "amp_nm": [amp] * len(lines),
        "phase_rad": phases.tolist(),
        "rms_nm": rms,
        "ramp_rows": len(hold) // 2,
        "windows": [list(w) for w in windows],
    }
    motion[:, inject_axis] += injection(info, len(motion), rate_hz) / 1000.0
    spans = tuple((w[0], w[1]) for w in windows)
    return Shape(
        motion,
        slice(spans[0][0], spans[-1][1]),
        {"inject": info, "total_seconds": len(motion) / rate_hz},  # type: ignore[dict-item]
        spans,
    )


def build(spec: Mapping[str, Any], rig: RigSpec, rate_hz: float) -> Shape:
    """
    The reference (module docstring) for 'spec' at 'rate_hz'.
    """

    if spec["shape"] == "arcs":
        return _arcs(spec, rate_hz)
    if spec["shape"] == "inject":
        return _inject(spec, rate_hz)
    if spec["shape"] == "drift":
        path, info = _drift(spec, rate_hz)
    else:
        path, info = _geometry(spec, rig)
    lead_speed = float(spec.get("lead_speed_um_s", 500.0))
    timing = str(spec.get("timing", "min_jerk"))
    if timing == "constant":
        peak = float(spec["speed_um_s"])
        accel = float(spec.get("max_accel_m_s2", 0.2)) * 1e6
        smooth = float(spec.get("smooth_ms", 10.0)) / 1000.0
        shape = constant_speed(path, peak, accel, rate_hz, smooth)
        n = len(shape)
        speed = np.linalg.norm(np.diff(shape, axis=0), axis=1) * rate_hz
        info["at_set_speed"] = float(np.mean(speed >= 0.95 * peak))
        info["max_accel_m_s2"] = accel / 1e6
    elif timing == "min_jerk":
        peak = float(spec.get("peak_speed_um_s", 1000.0))
        # The peak speed at a unit duration; speed scales as 1 / duration.
        p = min_jerk(np.linspace(0.0, 1.0, PROBE))
        probe = path(p)
        unit_peak = float(
            np.linalg.norm(np.diff(probe, axis=0), axis=1).max() * (PROBE - 1)
        )
        seconds = unit_peak / peak
        n = max(2, int(math.ceil(seconds * rate_hz)))
        shape = path(min_jerk(np.linspace(0.0, 1.0, n)))
    else:
        raise ValueError(f"timing {timing!r} is not min_jerk or constant")

    hold = np.zeros((round(HOLD_S * rate_hz), 3))
    rest = np.zeros(3)
    lead_in = _lead(rest, shape[0], lead_speed, rate_hz)
    lead_out = _lead(shape[-1], rest, lead_speed, rate_hz)
    start_hold = np.tile(shape[0], (len(hold), 1)) if len(lead_in) else np.zeros((0, 3))
    end_hold = np.tile(shape[-1], (len(hold), 1)) if len(lead_out) else np.zeros((0, 3))
    parts = [hold, lead_in, start_hold, shape, end_hold, lead_out, hold]
    first = sum(len(x) for x in parts[:3])
    motion = np.vstack(parts)
    info = {
        **info,
        "shape_seconds": n / rate_hz,
        "total_seconds": len(motion) / rate_hz,
        "peak_speed_um_s": peak,
        "timing": timing,
        "span_x_um": float(np.ptp(shape[:, 0])),
        "span_y_um": float(np.ptp(shape[:, 1])),
        "span_z_um": float(np.ptp(shape[:, 2])),
    }
    return Shape(motion, slice(first, first + n), info)
