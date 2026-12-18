"""
The demonstration paths: the planar spiral (about the rest, and over the
stage's trimmed travel), the tilted conical helix, their timing and smooth
ends, and their use as a session item.
"""

from __future__ import annotations

import json
import math
from pathlib import Path

import numpy as np
import pytest

from janus_motus.closed_run import move_problems
from janus_motus.session import Item, SessionConfig, item_cases
from janus_motus.shapes import build
from rigs import deltabot

RATE = 10_000.0
SPIRAL = {"shape": "spiral", "winds": 10, "radius_um": 25, "peak_speed_um_s": 1000}


def _speed(m: np.ndarray) -> np.ndarray:
    return np.linalg.norm(np.diff(m, axis=0), axis=1) * RATE


def test_a_spiral_winds_out_and_back_in_at_its_peak_speed():
    s = build(SPIRAL, deltabot(), RATE)
    path = s.motion_um[s.scored]
    r = np.hypot(path[:, 0], path[:, 1])
    assert r.max() == pytest.approx(25.0, rel=1e-3) and r[0] < 1e-6 and r[-1] < 1e-3
    # 20 turns: the angle advances 40 pi.
    theta = np.unwrap(np.arctan2(path[1:, 1], path[1:, 0]))
    assert abs(theta[-1] - theta[0]) == pytest.approx(40 * math.pi, rel=0.01)
    assert _speed(s.motion_um).max() == pytest.approx(1000.0, rel=0.01)
    assert not s.motion_um[:, 2].any()
    # It starts at the rest, so there is no lead-in: the shape follows the hold.
    assert s.scored.start == round(0.2 * RATE)


def test_the_x_projection_has_a_smooth_envelope():
    s = build(SPIRAL, deltabot(), RATE)
    x = s.motion_um[s.scored, 0]
    third = len(x) // 3
    # Small at both ends, the full radius in the middle (Bessel-like).
    assert np.abs(x[: third // 4]).max() < 5 and np.abs(x[-third // 4 :]).max() < 5
    assert np.abs(x[third : 2 * third]).max() > 20


def test_a_stage_spiral_fills_the_trimmed_travel_and_is_led_in():
    rig = deltabot()
    spec = {"shape": "spiral", "winds": 10, "span": "stage", "edge_fraction": 0.2,
            "peak_speed_um_s": 5000}  # fmt: skip
    s = build(spec, rig, RATE)
    path = s.motion_um[s.scored]
    for i, axis in enumerate(("x", "y")):
        lo, hi = rig.axis(axis).stops_um  # type: ignore[misc]
        trim = 0.2 * (hi - lo)
        # The widest turn reaches each edge to within a fraction of a turn's
        # envelope (0.3% of the radius).
        half = (hi - lo) / 2 - trim
        assert path[:, i].min() == pytest.approx(lo + trim, abs=0.005 * half)
        assert path[:, i].max() == pytest.approx(hi - trim, abs=0.005 * half)
        assert (
            path[:, i].min() >= lo + trim - 1e-6
            and path[:, i].max() <= hi - trim + 1e-6
        )
    # Centred mid-travel, off the rest: a lead-in and a lead-out join them.
    assert np.linalg.norm(path[0]) > 100 and s.scored.start > round(0.2 * RATE) * 2
    assert np.abs(s.motion_um[0]).max() == 0 and np.abs(s.motion_um[-1]).max() == 0
    assert move_problems(rig, ["x", "y", "z"], s.motion_um) == []
    # No step anywhere in what the stage is asked.
    assert _speed(s.motion_um).max() <= 5000 * 1.01


def test_a_tilted_cone_moves_every_axis_and_narrows_to_its_apex():
    spec = {"shape": "cone", "winds": 20, "base_radius_um": 100, "height_um": 150,
            "tilt_deg": 30, "peak_speed_um_s": 2000}  # fmt: skip
    s = build(spec, deltabot(), RATE)
    path = s.motion_um[s.scored]
    assert all(np.ptp(path[:, i]) > 50 for i in range(3))
    # Base rim to apex: the start is 100 µm from the (base-centred) rest,
    # the end at the apex, 150 µm away.
    assert np.linalg.norm(path[0]) == pytest.approx(100.0, rel=1e-3)
    assert np.linalg.norm(path[-1]) == pytest.approx(150.0, rel=1e-3)
    assert _speed(s.motion_um).max() <= 2000 * 1.01


def test_a_shape_item_projects_onto_its_axes(tmp_path: Path):
    cfg = SessionConfig(
        name="s", rig=deltabot(), out_dir=tmp_path, ck3m=None, repeats=1,
        items=(Item("sx", "shape", axes=("x",), shape=SPIRAL),),
    )  # fmt: skip
    (case,) = item_cases(cfg, cfg.items[0])
    assert np.abs(case.motion_um[:, 0]).max() == pytest.approx(25, rel=1e-3)
    assert not case.motion_um[:, 1:].any()
    with pytest.raises(ValueError, match="not one of"):
        build({"shape": "torus"}, deltabot(), RATE)


CONE_CV = {"shape": "cone", "winds": 20, "base_radius_um": 100, "top_radius_um": 25,
           "height_um": 150, "tilt_deg": 30, "timing": "constant",
           "max_accel_m_s2": 1.0}  # fmt: skip


@pytest.mark.parametrize("speed", [500.0, 1500.0, 3000.0])
def test_a_constant_speed_cone_holds_its_speed_within_its_acceleration(speed):
    s = build({**CONE_CV, "speed_um_s": speed}, deltabot(), RATE)
    v = _speed(s.motion_um[s.scored])
    assert np.median(v) == pytest.approx(speed, rel=0.01)
    assert s.info["at_set_speed"] > 0.98 and v.max() <= speed * 1.01
    acc = np.linalg.norm(np.diff(s.motion_um, 2, axis=0), axis=1) * RATE**2 / 1e6
    assert acc.max() <= 1.0  # m/s^2, the whole reference: no step anywhere
    # A frustum: it ends on the 25 µm top rim, 150 µm up the axis.
    end = s.motion_um[s.scored][-1]
    assert np.linalg.norm(end) == pytest.approx(math.hypot(150, 25), rel=1e-3)


def test_constant_speed_takes_longer_on_the_larger_winds():
    spec = {"shape": "spiral", "winds": 10, "radius_um": 25, "timing": "constant",
            "speed_um_s": 1000, "max_accel_m_s2": 1.0}  # fmt: skip
    s = build(spec, deltabot(), RATE)
    path = s.motion_um[s.scored]
    r = np.hypot(path[:, 0], path[:, 1])
    # Constant speed: time spent grows with the radius (the outer third of the
    # radius takes far longer than the inner third).
    assert np.sum(r > 2 * 25 / 3) > 3 * np.sum(r < 25 / 3)
    with pytest.raises(ValueError, match="timing"):
        build({**SPIRAL, "timing": "warp"}, deltabot(), RATE)


@pytest.mark.parametrize("direction", ["+x", "-x", "+y", "-y", "+z", "-z"])
def test_a_line_runs_one_way_at_constant_speed_centred_on_rest(direction):
    spec = {"shape": "line", "direction": direction, "length_um": 1200,
            "timing": "constant", "speed_um_s": 1500,
            "max_accel_m_s2": 1.0}  # fmt: skip
    s = build(spec, deltabot(), RATE)
    path = s.motion_um[s.scored]
    i = "xyz".index(direction[1])
    sign = 1 if direction[0] == "+" else -1
    assert path[0, i] == pytest.approx(-600 * sign, abs=1e-6)
    assert path[-1, i] == pytest.approx(600 * sign, abs=1e-6)
    assert not np.delete(path, i, axis=1).any()  # one axis only
    step = np.diff(path[:, i])
    assert np.all(sign * step >= -1e-9)  # one way: never back
    assert np.median(_speed(path)) == pytest.approx(1500, rel=0.01)
    with pytest.raises(ValueError, match="direction"):
        build({**spec, "direction": "x+"}, deltabot(), RATE)


def test_a_flat_disk_in_xz_never_moves_y():
    spec = {"shape": "cone", "plane": "xz", "winds": 20, "base_radius_um": 100,
            "top_radius_um": 25, "height_um": 0, "timing": "constant",
            "speed_um_s": 1500, "max_accel_m_s2": 1.0}  # fmt: skip
    s = build(spec, deltabot(), RATE)
    assert not s.motion_um[:, 1].any()
    path = s.motion_um[s.scored]
    r = np.hypot(path[:, 0], path[:, 2])
    assert r.max() == pytest.approx(100, rel=0.01) and r[-1] == pytest.approx(
        25, rel=0.01
    )


@pytest.mark.parametrize("shape", ["drift", "arcs"])
@pytest.mark.parametrize("direction", ["+x-z", "-x+z"])
def test_drift_and_arcs_score_only_motion_in_their_quadrant(shape, direction):
    spec = {"shape": shape, "plane": "xz", "direction": direction,
            "timing": "constant", "speed_um_s": 1500,
            "max_accel_m_s2": 1.0}  # fmt: skip
    s = build(spec, deltabot(), RATE)
    sx, sz = (1, -1) if direction == "+x-z" else (-1, 1)
    for a, b in s.spans():
        v = np.diff(s.motion_um[a:b], axis=0) * RATE
        assert np.all(sx * v[:, 0] >= -1e-3) and np.all(sz * v[:, 2] >= -1e-3)
    assert not s.motion_um[:, 1].any()  # y never moves
    if shape == "arcs":
        # Ten scored arcs; the hops between them (the other way) unscored.
        assert len(s.spans()) == 10
        hop = s.motion_um[s.spans()[0][1] : s.spans()[1][0]]
        assert np.any(sx * np.diff(hop[:, 0]) < 0)
    with pytest.raises(ValueError, match="direction"):
        build({**spec, "direction": "+x"}, deltabot(), RATE)


def test_scored_samples_take_one_or_several_stretches():
    from janus_motus.run_report import scored_samples

    assert scored_samples([2, 5]).tolist() == [3, 4, 5]
    assert scored_samples([[2, 4], [10, 12]]).tolist() == [3, 4, 11, 12]


def test_a_suite_case_replays_its_geometry_at_constant_speed(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
):
    # A drawn case: a 20 um circle in xy, once round in its 1 s, then a tail.
    t = np.linspace(0.0, 1.5, 15_000, endpoint=False)
    circle = np.stack(
        [20.0 * np.sin(2 * math.pi * t), 20.0 * (1 - np.cos(2 * math.pi * t)), 0 * t],
        axis=1,
    )
    refs = tmp_path / "ctrl" / "references"
    refs.mkdir(parents=True)
    meta = {"families": ["helix"], "rate_hz": 10_000.0, "case_seconds": 1.0}
    np.savez(
        refs / "suite_rest.npz",
        meta=json.dumps(meta),
        helix=(circle[None] * 1000).astype(np.float32),
    )
    monkeypatch.setattr("janus_motus.nn_shadow.CONTROLLERS", tmp_path)
    spec = {
        "shape": "suite",
        "controller": "ctrl",
        "family": "helix",
        "row": 0,
        "timing": "constant",
        "speed_um_s": 25.0,
        "max_accel_m_s2": 0.001,
    }
    s = build(spec, deltabot(), 10_000.0)
    shape = s.motion_um[s.scored]
    assert s.info["length_um"] == pytest.approx(2 * math.pi * 20.0, rel=1e-3)
    # Once round the circle, at 25 um/s: the path's length over the speed.
    assert len(shape) / 1e4 == pytest.approx(2 * math.pi * 20.0 / 25.0, rel=0.05)
    assert np.abs(np.hypot(shape[:, 0], shape[:, 1] - 20.0) - 20.0).max() < 0.05
    speed = np.linalg.norm(np.diff(shape, axis=0), axis=1) * 1e4
    assert speed.max() == pytest.approx(25.0, rel=0.01)
    # max_length_um keeps only the start of the path.
    half = build({**spec, "max_length_um": math.pi * 20.0}, deltabot(), 10_000.0)
    assert half.info["length_um"] == pytest.approx(math.pi * 20.0, rel=0.01)
