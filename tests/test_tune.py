"""
janus-motus tune: the gain space, the PID's linear loop, the objective and
the optimiser (ported from bayesian_pid; its toy-problem checks kept).
"""

from __future__ import annotations

import json
from pathlib import Path

import numpy as np
import pytest

from janus_motus.pid_model import ServoPid
from janus_motus.rig.core import field_resolution
from janus_motus.tune.loop import controller_frf
from janus_motus.tune.space import Dim, GainSpace, quantise, space_from

ROOT = Path(__file__).parent.parent
PLANT = ROOT / "nn/plants/modal-20261210/model.npz"
RIG_GAINS = {
    "KP_I": 0.004,
    "KV_I": 0.9,
    "KI_I": 0.0002,
    "KD_I": 0.0,
    "KVFF_I": 3.7,
    "KAFF_I": 100.0,
    "KPFF0_I": 0.0,
    "KPFF1_I": 0.00196,
    "DT_I": 1.0,
    "DT_INV_I": 1.0,
    "MAX_OUTPUT_I": 3932.0,
    "MAX_INTEGRAL_I": 28000.0,
}


# --- space ---------------------------------------------------------------


def test_space_is_log_decades_around_the_rig_and_zero_gains_stay_fixed() -> None:
    space = space_from(RIG_GAINS)
    assert space.names == ("KP_I", "KV_I", "KI_I", "KVFF_I", "KAFF_I", "KPFF1_I")
    kp = space.dims[0]
    assert kp.log and kp.lo == pytest.approx(0.0004) and kp.hi == pytest.approx(0.04)
    assert space.fixed["KD_I"] == 0.0 and space.fixed["MAX_OUTPUT_I"] == 3932.0
    # The rig sits in the middle of a symmetric log range.
    assert space.unit(RIG_GAINS) == pytest.approx(np.full(6, 0.5))


def test_space_gains_land_on_the_device_grid() -> None:
    space = space_from(RIG_GAINS)
    g = space.gains(np.full(6, 0.123))
    for name in space.names:
        step = field_resolution(name)
        assert g[name] / step == pytest.approx(round(g[name] / step), abs=1e-9)
    assert quantise("KAFF_I", 100.3) == round(100.3 * 2**20) / 2**20


def test_space_ranges_can_be_given_and_checked_against_the_device() -> None:
    space = space_from(
        RIG_GAINS,
        {"gains": {"KD_I": {"lo": 0.0, "hi": 0.5}, "KAFF_I": "fixed"}},
    )
    assert "KD_I" in space.names and "KAFF_I" not in space.names
    assert not space.dims[space.names.index("KD_I")].log
    with pytest.raises(ValueError, match="outside what the device"):
        Dim("KP_I", 1.0, 100.0, True)
    with pytest.raises(ValueError, match="not tunable"):
        space_from(RIG_GAINS, {"gains": {"MAX_OUTPUT_I": "fixed"}})


def test_around_narrows_the_space_to_an_envelope() -> None:
    space = space_from(RIG_GAINS)
    env = space.around(RIG_GAINS, 1.5)
    kp = env.dims[0]
    assert kp.lo == pytest.approx(0.004 / 1.5) and kp.hi == pytest.approx(0.006)
    assert isinstance(env, GainSpace) and env.fixed == space.fixed


# --- the loop --------------------------------------------------------------


@pytest.mark.parametrize("hz", [24.0, 100.0, 400.0])
def test_the_linear_feedback_law_matches_the_bit_exact_pid(hz: float) -> None:
    """u = -C(z) y on the measured position, in nm -> DAC counts: the law
    identified from the bit-exact PID, KD included (the hand-written one
    had KD 4x off at 300 Hz)."""

    n, t = 20_000, np.arange(20_000)
    pos = np.round(2000.0 * np.sin(2 * np.pi * hz * t * 1e-4) / 0.256).astype(int)
    y = pos * 0.256
    s = slice(5000, n)
    w = np.exp(-2j * np.pi * hz * t[s] * 1e-4)
    kd = {**RIG_GAINS, "KP_I": 0.18, "KV_I": 0.0, "KI_I": 0.0226, "KD_I": 0.0047}
    for gains in (RIG_GAINS, kd):
        pid = ServoPid(gains)
        out = np.array([pid.tick(int(p), 0) for p in pos], float)
        measured = (out[s] @ w) / (y[s] @ w)
        model = -controller_frf(gains, np.array([hz]))[0]
        assert measured == pytest.approx(model, rel=0.03)


@pytest.mark.skipif(not PLANT.exists(), reason="the exported stage plant")
def test_the_rig_gains_peak_where_the_stage_rings() -> None:
    from janus_motus.stage_sim import StageModel
    from janus_motus.tune.loop import Perturbation, peak_db

    model = StageModel.load(PLANT)
    db, hz = peak_db(model, RIG_GAINS)
    assert 20 < hz < 30  # the PID's ~24 Hz resonance on the stage
    assert 2 < db < 10
    # Less stage gain, less loop gain at 24 Hz: a higher peak.
    assert peak_db(model, RIG_GAINS, Perturbation(gain=0.8))[0] > db


# --- the objective -----------------------------------------------------------


def test_objective_presets_and_weights() -> None:
    from janus_motus.tune.objective import PRESETS, Objective

    assert Objective.from_spec("tracking").roles() == ("tracking",)
    assert Objective.from_spec("tripping").roles() == ("tripping",)
    assert Objective.from_spec("blend").weights == PRESETS["blend"]
    custom = Objective.from_spec(
        {"preset": "blend", "weights": {"tracking": 2.0}, "ceiling_db": 4}
    )
    assert custom.weights["tracking"] == 2.0 and custom.ceiling_db == 4
    with pytest.raises(ValueError, match="preset"):
        Objective.from_spec("fast")
    with pytest.raises(ValueError, match="unknown"):
        Objective.from_spec({"weights": {"speed": 1.0}})


@pytest.fixture
def small_plan(tmp_path: Path) -> Path:
    session = {
        "name": "s",
        "rig": str(ROOT / "examples/rig.toml"),
        "out_dir": str(tmp_path / "runs"),
        "controllers": ["servo"],
        "items": [
            {"name": "hold", "kind": "hold", "hold_s": 0.3},
            {
                "name": "moves",
                "kind": "moves",
                "moves": {
                    "waypoints_um": {"x": [0, 20, 0]},
                    "velocity_um_s": 200.0,
                    "acceleration_um_s2": 4000.0,
                    "dwell_s": 0.05,
                    "hold_s": 0.05,
                },
            },
        ],
    }
    (tmp_path / "session.json").write_text(json.dumps(session))
    plan = {
        "name": "t",
        "session": "session.json",
        "references": {"tracking": ["hold"], "tripping": ["moves"]},
        "objective": "blend",
        "plant": str(PLANT),
        "rest_counts": -10000,
        "perturbations": [{"gain": 0.8}],
    }
    (tmp_path / "tune.json").write_text(json.dumps(plan))
    return tmp_path / "tune.json"


@pytest.mark.skipif(not PLANT.exists(), reason="the exported stage plant")
def test_the_rig_scores_one_and_a_trip_scores_above_everything(
    small_plan: Path,
) -> None:
    from janus_motus.tune.objective import TRIP_SCORE, Evaluator, TuneConfig

    cfg = TuneConfig.from_json(small_plan)
    ev = Evaluator(cfg)
    rig = ev(cfg.rig_gains)
    # Normalised to the rig's own metrics: each relative term is 1.
    assert rig.terms["tracking"] == pytest.approx(1.0)
    assert not rig.trips
    wild = dict(cfg.rig_gains, KP_I=0.04, KV_I=9.0)  # far too much loop gain
    bad = ev(wild)
    assert bad.trips and bad.total > TRIP_SCORE
    assert bad.total > rig.total


def test_a_reference_must_be_in_the_session(small_plan: Path) -> None:
    from janus_motus.tune.objective import TuneConfig

    raw = json.loads(small_plan.read_text())
    raw["references"]["tracking"] = ["nope"]
    small_plan.write_text(json.dumps(raw))
    with pytest.raises(ValueError, match="not in the session"):
        TuneConfig.from_json(small_plan)


# --- the optimiser (bayesian_pid's toy checks) -----------------------------


def _toy(x: np.ndarray) -> float:
    return float(np.sum((x - 0.3) ** 2) + 0.01)


def test_turbo_converges_and_a_seed_replays_exactly() -> None:
    pytest.importorskip("botorch")
    from janus_motus.tune.optimiser import optimise

    a = optimise(_toy, 3, 30, seed=1, n_init=8)
    b = optimise(_toy, 3, 30, seed=1, n_init=8)
    assert a.best.y < 0.012
    assert [e.y for e in a.evaluations] == [e.y for e in b.evaluations]
    assert np.all(np.diff(a.best_curve()) <= 0)


def test_a_warm_start_stays_in_its_region_and_stops() -> None:
    """Hardware: no draw from the full space, small steps, stop on collapse."""

    pytest.importorskip("botorch")
    from janus_motus.tune.optimiser import optimise

    warm = np.array([[0.35, 0.3, 0.25]])
    r = optimise(
        _toy, 3, 15, seed=2, n_init=4, warm_start=warm, restart_policy="stop",
        warm_radius=0.05, noise="learned", length=0.1, length_max=0.2,
    )  # fmt: skip
    init = [e for e in r.evaluations if e.phase == "init"]
    assert np.allclose(init[0].x_unit, warm[0])
    assert all(np.abs(e.x_unit - warm[0]).max() <= 0.05 + 1e-9 for e in init)
    assert max(np.abs(e.x_unit - warm[0]).max() for e in r.evaluations) < 0.35
    assert {e.restart for e in r.evaluations} == {1}


def test_prior_evaluations_count_and_are_not_repeated() -> None:
    pytest.importorskip("botorch")
    from janus_motus.tune.optimiser import optimise

    calls: list[np.ndarray] = []

    def f(x: np.ndarray) -> float:
        calls.append(x)
        return _toy(x)

    prior = [(np.array([0.5, 0.5]), _toy(np.array([0.5, 0.5])))]
    r = optimise(f, 2, 12, seed=3, n_init=4, prior=prior)
    assert len(r.evaluations) == 12 and len(calls) == 11
    assert r.evaluations[0].phase == "prior"


def test_ratios_combine_geometrically_so_proportional_gains_count_alike(monkeypatch):
    import janus_motus.tune.objective as objective
    from janus_motus.tune.objective import CaseScore, Evaluator, TuneConfig

    cfg = TuneConfig.from_json(ROOT / "examples/tune_servo.json", "blend")
    item = cfg.session.items[0]
    limit = cfg.limit_nm(item)
    monkeypatch.setattr(objective, "peak_db", lambda *_: (0.0, 0.0))
    monkeypatch.setattr(TuneConfig, "item", lambda self, name: item)
    ev = Evaluator.__new__(Evaluator)  # combine() alone: no simulation
    ev.cfg, ev.model, ev.perturbations = cfg, None, cfg.perturbations
    ev.baseline = {"t/t/rms": 100.0, "t/t/p99": 100.0}
    monkeypatch.setattr(Evaluator, "unstable", lambda *_: None)
    f = cfg.objective.floor_nm

    def score(track: float, trip: float) -> float:
        cases = [
            CaseScore("t", "t", "tracking", {"rms": track, "p99": track}, None),
            CaseScore("l", "l", "tripping", {"max": trip, "rms": trip}, None),
        ]
        return ev.combine({}, cases).total

    # Ratios (m + floor) / (ref + floor): halve each in turn.
    base = score(100.0 - f, 0.02 * limit - f)
    half_track = score(50.0 - f, 0.02 * limit - f)
    half_trip = score(100.0 - f, 0.01 * limit - f)
    # Either scales the blend by sqrt(1/2): a tripping ratio two orders below
    # the tracking one still counts as much.
    assert half_track / base == pytest.approx(np.sqrt(0.5), rel=1e-9)
    assert half_trip / base == pytest.approx(np.sqrt(0.5), rel=1e-9)


# --- any axis, agnostic ---------------------------------------------------


@pytest.mark.skipif(not PLANT.exists(), reason="the exported stage plant")
def test_a_model_reordered_for_an_axis_puts_that_axis_first() -> None:
    from janus_motus.stage_sim import StageModel

    m = StageModel.load(PLANT)
    y = m.for_axis(1)
    f = np.array([10.0, 200.0])
    h, hy = m.frf(f), y.frf(f)
    assert np.allclose(hy[:, 0, 0], h[:, 1, 1])  # y on y first
    assert np.allclose(hy[:, 1, 0], h[:, 0, 1])  # then x, from y's command
    assert np.allclose(hy[:, 2, 2], h[:, 2, 2])
    assert m.for_axis(0) is m


def test_the_device_range_knows_no_gains() -> None:
    space = space_from(RIG_GAINS, {"range": "device"})
    assert set(space.names) == {
        "KP_I", "KV_I", "KI_I", "KD_I", "KVFF_I", "KAFF_I", "KPFF1_I", "KPFF0_I",
    }  # fmt: skip
    # Nothing about the rig's values: the same space from other gains.
    other = space_from({**RIG_GAINS, "KP_I": 7.0, "KAFF_I": 1.0}, {"range": "device"})
    assert space.dims == other.dims
    kp = next(d for d in space.dims if d.name == "KP_I")
    assert kp.log and kp.lo == pytest.approx(2**-25) and kp.hi > 63
    # The bottom of each range is exactly off; the rest the log range.
    assert kp.off == 0.05 and kp.value(0.0) == 0.0 and kp.value(0.049) == 0.0
    assert kp.value(0.05) == pytest.approx(kp.lo, rel=1e-9)
    assert kp.value(1.0) == pytest.approx(kp.hi, rel=1e-9)
    assert kp.unit(0.0) == pytest.approx(0.025) and kp.holds(0.0)
    assert kp.unit(kp.value(0.6)) == pytest.approx(0.6)
    assert space.gains(np.zeros(8))["KPFF0_I"] == 0.0
    assert "KP_I" not in space.fixed and space.fixed["MAX_OUTPUT_I"] == 3932.0
    with pytest.raises(ValueError, match="range"):
        space_from(RIG_GAINS, {"range": "wide"})


@pytest.fixture
def y_plan(small_plan: Path) -> Path:
    root = small_plan.parent
    session = json.loads((root / "session.json").read_text())
    session["pid_axis"] = "y"
    session["controllers"] = ["blind"]
    session["pid_gains"] = {"blind": {"KP_I": 0.01}}
    for item in session["items"]:
        item["axes"] = ["y"]
    session["items"][1]["moves"]["waypoints_um"] = {"y": [0, 20, 0]}
    (root / "session.json").write_text(json.dumps(session))
    plan = json.loads(small_plan.read_text())
    plan["agnostic"] = True
    small_plan.write_text(json.dumps(plan))
    return small_plan


@pytest.mark.skipif(not PLANT.exists(), reason="the exported stage plant")
def test_an_agnostic_plan_on_y_scores_against_the_fixed_reference(
    y_plan: Path, monkeypatch
) -> None:
    from janus_motus.tune import objective
    from janus_motus.tune.objective import Evaluator, TuneConfig

    cfg = TuneConfig.from_json(y_plan)
    assert cfg.axis == "y" and cfg.axis_index == 1 and cfg.agnostic
    assert cfg.space().dims[0].lo == pytest.approx(2**-25)
    seen: list[object] = []
    real = objective.simulate_pid

    def spy(model, *a, **k):  # type: ignore[no-untyped-def]
        seen.append(model.info.get("axis_order"))
        return real(model, *a, **k)

    monkeypatch.setattr(objective, "simulate_pid", spy)
    ev = Evaluator(cfg)
    assert ev.baseline == {} and not seen  # no gains simulated to normalise
    moves = next(c for r, i, c in ev.cases if i.name == "moves")
    assert np.ptp(ev.table_nm(moves)) == pytest.approx(20_000, abs=2)  # y's column
    gains = {**cfg.space().fixed, **cfg.space().gains(np.full(8, 0.5))}
    s = ev.metrics(gains)
    assert seen and all(o == [1, 0, 2] for o in seen)
    # Tracking against 100 nm: a hold RMS of m scores (m+5)/(100+5) per metric.
    c = next(c for c in s.cases if c.item == "hold")
    want = np.exp(
        np.mean([np.log((abs(c.metrics[k]) + 5) / 105) for k in ("rms", "p99")])
    )
    assert ev.combine(gains, s.cases).terms["tracking"] == pytest.approx(want)


def test_the_feasibility_map_counts_and_ranges(tmp_path: Path) -> None:
    from janus_motus.tune.run import feasibility

    rows = [
        {"gains": {"KP_I": 0.01}, "trips": [], "total": 0.5,
         "terms": {"sensitivity_excess_db": 0.0}},
        {"gains": {"KP_I": 0.03}, "trips": [], "total": 0.2,
         "terms": {"sensitivity_excess_db": 0.0}},
        {"gains": {"KP_I": 1.0}, "trips": [], "total": 3.0,
         "terms": {"sensitivity_excess_db": 4.0}},
        {"gains": {"KP_I": 9.0}, "trips": ["runaway on gain x1, +0 us"],
         "total": 1e3, "terms": {"sensitivity_excess_db": 20.0}},
    ]  # fmt: skip
    log = tmp_path / "e.jsonl"
    log.write_text("\n".join(json.dumps(r) for r in rows) + "\n")
    text = feasibility(log, ("KP_I",), 6.0)
    assert "4 evaluations: 3 stable (75%), 2 allowed" in text
    assert "runaway 1" in text
    assert "| KP_I | 0.01 | 0.03 | 0.03 | 0.03 |" in text


# --- the loop's poles, measured modes ----------------------------------------

# y's 122.6 Hz mode as measured (tune mode-id, 2026-12-15), and the agnostic
# y gains that grew it on the stage at +0.09/s.
Y_MODE = {
    "near_hz": 122.7, "hz": 122.5591, "zeta": 1.845e-4,
    "residues": {"y,y": [-1.25492, -2.29048]},
}  # fmt: skip
GREW = {
    **RIG_GAINS, "KP_I": 0.1790408194, "KV_I": 0.0, "KI_I": 0.02257874608,
    "KD_I": 0.004704862833, "KVFF_I": 2.682209015e-07, "KAFF_I": 5.722045898e-06,
    "KPFF1_I": 0.0, "KPFF0_I": 0.0,
}  # fmt: skip


@pytest.mark.skipif(not PLANT.exists(), reason="the exported stage plant")
def test_open_loop_the_slowest_pole_is_the_plants() -> None:
    from janus_motus.stage_sim import StageModel
    from janus_motus.tune.loop import closed_loop_growth

    m = StageModel.load(PLANT).for_axis(1).with_modes([Y_MODE], "yxz")
    off = {**RIG_GAINS, "KP_I": 0.0, "KV_I": 0.0, "KI_I": 0.0}
    rate, hz = closed_loop_growth(m, off)
    assert rate == pytest.approx(-0.1421, rel=1e-3)
    assert hz == pytest.approx(122.5591, abs=1e-3)


@pytest.mark.skipif(not PLANT.exists(), reason="the exported stage plant")
def test_the_measured_mode_reproduces_the_growth_the_stage_showed() -> None:
    from janus_motus.stage_sim import StageModel
    from janus_motus.tune.loop import closed_loop_growth

    fitted = StageModel.load(PLANT)
    measured = fitted.with_modes([Y_MODE])
    assert measured.info["measured_modes"] and not fitted.info.get("measured_modes")
    # The fit's mode: the loop damps it. The measured one: it grows, as on y.
    assert closed_loop_growth(fitted.for_axis(1), GREW)[0] < 0
    rate, hz = closed_loop_growth(measured.for_axis(1), GREW)
    assert rate == pytest.approx(0.094, abs=0.01) and hz == pytest.approx(
        122.47, abs=0.02
    )
    # The pole is the stage's, on every axis: x keeps the fit's residue for
    # it, and the rig's gains damp it there as on y.
    rate_x, hz_x = closed_loop_growth(measured, RIG_GAINS)
    assert rate_x < 0 and hz_x == pytest.approx(122.56, abs=0.05)
    assert closed_loop_growth(measured.for_axis(1), RIG_GAINS)[0] < -0.2


@pytest.mark.skipif(not PLANT.exists(), reason="the exported stage plant")
def test_a_residue_comes_back_from_its_pole_shift() -> None:
    from janus_motus.stage_sim import StageModel
    from janus_motus.tune.loop import closed_loop_growth
    from janus_motus.tune.modes import Ringing, residue_from_shift

    truth = complex(2.0, -3.0)
    mode = {**Y_MODE, "residues": {"y,y": [truth.real, truth.imag]}}
    m = StageModel.load(PLANT).with_modes([mode]).for_axis(1)
    w = 2 * np.pi * Y_MODE["hz"]
    open_loop = Ringing(-Y_MODE["zeta"] * w, Y_MODE["hz"])
    rate, hz = closed_loop_growth(m, GREW)  # what the stage would show
    r = residue_from_shift(m, GREW, 122.7, open_loop, Ringing(rate, hz))
    assert abs(r - truth) < 0.05 * abs(truth)


def test_a_ringing_fit_recovers_rate_and_frequency() -> None:
    from janus_motus.tune.modes import fit_ringing

    t = np.arange(60_000) / 1e4
    x = 500 * np.exp(0.09 * t) * np.sin(2 * np.pi * 122.47 * t)
    x += np.random.default_rng(1).normal(0, 20, len(t))
    got = fit_ringing(x, (115, 130))
    assert got.rate == pytest.approx(0.09, abs=0.005)
    assert got.hz == pytest.approx(122.47, abs=0.005)


@pytest.mark.skipif(not PLANT.exists(), reason="the exported stage plant")
def test_a_plan_with_the_measured_mode_rejects_the_gains_that_grew_it(
    y_plan: Path,
) -> None:
    from janus_motus.tune.objective import Evaluator, TuneConfig

    plan = json.loads(y_plan.read_text()) | {"plant_modes": [Y_MODE]}
    plan.pop("perturbations")  # the defaults, measured-mode ones included
    y_plan.write_text(json.dumps(plan))
    ev = Evaluator(TuneConfig.from_json(y_plan))
    labels = [p.label for p in ev.perturbations]
    assert sum("measured modes" in lb for lb in labels) == 2
    s = ev(GREW)
    assert any(t.startswith("growing 122 Hz mode") for t in s.trips)
    # Without measured modes the measured-mode perturbations are skipped.
    plan.pop("plant_modes")
    y_plan.write_text(json.dumps(plan))
    ev = Evaluator(TuneConfig.from_json(y_plan))
    assert not any("measured modes" in p.label for p in ev.perturbations)


# --- screening (agnostic plans) ----------------------------------------------


def test_only_the_feedback_gains_are_loop_terms() -> None:
    from janus_motus.tune.screen import loop_terms

    space = space_from(RIG_GAINS, {"range": "device"})
    assert loop_terms(space) == ("KP_I", "KV_I", "KI_I", "KD_I")


def test_a_term_with_no_clean_level_is_off_else_its_clean_levels_widened() -> None:
    from janus_motus.tune.screen import term_range

    d = Dim("KAFF_I", 1e-6, 1e3, True, 0.05)
    levels = [1e-6, 1e-3, 1.0, 1e3]
    assert term_range(d, levels, [False] * 4) == ("off", 0.0, 0.0)
    assert term_range(d, levels, [False, True, False, False]) == (
        "kept", 1e-6, 1.0,
    )  # fmt: skip
    assert term_range(d, levels, [False, False, True, True]) == ("kept", 1e-3, 1e3)


def test_a_pool_seeds_every_design_before_any_sobol_point() -> None:
    pytest.importorskip("botorch")
    from janus_motus.tune.optimiser import optimise

    pool = np.array([[0.31, 0.29], [0.9, 0.9], [0.1, 0.5]])
    r = optimise(_toy, 2, 8, seed=4, n_init=5, pool=pool)
    init = [e.x_unit for e in r.evaluations if e.phase == "init"]
    assert len(init) == 5
    got = {tuple(np.round(x, 6)) for x in init[:3]}
    assert got == {tuple(p) for p in pool}  # the whole pool, then Sobol
    again = optimise(_toy, 2, 8, seed=4, n_init=5, pool=pool)
    assert [e.y for e in again.evaluations] == [e.y for e in r.evaluations]
    # A pool larger than the design fills it alone (no zero-size Sobol draw).
    big = np.random.default_rng(0).uniform(size=(9, 2))
    r = optimise(_toy, 2, 7, seed=4, n_init=5, pool=big)
    init = [e.x_unit for e in r.evaluations if e.phase == "init"]
    assert all(any(np.allclose(x, p) for p in big) for x in init)
    with pytest.raises(ValueError, match="pool"):
        optimise(_toy, 2, 4, n_init=2, pool=np.zeros((2, 3)))


@pytest.mark.skipif(not PLANT.exists(), reason="the exported stage plant")
def test_screening_maps_the_loop_and_screens_the_other_terms(
    y_plan: Path, tmp_path: Path
) -> None:
    pytest.importorskip("torch")
    from janus_motus.tune.objective import TuneConfig
    from janus_motus.tune.screen import Screen, ScreenSettings, run_screen

    cfg = TuneConfig.from_json(y_plan)
    st = ScreenSettings(points=128, bases=1, tries=3, levels=2, pool=8)
    scr = run_screen(cfg, jobs=1, settings=st, echo=lambda _: None)
    assert scr.loop_terms == ("KP_I", "KV_I", "KI_I", "KD_I")
    assert scr.points == 128 and 0 < scr.allowed <= scr.stable < 128
    assert 0 < len(scr.bases) <= 3
    assert len(scr.pool) == min(8, scr.allowed)
    assert scr.pool.shape[1] == len(scr.space.dims)
    if any(not b["trips"] for b in scr.bases):
        assert set(scr.terms) == {"KVFF_I", "KAFF_I", "KPFF1_I", "KPFF0_I"}
        # The setpoint's |sp| x sp term saturates at any level.
        assert scr.terms["KPFF0_I"]["verdict"] == "off"
        assert scr.space.fixed["KPFF0_I"] == 0.0
        assert "KPFF0_I" not in scr.space.names
    # Every pool point is a linearly allowed loop: decaying, |S| in bounds.
    from janus_motus.tune.objective import Evaluator
    from janus_motus.tune.screen import linear_point

    ev = Evaluator(cfg)
    for x in scr.pool:
        r = linear_point(ev, scr.space.gains(x), st.stiff_hz)
        assert r["growth"] < 0 and r["peak_db"] <= cfg.objective.ceiling_db
    scr.save(tmp_path / "screen.json")
    back = Screen.load(tmp_path / "screen.json")
    assert back.space == scr.space and np.array_equal(back.pool, scr.pool)
