import math
from pathlib import Path

import numpy as np
import pytest

from janus_motus import stage_sim as ss

REPO = Path(__file__).resolve().parents[1]
CONTROLLER = REPO / "nn/controllers/v13t-stage46"

# A known 3x3 stage: two shared modes and a real pole, different per element.
TRUE = [
    (-2 * np.pi * 12 * 0.05 + 2j * np.pi * 12, 3.0 + 1.0j),
    (-2 * np.pi * 250 * 0.02 + 2j * np.pi * 250, 0.5 - 2.0j),
]


def _known(f: np.ndarray) -> np.ndarray:
    s = 2j * np.pi * f
    h = np.zeros((len(f), 3, 3), complex)
    for o in range(3):
        for i in range(3):
            g = 1.0 if o == i else 0.05 * (1 + o + i)
            for p, r in TRUE:
                h[:, o, i] += g * (r / (s - p) + np.conj(r) / (s - np.conj(p)))
            h[:, o, i] += g * 40 / (s + 2 * np.pi * 80)
    return h


def test_vector_fitting_recovers_a_known_system() -> None:
    f = np.geomspace(5, 3000, 300)
    w0 = 2 * np.pi * 1000
    s = 2j * np.pi * f / w0
    h3 = _known(f)
    h = np.stack([h3[:, o, i] for o in range(3) for i in range(3)])
    w = 1 / np.abs(h)
    poles = ss._start_poles(5, 3000, 3) / w0
    for _ in range(10):
        poles = ss._relocate(s, h, w, poles)
    res, d = ss._residues(s, h, w, poles)
    model = ss.StageModel(poles * w0, res.reshape(3, 3, -1) * w0, d.reshape(3, 3))
    assert np.allclose(model.frf(f), h3, rtol=1e-6, atol=1e-9)
    hz = sorted(p.imag / 2 / np.pi for p in model.poles if p.imag > 0)
    assert any(abs(x - 12) < 0.001 for x in hz) and any(
        abs(x - 250) < 0.001 for x in hz
    )


def test_damping_floor() -> None:
    f = np.geomspace(5, 3000, 200)
    s = 2j * np.pi * f
    sharp = -2 * np.pi * 100 * 0.001 + 2j * np.pi * 100
    h = (1 / (s - sharp) + 1 / (s - np.conj(sharp)))[None]
    poles = ss._start_poles(5, 3000, 2)
    for _ in range(8):
        poles = ss._relocate(s, h, 1 / np.abs(h), poles, min_damping=0.01)
    assert all(-p.real / abs(p) >= 0.01 - 1e-12 for p in poles)


def _one_mode_model() -> ss.StageModel:
    p = -2 * np.pi * 50 * 0.1 + 2j * np.pi * 50
    res = np.zeros((3, 3, 1), complex)
    for i in range(3):
        res[i, i, 0] = 1000.0 - 300.0j
    return ss.StageModel(np.array([p]), res, np.zeros((3, 3)))


def test_stage_steps_exactly() -> None:
    """Many small steps or one big one: the same state (exact discretisation)."""

    model = _one_mode_model()
    a, b = ss.Stage(model), ss.Stage(model)
    a.u = b.u = np.array([10.0, -5.0, 2.0])
    for _ in range(100):
        a.advance(1e-5)
    b.advance(1e-3)
    assert np.allclose(a.position(), b.position(), rtol=1e-9)
    # The step response settles to the DC gain.
    c = ss.Stage(model)
    c.u = np.array([1.0, 0.0, 0.0])
    c.advance(1.0)
    dc = model.frf(np.array([1e-9]))[0, 0, 0].real
    assert math.isclose(c.position()[0], dc, rel_tol=1e-6)


def test_open_loop_matches_the_model_response() -> None:
    model = _one_mode_model()
    f = np.array([20.0, 50.0, 80.0, 140.0])
    n = 20_000  # 1 s at 20 kHz: lines at whole Hz
    t = np.arange(n) / 20_000
    u = np.zeros((n, 3))
    u[:, 0] = np.round((200 * np.sin(2 * np.pi * f[:, None] * t)).sum(0))
    cmd, pos = ss.simulate_open_loop(
        model, np.vstack([u, u]), encoder=ss.EncoderTiming(update_hz=1e6, count_nm=1e-6)
    )
    seg = slice(40_000, 80_000)  # the second second, at 40 kHz
    bins = f.astype(int)
    h = np.fft.rfft(pos[seg, 0])[bins] / np.fft.rfft(cmd[seg, 0])[bins]
    # The captured command leads the stage's input by 12.5 µs (module docstring).
    want = model.frf(f)[:, 0, 0] * np.exp(-2j * np.pi * f * 12.5e-6)
    assert np.allclose(h, want, rtol=0.01)


@pytest.mark.skipif(not CONTROLLER.exists(), reason="no exported controller")
def test_closed_loop_holds_on_a_fitted_stage(tmp_path: Path) -> None:
    from janus_motus.nn_linear import DEFAULT_BASELINE
    from janus_motus.nn_model import NnConstants

    baseline = REPO / DEFAULT_BASELINE
    if not (baseline / "x_stitched.npz").exists():
        pytest.skip("no baseline profile")
    model = ss.fit_stage(baseline)
    assert model.info["diag_error_db_max_40_400"] < 1.5
    assert all(-p.real / abs(p) >= 0.01 - 1e-9 for p in model.poles)
    model.save(tmp_path / "m.npz")
    again = ss.StageModel.load(tmp_path / "m.npz")
    assert np.allclose(again.poles, model.poles)
    k = NnConstants.from_export(CONTROLLER)
    ref = np.zeros((5000, 3))
    ref[:, 1] = 30.0 * np.sin(2 * np.pi * 40 * np.arange(5000) / 1e4)
    r = ss.simulate_loop(k, model, ref)
    err = ref - r.read_nm
    assert np.abs(err[2000:]).max() < 200.0  # bounded: no growing oscillation
    assert np.abs(r.command).max() < 500


def _small_model() -> ss.StageModel:
    f = np.geomspace(5, 2000, 200)
    poles = np.array([p for p, _ in TRUE] + [-2 * np.pi * 80 + 0j])
    res = np.zeros((3, 3, 3), complex)
    for o in range(3):
        for i in range(3):
            g = 1.0 if o == i else 0.05 * (1 + o + i)
            res[o, i] = [g * TRUE[0][1], g * TRUE[1][1], g * 20.0]  # real: halved
    model = ss.StageModel(poles, res, np.zeros((3, 3)))
    assert np.allclose(model.frf(f), _known(f))
    return model


def test_ticks_match_what_the_loop_reads() -> None:
    """simulate_ticks (the training plant's reference) samples the stage
    exactly where simulate_loop's NN reads it, given the loop's commands."""

    from janus_motus.nn_model import NnConstants

    model = _small_model()
    k = NnConstants.from_export(CONTROLLER)
    ref = np.zeros((1500, 3))
    ref[:, 0] = 300.0 * np.sin(2 * np.pi * 30 * np.arange(1500) / 1e4)
    r = ss.simulate_loop(k, model, ref)
    sampled, at_tick = ss.simulate_ticks(model, r.command)
    counts = np.round(sampled / 0.256) * 0.256
    assert np.allclose(counts[1:], r.read_nm[1:])
    assert at_tick.shape == (1500, 3)


def test_export_plant_writes_a_checkable_plant(tmp_path: Path) -> None:
    import tomllib

    model = _small_model()
    model.save(tmp_path / "m.npz")
    out = ss.export_plant(tmp_path / "m.npz", tmp_path / "modal-x", ticks=300)
    assert {p.name for p in out.iterdir()} == {
        "model.npz", "timing.toml", "vector.npz", "entry.toml"
    }  # fmt: skip
    timing = tomllib.loads((out / "timing.toml").read_text())
    assert timing["compute_s"] == 13e-6 and timing["encoder_update_hz"] == 15150.0
    entry = tomllib.loads((out / "entry.toml").read_text())
    assert entry["kind"] == "plant" and entry["name"] == "modal-x"
    v = np.load(out / "vector.npz")
    sampled, _ = ss.simulate_ticks(model, v["command"])
    assert np.allclose(sampled, v["sampled_nm"])
    assert np.abs(v["command"]).max() > 100
    assert np.all(v["command"] == np.round(v["command"]))
