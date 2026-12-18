from __future__ import annotations

import numpy as np

from janus_motus import signals
from janus_motus.rig.plant import FrfPlant, LinearPlant, Mode

RATE = 10_000.0


def _plant(**changes: object) -> LinearPlant:
    fields: dict[str, object] = {
        "axis_names": ("x", "y"),
        "gain": ((2.0, 0.1), (0.0, 1.0)),
    }
    fields.update(changes)
    return LinearPlant(**fields)  # type: ignore[arg-type]


def test_the_old_name_is_the_frf_plant():
    assert signals.Plant is FrfPlant


def test_a_static_plant_is_its_gain_matrix():
    plant = _plant()
    u = np.full(100, 10.0)
    p = plant.predict_um({"x": u, "y": 2 * u}, RATE)
    assert np.allclose(p["x"], 2.0 * 10 + 0.1 * 20)
    assert np.allclose(p["y"], 20.0)


def test_a_mode_settles_to_the_static_gain_and_rings_on_a_step():
    plant = _plant(modes={"x": Mode(12.0, 0.1)})
    u = np.full(int(RATE), 100.0)
    p = plant.predict_um({"x": u}, RATE)["x"]
    assert abs(p[-1] - 200.0) < 1.0
    assert p.max() > 1.5 * 200.0  # a lightly damped step overshoots


def test_stops_clip_square_or_round():
    stops = {"x": (-100.0, 100.0), "y": (-100.0, 100.0)}
    square = _plant(gain=((1.0, 0.0), (0.0, 1.0)), stops_um=stops)
    u = np.full(10, 1000.0)
    p = square.predict_um({"x": u, "y": u}, RATE)
    assert np.allclose(p["x"], 100.0) and np.allclose(p["y"], 100.0)

    round_ = _plant(gain=((1.0, 0.0), (0.0, 1.0)), stops_um=stops, round_corners=True)
    p = round_.predict_um({"x": u, "y": u}, RATE)
    assert np.allclose(np.hypot(p["x"], p["y"]), 100.0)


def test_noise_is_seeded():
    a = _plant(noise_um=0.5, seed=3).predict_um({"x": np.zeros(50)}, RATE)
    b = _plant(noise_um=0.5, seed=3).predict_um({"x": np.zeros(50)}, RATE)
    assert np.array_equal(a["x"], b["x"]) and a["x"].std() > 0.1
