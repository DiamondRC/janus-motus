"""
The SERVO_PID1 model (pid_model.ServoPid) and its closed loop on the stage
model (pid_sim). The model's agreement with the hardware is checked against
recorded runs by `tune check-sim`; these pin its configuration and the loop.
"""

from __future__ import annotations

from pathlib import Path

import numpy as np
import pytest

from janus_motus.pid_model import SERVO_FORMATS, ServoPid, params_from_gains
from janus_motus.pid_sim import simulate_pid
from janus_motus.stage_sim import StageModel

ROOT = Path(__file__).parent.parent
PLANT = ROOT / "nn/plants/modal-20261210/model.npz"

GAINS = {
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
    "DIR_TOGGLE_I": 0.0,
    "DO_VEL_DIFF_I": 0.0,
}


def test_gains_land_on_the_device_grid() -> None:
    p = params_from_gains(GAINS)
    assert p.kp == round(0.004 * 2**25)
    assert p.kaff == 100 * 2**20  # KAFF has 20 fraction bits
    assert p.dt_inv == 2**9
    assert p.max_output == 3932
    # The image's position scale: 0.256 nm per count.
    assert SERVO_FORMATS.pos_mult / 2**SERVO_FORMATS.pos_frac == pytest.approx(
        0.256, rel=1e-6
    )


def test_still_and_on_target_it_outputs_the_spring_feedforward() -> None:
    """At rest on the setpoint only KPFF1 * setpoint acts (the spring)."""

    pid = ServoPid(GAINS)
    setpoint = 100_000  # nm
    counts = round(setpoint / 0.256)
    out = [pid.tick(counts, setpoint) for _ in range(50)]
    assert out[-1] == pytest.approx(0.00196 * setpoint, abs=1)


def test_the_output_is_clamped() -> None:
    pid = ServoPid(GAINS)
    out = [pid.tick(0, 10_000_000) for _ in range(20)]
    assert max(abs(o) for o in out) == 3932


@pytest.mark.skipif(not PLANT.exists(), reason="the exported stage plant")
def test_the_loop_holds_and_follows_a_ramp() -> None:
    model = StageModel.load(PLANT)
    rest = -10_000
    start = rest * 0.256
    n = 6000
    ramp = np.clip(np.arange(n) - 1000, 0, 3000) * 0.5  # 5 mm/s for 0.3 s
    sp = np.round(start + ramp)
    sim = simulate_pid(model, GAINS, sp, rest, preroll=3000)
    e = sim.error_nm
    assert np.all(np.isfinite(e))
    # Holding at rest before the ramp. The release kick (KPFF1 on the
    # absolute setpoint) still rings at the loop's ~24 Hz after the settle,
    # tens of nm, as on the stage.
    assert np.abs(e[:900]).max() < 200
    assert np.abs(e).max() < 20_000  # follows the ramp (no runaway)
    assert np.abs(sim.output).max() <= 3932
