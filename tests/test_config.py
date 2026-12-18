from pathlib import Path

import pytest

from janus_motus.config import ExperimentConfig
from janus_motus.rig import RigSpec
from rigs import CONFIGS

RIG_TOML = """
name = "testrig"
panda_address = "panda-test"
sample_rate_hz = 20000
axes = ["x", "y"]
command_source = "PGEN.OUT"
pgen_block = "PGEN"
clock_block = "CLOCK1"
[axis.x]
dac = "FMC_ACQ427.OUT.VAL1"
encoder = "INENC1.VAL"
safe_amplitude = 500.0
[axis.y]
dac = "FMC_ACQ427.OUT.VAL2"
encoder = "INENC2.VAL"
safe_amplitude = 400.0
"""

EXPERIMENT = """
{
  "name": "recon_x",
  "rig": "rig.toml",
  "out_dir": "runs",
  "axes": ["x"],
  "chirp": {"f_start": 5, "f_end": 2000, "duration": 4, "amplitude_fraction": 0.08},
  "multisine": {"f_start": 5, "f_end": 2000, "lines": 150, "period": 1.0,
                "amplitude_fraction": 0.1, "periods": 80, "settle_periods": 2,
                "pre_emphasis_db_oct": 12.0, "pre_emphasis_pivot": 100.0}
}
"""


def _write(tmp_path: Path, experiment: str = EXPERIMENT) -> Path:
    (tmp_path / "rig.toml").write_text(RIG_TOML)
    config = tmp_path / "recon.json"
    config.write_text(experiment)

    return config


def test_rig_parses_axes_and_wiring(tmp_path: Path):
    (tmp_path / "rig.toml").write_text(RIG_TOML)
    rig = RigSpec.from_toml(tmp_path / "rig.toml")
    assert rig.axis_names == ("x", "y")
    assert rig.axis("y").safe_amplitude == 400.0
    assert rig.axis("x").dac == "FMC_ACQ427.OUT.VAL1"
    assert rig.sample_rate_hz == 20000.0


def test_experiment_resolves_rig_relative_to_config(tmp_path: Path):
    config = ExperimentConfig.from_json(_write(tmp_path))
    assert config.rig.name == "testrig"
    assert config.axes == ("x",)
    assert config.record_dir() == (tmp_path / "runs" / "recon_x")
    assert config.require_multisine().lines == 150


def test_unknown_axis_is_rejected(tmp_path: Path):
    bad = EXPERIMENT.replace('"axes": ["x"]', '"axes": ["w"]')
    with pytest.raises(ValueError, match="not in the rig"):
        ExperimentConfig.from_json(_write(tmp_path, bad))


def test_the_shipped_trapezoid_a_config_parses_as_moves():
    from janus_motus.trajectory import MoveSpec

    config = ExperimentConfig.from_json(CONFIGS / "trapezoid_a.json")
    spec = config.require_trajectory()

    assert isinstance(spec, MoveSpec)
    assert spec.waypoints == (0.0, 5e5, 0.0, -5e5, 0.0)
    assert (spec.velocity, spec.acceleration, spec.dwell) == (75_000.0, 150_000.0, 0.5)


def test_an_unknown_trajectory_shape_is_rejected(tmp_path: Path):
    bad = EXPERIMENT.replace(
        '"axes": ["x"],', '"axes": ["x"], "trajectory": {"shape": "spiral"},'
    )
    with pytest.raises(ValueError, match="Unknown trajectory shape"):
        ExperimentConfig.from_json(_write(tmp_path, bad))


def test_capture_rate_can_be_overridden_per_run():
    config = ExperimentConfig.from_json(CONFIGS / "trapezoid_a.json")

    slower = config.with_capture_rate(10_000.0)

    assert slower.rig.sample_rate_hz == 10_000.0
    assert config.rig.sample_rate_hz == 20_000.0  # the original is untouched
    with pytest.raises(ValueError, match="positive"):
        config.with_capture_rate(0.0)


def test_a_multisine_takes_lines_or_lines_per_octave_not_both():
    from typing import Any

    import pytest

    from janus_motus.config import MultisineSpec

    common: dict[str, Any] = {
        "f_start": 900.0,
        "f_end": 5500.0,
        "period": 1.0,
        "amplitude_fraction": 1.0,
        "periods": 4,
        "settle_periods": 1,
        "pre_emphasis_db_oct": 0.0,
        "pre_emphasis_pivot": 1.0,
    }
    graded = MultisineSpec(lines=0, lines_per_octave=16, **common)
    assert graded.line_freqs()[0] >= 900.0 and graded.line_freqs()[-1] <= 5500.0
    for lines, per_octave in ((40, 16.0), (0, 0.0)):
        with pytest.raises(ValueError, match="exactly one"):
            MultisineSpec(lines=lines, lines_per_octave=per_octave, **common)
