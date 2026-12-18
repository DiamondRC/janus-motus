"""
Preview orchestration: builds excitations and writes a record, no hardware.
"""

import json
from pathlib import Path

import numpy as np

from janus_motus.config import (
    ChirpSpec,
    ExperimentConfig,
    MultisineSpec,
)
from janus_motus.preview import build_multisine, write_preview
from janus_motus.rig import AxisWiring, RigSpec


def _config(tmp_path: Path, fraction: float = 0.1) -> ExperimentConfig:
    rig = RigSpec(
        name="testrig",
        panda_address="panda-test",
        sample_rate_hz=2000.0,
        axes=(
            AxisWiring("x", "INENC1.VAL", 500.0, dac="FMC_ACQ427.OUT.VAL1"),
            AxisWiring("y", "INENC2.VAL", 400.0, dac="FMC_ACQ427.OUT.VAL2"),
        ),
        command_source="PGEN.OUT",
        pgen_block="PGEN",
        clock_block="CLOCK1",
    )

    return ExperimentConfig(
        name="unit",
        rig=rig,
        axes=("x", "y"),
        out_dir=tmp_path,
        chirp=ChirpSpec(10.0, 400.0, 0.2, 0.08),
        multisine=MultisineSpec(
            f_start=10.0,
            f_end=400.0,
            lines=10,
            period=0.5,
            amplitude_fraction=fraction,
            periods=4,
            settle_periods=1,
            pre_emphasis_db_oct=0.0,
            pre_emphasis_pivot=100.0,
        ),
    )


def test_write_preview_creates_record(tmp_path: Path):
    config = _config(tmp_path)
    written = write_preview(config)

    record = config.latest_run_dir()
    assert (record / "manifest.json").exists()
    for axis in ("x", "y"):
        for kind in ("chirp", "multisine"):
            assert (record / f"{axis}_{kind}_preview.svg").exists()
            assert (record / f"{axis}_{kind}_waveform.npy").exists()

    assert all(p.exists() for p in written)


def test_manifest_records_headroom_and_lines(tmp_path: Path):
    config = _config(tmp_path, fraction=0.2)
    write_preview(config)
    manifest = json.loads((config.latest_run_dir() / "manifest.json").read_text())

    x_multisine = manifest["axes"]["x"]["multisine"]
    assert abs(x_multisine["headroom_fraction"] - 0.2) < 1e-6
    assert x_multisine["num_lines"] > 0
    assert x_multisine["peak_counts"] <= 500.0


def test_multisine_peak_respects_the_envelope(tmp_path: Path):
    config = _config(tmp_path, fraction=0.3)
    built = build_multisine(config, "y")  # y envelope is 400
    assert built.waveform.peak <= 400.0
    assert abs(float(np.max(np.abs(built.waveform.samples))) - 0.3 * 400.0) < 1e-3
