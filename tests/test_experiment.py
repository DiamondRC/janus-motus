"""
Recon analysis on a synthetic capture, and the hardware-free dry run.
"""

import asyncio
import json
from pathlib import Path

import h5py
import numpy as np
from janus_motus import excitation as ex
from janus_motus.config import ChirpSpec, ExperimentConfig, MultisineSpec
from janus_motus.experiment import analyse_capture, frf_section, run_recon
from janus_motus.rig import AxisWiring, RigSpec

FS = 2000.0


def _config(tmp_path: Path) -> ExperimentConfig:
    rig = RigSpec(
        name="testrig",
        panda_address="panda-test",
        sample_rate_hz=FS,
        axes=(
            AxisWiring("x", "FMC_ACQ427.OUT.VAL1", "INENC1.VAL", 500.0),
            AxisWiring("y", "FMC_ACQ427.OUT.VAL2", "INENC2.VAL", 500.0),
            AxisWiring("z", "FMC_ACQ427.OUT.VAL3", "INENC3.VAL", 500.0),
        ),
        command_source="PGEN.OUT",
        pgen_block="PGEN",
        clock_block="CLOCK1",
    )

    return ExperimentConfig(
        name="unit",
        rig=rig,
        axes=("x",),
        out_dir=tmp_path,
        chirp=ChirpSpec(10.0, 400.0, 0.2, 0.08),
        multisine=MultisineSpec(
            f_start=10.0,
            f_end=400.0,
            lines=40,
            period=1.0,
            amplitude_fraction=0.1,
            periods=6,
            settle_periods=2,
            pre_emphasis_db_oct=0.0,
            pre_emphasis_pivot=100.0,
        ),
    )


def _write_capture(path: Path, config: ExperimentConfig) -> None:
    spec = config.multisine
    lines = ex.log_spaced_lines(
        spec.f_start, spec.f_end, spec.lines, 1.0 / spec.period
    )
    one = ex.multisine(FS, spec.period, lines)
    dac = np.tile(one, spec.settle_periods + spec.periods)

    # Resonator at 100 Hz, zeta 0.05.
    wn = 2.0 * np.pi * 100.0
    r = float(np.exp(-0.05 * wn / FS))
    theta = float(wn * np.sqrt(1.0 - 0.05**2) / FS)
    a1 = -2.0 * r * float(np.cos(theta))
    a2 = r**2
    b0 = 1.0 + a1 + a2
    pos = np.zeros_like(dac)
    for n in range(len(dac)):
        p1 = pos[n - 1] if n >= 1 else 0.0
        p2 = pos[n - 2] if n >= 2 else 0.0
        pos[n] = b0 * dac[n] - a1 * p1 - a2 * p2

    ts = np.arange(len(dac)) / FS
    with h5py.File(path, "w") as f:
        f["PGEN.OUT.Value"] = dac
        f["INENC1.VAL.Value"] = pos
        f["INENC2.VAL.Value"] = np.zeros_like(dac)
        f["INENC3.VAL.Value"] = np.zeros_like(dac)
        f["PCAP.TS_START.Value"] = ts


def test_analyse_capture_recovers_resonance(tmp_path: Path):
    config = _config(tmp_path)
    h5 = tmp_path / "x_multisine.h5"
    _write_capture(h5, config)

    response = analyse_capture(config, "x", "multisine", str(h5))
    assert response.resonances
    assert abs(response.resonances[0][0] - 100.0) < 10.0
    assert float(response.coherence.mean()) > 0.99

    section = frf_section("x", "multisine", response, ["x.svg"])
    assert section["title"] == "x - multisine"
    assert any("coherence" in note.lower() for note in section["notes"])


def test_dry_run_writes_preview_without_hardware(tmp_path: Path):
    config = _config(tmp_path)
    written = asyncio.run(run_recon(config, dry_run=True))

    assert (config.record_dir() / "manifest.json").exists()
    assert all(p.exists() for p in written)
    manifest = json.loads((config.record_dir() / "manifest.json").read_text())
    assert "x" in manifest["axes"]
