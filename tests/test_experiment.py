"""
Recon analysis on a synthetic capture, and the hardware-free dry run.
"""

import asyncio
import dataclasses
import json
from pathlib import Path
from typing import Any

import h5py
import numpy as np
import pytest

from janus_motus import excitation as ex
from janus_motus.config import ChirpSpec, ExperimentConfig, MultisineSpec
from janus_motus.experiment import (
    analyse_capture,
    band_edges,
    chirp_notes,
    coherent_peaks,
    frf_section,
    reanalyse_recon,
    run_recon,
)
from janus_motus.frf import FRF
from janus_motus.rig import AxisWiring, PidSpec, RigSpec
from janus_motus.rig.plant import LinearPlant, Mode
from rigs import SimBoard

FS = 2000.0


def _config(tmp_path: Path) -> ExperimentConfig:
    rig = RigSpec(
        name="testrig",
        panda_address="panda-test",
        sample_rate_hz=FS,
        axes=(
            AxisWiring(
                "x",
                "INENC1.VAL",
                500.0,
                dac="FMC_ACQ427.OUT.VAL1",
                safe_travel=600000.0,
            ),
            AxisWiring(
                "y",
                "INENC2.VAL",
                500.0,
                dac="FMC_ACQ427.OUT.VAL2",
                safe_travel=600000.0,
            ),
            AxisWiring(
                "z",
                "INENC3.VAL",
                500.0,
                dac="FMC_ACQ427.OUT.VAL3",
                safe_travel=600000.0,
            ),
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
    spec = config.require_multisine()
    lines = ex.log_spaced_lines(spec.f_start, spec.f_end, spec.lines, 1.0 / spec.period)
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

    assert (config.latest_run_dir() / "manifest.json").exists()
    assert all(p.exists() for p in written)
    manifest = json.loads((config.latest_run_dir() / "manifest.json").read_text())
    assert "x" in manifest["axes"]


def resonator_plant(rig: RigSpec) -> LinearPlant:
    """
    The recon pipeline's test stage: every axis answers through a 100 Hz
    mode (zeta 0.05), 1000 encoder counts per command count; the next axis
    picks up a tenth of it.
    """

    g = 1000.0 * rig.pm_per_count / 1e6  # um per count
    names = rig.axis_names
    gain = [[0.0] * len(names) for _ in names]
    for i in range(len(names)):
        gain[i][i] = g
        others = [j for j in range(len(names)) if j != i]
        gain[others[0]][i] = 0.1 * g
    return LinearPlant(
        names,
        tuple(tuple(row) for row in gain),
        {a: Mode(100.0, 0.05) for a in names},
    )


class SimulatedStage(SimBoard):
    """
    A simulated board playing the rig through resonator_plant. PGEN steps
    at the drive rate and PCAP samples at the capture rate, as on the rig,
    so a table built at the wrong rate comes out at the wrong frequencies.
    An axis the drive does not reach reads only noise (1 count rms).
    """

    def __init__(self, rig: RigSpec):
        super().__init__(rig, resonator_plant(rig))

    @property
    def table(self) -> list[str]:
        """
        The last table loaded into the rig's PGEN ([] if none).
        """

        return self.tables.get(self.rig.pgen_block, [])

    @property
    def driven(self) -> str:
        """
        The command output the last capture drove ("" if none).
        """

        return self.routed[0] if self.routed else ""

    async def capture(self, file_path: str, start: Any) -> list[str]:
        files = await super().capture(file_path, start)
        rng = np.random.default_rng(7)
        with h5py.File(file_path, "r+") as f:
            for axis in self.rig.axes:
                key = f"{axis.encoder}.Value"
                y = np.asarray(f[key], np.float64)
                if not np.any(y):
                    del f[key]
                    f[key] = rng.normal(0.0, 1.0, y.size)

        return files


def _rig_with_loop(tmp_path: Path) -> ExperimentConfig:
    config = _config(tmp_path)
    axes = tuple(
        AxisWiring(a.name, a.encoder, 500.0, dac=f"OUTENC{i + 1}.VAL")
        for i, a in enumerate(config.rig.axes)
    )
    rig = dataclasses.replace(
        config.rig,
        axes=axes,
        pid=PidSpec("PID1", FS / 2, "PGEN.OUT", "INENC1.VAL"),
    )
    spec = dataclasses.replace(config.require_multisine(), period=0.5, periods=8)

    return dataclasses.replace(config, rig=rig, axes=("x", "y"), multisine=spec)


def test_recon_sees_every_line_through_a_simulated_stage(tmp_path: Path):
    config = _rig_with_loop(tmp_path)
    asyncio.run(run_recon(config, panda=SimulatedStage(config.rig)))  # type: ignore[arg-type]

    record = config.latest_run_dir()
    report = (record / "report.md").read_text()
    # Played at the PID rate, built at the PID rate: every line where designed.
    assert report.count("every line present in the captured") == 2
    assert "x (driven): seen at >= 20 dB SNR on every line" in report
    assert "y (cross): seen at >= 20 dB SNR on every line" in report
    assert (
        "z (cross): seen at >=" in report
        and "z (cross): seen at >= 20 dB SNR on every" not in report
    )

    data = np.load(record / "x_multisine_frf.npz")
    peak = float(data["freqs"][np.argmax(np.abs(data["H_x"]))])
    assert abs(peak - 100.0) < 15.0
    assert np.allclose(np.abs(data["H_y"]), 0.1 * np.abs(data["H_x"]), rtol=1e-6)
    assert (record / "y_multisine_lines.csv").exists()
    assert (record / "x_multisine_lines.svg").exists()


def test_recon_refuses_an_axis_with_no_command_output(tmp_path: Path):
    config = _rig_with_loop(tmp_path)
    rig = dataclasses.replace(
        config.rig,
        axes=(dataclasses.replace(config.rig.axes[0], dac=None), *config.rig.axes[1:]),
    )
    config = dataclasses.replace(config, rig=rig)
    with pytest.raises(ValueError, match="no dac"):
        asyncio.run(run_recon(config, panda=SimulatedStage(rig)))  # type: ignore[arg-type]
    assert not config.record_dir().exists()


def test_a_chirp_is_reported_over_its_sweep_only(tmp_path: Path):
    config = _rig_with_loop(tmp_path)
    asyncio.run(run_recon(config, panda=SimulatedStage(config.rig)))  # type: ignore[arg-type]

    record = config.latest_run_dir()
    with np.load(record / "x_chirp_frf.npz") as chirp:
        assert chirp["freqs"].min() >= 10.0 and chirp["freqs"].max() <= 400.0
    report = (record / "report.md").read_text()
    assert "x (driven): share of bins with coherence >= 0.9: 10-20 " in report


def test_a_recon_run_is_reanalysed_in_place(tmp_path: Path):
    config = _rig_with_loop(tmp_path)
    asyncio.run(run_recon(config, panda=SimulatedStage(config.rig)))  # type: ignore[arg-type]
    record = config.latest_run_dir()
    first = (record / "report.md").read_text()

    written = reanalyse_recon(config, record)

    assert (record / "report_original.md").read_text() == first
    report = (record / "report.md").read_text()
    assert "Re-analysed from the run's captures" in report
    assert report.count("every line present in the captured") == 2
    assert record / "x_multisine_lines.csv" in written

    # Again: the first report stays the one kept.
    reanalyse_recon(config, record)
    assert (record / "report_original.md").read_text() == first


def test_reanalysis_refuses_a_config_changed_since_the_run(tmp_path: Path):
    config = _rig_with_loop(tmp_path)
    asyncio.run(run_recon(config, panda=SimulatedStage(config.rig)))  # type: ignore[arg-type]
    record = config.latest_run_dir()
    changed = dataclasses.replace(
        config,
        multisine=dataclasses.replace(
            config.require_multisine(), amplitude_fraction=0.05
        ),
    )

    with pytest.raises(ValueError, match="config has changed"):
        reanalyse_recon(changed, record)
    assert not (record / "report_original.md").exists()


def test_band_edges_step_1_2_5_between_the_ends():
    assert band_edges(5.0, 2500.0) == [5, 10, 20, 50, 100, 200, 500, 1000, 2000, 2500]
    assert band_edges(10.0, 400.0) == [10, 20, 50, 100, 200, 400]


def test_chirp_notes_give_the_coherent_share_per_band():
    freqs = np.arange(10.0, 401.0, 10.0)
    coherence = np.where(freqs < 100.0, 1.0, 0.0)
    coherence[freqs == 300.0] = 1.0  # a stray bin is a share, not a ceiling
    r = FRF(freqs, np.ones_like(freqs), np.zeros_like(freqs), coherence, 0.0, [])

    (note,) = chirp_notes({"x": r}, "x", (10.0, 400.0))

    assert "10-20 100%, 20-50 100%, 50-100 100%, 100-200 0%" in note
    assert "200-400 5%" in note


def test_a_chirp_peak_counts_only_where_the_estimate_is_coherent():
    freqs = np.array([10.0, 20.0, 30.0])
    r = FRF(
        freqs,
        np.ones(3),
        np.zeros(3),
        np.array([0.95, 0.2, 0.99]),
        0.0,
        [(10.0, 9.0), (20.0, 30.0), (30.0, 5.0)],
    )

    assert coherent_peaks(r) == [(10.0, 9.0), (30.0, 5.0)]


def test_open_loop_tables_are_built_at_the_open_loop_rate(tmp_path: Path):
    config = _rig_with_loop(tmp_path)
    assert config.rig.drive_rate_hz == config.rig.pgen_rate_hz
    faster = dataclasses.replace(
        config,
        rig=dataclasses.replace(
            config.rig, open_loop_rate_hz=2 * config.rig.pgen_rate_hz
        ),
    )

    from janus_motus.preview import build_chirp, build_multisine

    assert build_chirp(faster, "x").sample_rate == 2 * config.rig.pgen_rate_hz
    built = build_multisine(faster, "x")
    assert built.sample_rate == 2 * config.rig.pgen_rate_hz
    assert len(built.table) == 2 * len(build_multisine(config, "x").table) - 1


def test_capture_gaps_counts_dropped_samples(tmp_path: Path):
    from janus_motus.experiment import capture_gaps

    ts = np.arange(100) / 1000.0
    h5 = tmp_path / "c.h5"
    with h5py.File(h5, "w") as f:
        f["PCAP.TS_START.Value"] = np.delete(ts, [10, 50, 51])

    assert capture_gaps(str(h5)) == (96, 3)


def test_a_multisine_too_long_for_one_table_repeats_one_period(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
):
    config = _rig_with_loop(tmp_path)
    period_rows = int(config.rig.drive_rate_hz * config.require_multisine().period)
    monkeypatch.setattr(ex, "PGEN_TABLE_ROWS", 2 * period_rows)
    stage = SimulatedStage(config.rig)

    asyncio.run(run_recon(config, panda=stage))  # type: ignore[arg-type]

    spec = config.require_multisine()
    assert len(stage.table) == period_rows
    assert stage.fields["PGEN.REPEATS"] == str(spec.settle_periods + spec.periods)
    # It starts and ends next to zero, not with a jump.
    first, last = float(stage.table[0]), float(stage.table[-1])
    assert abs(first) + abs(last) < 0.2 * config.rig.axis("y").safe_amplitude
    report = (config.latest_run_dir() / "report.md").read_text()
    assert "x (driven): seen at >= 20 dB SNR on every line" in report


def test_the_quietest_crossing_starts_the_period_next_to_zero():
    t = np.arange(1000) / 1000.0
    x = 100.0 * np.sin(2 * np.pi * 3 * t + 1.0) + 30.0 * np.sin(2 * np.pi * 7 * t)

    rotated = ex.from_quietest_crossing(x)

    assert np.sign(rotated[-1]) != np.sign(rotated[0]) or rotated[0] == 0.0
    assert (
        abs(rotated[0]) + abs(rotated[-1])
        <= np.min(np.abs(x) + np.abs(np.roll(x, 1))) + 1e-9
    )
    assert sorted(rotated) == sorted(x)


def test_recon_refuses_a_table_longer_than_pgen_holds(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
):
    config = _rig_with_loop(tmp_path)
    monkeypatch.setattr(ex, "PGEN_TABLE_ROWS", 10)

    with pytest.raises(ValueError, match="more than one PGEN table holds"):
        asyncio.run(run_recon(config, panda=SimulatedStage(config.rig)))  # type: ignore[arg-type]
    assert not config.record_dir().exists()


def test_reanalysis_uses_the_rate_the_run_was_captured_at(tmp_path: Path):
    config = _rig_with_loop(tmp_path)
    faster = config.with_capture_rate(2 * config.rig.sample_rate_hz)
    asyncio.run(run_recon(faster, panda=SimulatedStage(faster.rig)))  # type: ignore[arg-type]
    record = faster.latest_run_dir()

    reanalyse_recon(config, record)  # the rig file's own, slower, rate

    report = (record / "report.md").read_text()
    assert f"capture rate: {faster.rig.sample_rate_hz:g} Hz" in report
    assert report.count("every line present in the captured") == 2


def test_recon_without_a_chirp_plays_only_the_multisine(tmp_path: Path):
    config = dataclasses.replace(_rig_with_loop(tmp_path), chirp=None)
    stage = SimulatedStage(config.rig)

    asyncio.run(run_recon(config, panda=stage))  # type: ignore[arg-type]

    record = config.latest_run_dir()
    assert not list(record.glob("*_chirp*"))
    report = (record / "report.md").read_text()
    assert "- chirp" not in report
    assert report.count("every line present in the captured") == 2

    reanalyse_recon(config, record)
    assert "Re-analysed" in (record / "report.md").read_text()


def test_a_raised_envelope_is_only_for_high_bands_within_the_rig_cap(
    tmp_path: Path,
):
    from janus_motus.preview import build_multisine

    config = _rig_with_loop(tmp_path)
    spec = dataclasses.replace(config.require_multisine(), envelope_counts=900.0)
    raised = dataclasses.replace(config, multisine=spec)
    with pytest.raises(ValueError, match="allows no raised envelope"):
        build_multisine(raised, "x")

    rig = dataclasses.replace(
        config.rig, max_command_counts=1000.0, raised_command_min_hz=50.0
    )
    with pytest.raises(ValueError, match="every line at or above 50 Hz"):
        build_multisine(dataclasses.replace(raised, rig=rig), "x")

    high = dataclasses.replace(spec, f_start=100.0)
    built = build_multisine(dataclasses.replace(raised, rig=rig, multisine=high), "x")
    assert built.waveform.envelope == 900.0
    assert abs(built.waveform.peak - 900.0 * high.amplitude_fraction) < 1e-6

    over = dataclasses.replace(high, envelope_counts=1500.0)
    with pytest.raises(ValueError, match="over the rig's max_command_counts"):
        build_multisine(dataclasses.replace(raised, rig=rig, multisine=over), "x")


def test_spans_never_run_over_a_line_left_out():
    from janus_motus.experiment import spans

    freqs = np.array([8371.0, 8555.0, 8742.0, 8933.0, 9129.0, 9329.0, 9533.0])
    below = np.array([True, False, False, True, False, False, True])

    assert spans(freqs, below) == "8,371, 8,933, 9,533 Hz"
    assert spans(freqs, np.ones(7, bool)) == "8,371-9,533 Hz"
    assert spans(freqs, np.zeros(7, bool)) == "none"
