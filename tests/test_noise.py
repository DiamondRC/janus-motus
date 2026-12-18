"""
Noise-floor captures: timing with PGEN, the loop left open, and the stats.
"""

import asyncio
from collections.abc import Awaitable, Callable
from pathlib import Path

import h5py
import numpy as np
import pytest
from tests.test_drive import RIG, FakePanda

from janus_motus.config import ExperimentConfig
from janus_motus.experiment import run_noise
from janus_motus.noise import (
    amplitude_spectrum,
    noise_stats,
    stats_at_rates,
    strongest_lines,
)


def test_stats_are_about_the_mean_as_the_report_quotes_them():
    position = np.array([1000.0, 1010.0, 990.0, 1000.0])
    st = noise_stats(position, 20_000.0)

    assert st.mean == pytest.approx(1000.0)
    assert (st.min, st.max, st.span) == pytest.approx((-10.0, 10.0, 20.0))


def test_a_20khz_capture_is_also_given_at_the_reports_5khz():
    position = np.zeros(20_000)
    position[1] = 50.0  # between 5 kHz samples, so only 20 kHz sees it

    full, report = stats_at_rates(position, 20_000.0)

    assert report.rate_hz == 5000.0 and report.n == 5000
    assert full.span == pytest.approx(50.0)
    assert report.span == pytest.approx(0.0)


def test_the_spectrum_reads_a_sinusoids_amplitude_at_its_frequency():
    rate = 5000.0
    t = np.arange(50_000) / rate
    x = 12.0 * np.sin(2 * np.pi * 24.0 * t) + 4.0 * np.sin(2 * np.pi * 50.0 * t)

    lines = strongest_lines(*amplitude_spectrum(x, rate), count=2)

    assert [round(f) for f, _ in lines] == [24, 50]
    assert lines[0][1] == pytest.approx(12.0, rel=0.02)
    assert lines[1][1] == pytest.approx(4.0, rel=0.02)


class NoisyPanda(FakePanda):
    """
    Writes a capture of three still encoders with a 24 Hz line on x.
    """

    async def capture(
        self, file_path: str, start: Callable[[], Awaitable[None]]
    ) -> list[str]:
        files = await super().capture(file_path, start)
        n = 2 * 20_000 + 1
        t = np.arange(n) / 20_000.0
        with h5py.File(file_path, "w") as f:
            f["PGEN1.OUT.Value"] = np.zeros(n)
            x_nm = 500.0 + 30.0 * np.sin(2 * np.pi * 24.0 * t)
            f["INENC1.VAL.Value"] = x_nm / 0.256 * self.scale("INENC1.VAL")
            f["INENC2.VAL.Value"] = np.full(n, -1000.0) * self.scale("INENC2.VAL")
            f["PID1.REAL_OUTPUT.Value"] = np.zeros(n)
            f["PCAP.TS_START.Value"] = t

        return files


def _config(tmp_path: Path) -> ExperimentConfig:
    return ExperimentConfig(name="noise", rig=RIG, axes=("x", "y"), out_dir=tmp_path)


def test_an_open_loop_noise_run_never_releases_the_pid(tmp_path: Path):
    panda = NoisyPanda()

    written = asyncio.run(
        run_noise(_config(tmp_path), 2.0, label="amp off", panda=panda)
    )

    assert all(p.exists() for p in written)
    assert ("put", "PID1.INIT", "ZERO") not in panda.calls
    assert ("put", "PGEN1.TABLE", "table[20000]") in panda.calls
    assert panda.calls[-2:] == [("put", "INENC2.VAL.SCALE", "1"), ("disarm",)]

    report = (tmp_path / "noise" / "latest" / "report.md").read_text()
    assert "loop open: PID1 held in reset" in report
    assert "Label: amp off" in report
    assert "24.0 Hz (30.0 nm)" in report
    assert "CK3M amp off (Table 1): std 56.678" in report
    assert "WARNING" not in report
    # Each encoder's scale under its own axis; the link lines only once.
    assert report.count("INENC2.VAL captured at SCALE") == 1
    assert report.count("INENC1.VAL captured at SCALE") == 1
    assert report.count("Feedback link") <= 1


def test_a_hold_run_releases_the_pid_onto_zero(tmp_path: Path):
    panda = NoisyPanda()

    asyncio.run(run_noise(_config(tmp_path), 2.0, hold=True, panda=panda))

    assert ("put", "PID1.INIT", "ZERO") in panda.calls
    report = (tmp_path / "noise" / "latest" / "report.md").read_text()
    assert "closed-loop hold" in report


def test_a_capture_longer_than_pgens_table_is_refused(tmp_path: Path):
    with pytest.raises(ValueError, match="table holds"):
        asyncio.run(run_noise(_config(tmp_path), 200.0, panda=NoisyPanda()))
    assert not (tmp_path / "noise").exists()


def test_one_broad_resonance_is_listed_once():
    freqs = np.arange(0.0, 20.0, 0.02)
    # Two bumps 0.3 Hz apart on one resonance, and a separate line at 15 Hz.
    amplitude = (
        40.0 * np.exp(-(((freqs - 9.8) / 0.05) ** 2))
        + 35.0 * np.exp(-(((freqs - 10.1) / 0.05) ** 2))
        + 10.0 * np.exp(-(((freqs - 15.0) / 0.05) ** 2))
    )

    lines = strongest_lines(freqs, amplitude, count=3)

    assert [round(f, 1) for f, _ in lines] == [9.8, 15.0]
