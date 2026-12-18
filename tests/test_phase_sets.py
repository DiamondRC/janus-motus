"""
Phase sets: independent random-phase multisines whose spread tells
nonlinear distortion from noise.
"""

import asyncio
import dataclasses
from pathlib import Path
from typing import Any

import h5py
import numpy as np
import pytest
from tests.test_experiment import SimulatedStage
from tests.test_experiment import (
    _rig_with_loop as rig_with_loop,  # pyright: ignore[reportPrivateUsage]
)

from janus_motus.config import ExperimentConfig
from janus_motus.experiment import reanalyse_recon, run_recon
from janus_motus.frf import FRF, best_linear_approximation, spread_threshold
from janus_motus.preview import build_multisines


class NoisyStage(SimulatedStage):
    """
    The simulated stage with noise on the driven axis's encoder and, if
    'cubic', a static cubic term: y + cubic * y^3 / y_rms^2.
    """

    def __init__(self, rig: Any, noise: float, cubic: float = 0.0):
        super().__init__(rig)
        self.noise, self.cubic = noise, cubic
        self.rng = np.random.default_rng(11)

    async def capture(self, file_path: str, start: Any) -> list[str]:
        files = await super().capture(file_path, start)
        encoder = next(a.encoder for a in self.rig.axes if a.dac == self.driven)
        with h5py.File(file_path, "r+") as f:
            key = f"{encoder}.Value"
            y = np.asarray(f[key], np.float64)
            rms = float(np.sqrt(np.mean(y**2)))
            y = y + self.cubic * y**3 / rms**2
            y = y + self.rng.normal(0.0, self.noise, y.size)
            del f[key]
            f[key] = y

        return files


def _config(tmp_path: Path, sets: int = 6) -> ExperimentConfig:
    config = dataclasses.replace(rig_with_loop(tmp_path), chirp=None, axes=("x",))
    spec = dataclasses.replace(
        config.require_multisine(),
        lines=0,
        lines_per_octave=6,
        periods=4,
        phase_sets=sets,
        phase_seed=3,
    )

    return dataclasses.replace(config, multisine=spec)


def test_phase_sets_share_lines_and_amplitudes_but_not_phases(tmp_path: Path):
    config = _config(tmp_path)
    sets = build_multisines(config, "x")

    assert [b.stem for b in sets] == [f"x_multisine_p{m}" for m in range(1, 7)]
    for b in sets[1:]:
        assert np.allclose(b.line_amplitudes, sets[0].line_amplitudes)
        assert not np.allclose(b.waveform.samples, sets[0].waveform.samples)
    spec = config.require_multisine()
    target = spec.amplitude_fraction * sets[0].waveform.envelope
    assert abs(max(b.waveform.peak for b in sets) - target) < 1e-9 * target
    assert all(b.waveform.peak <= target * (1 + 1e-9) for b in sets)
    # Played and seen at the same amplitude, line by line.
    n = sets[0].waveform.samples.size
    for b in sets:
        spectrum = 2 * np.abs(np.fft.rfft(b.waveform.samples)) / n
        bins = np.round(b.freqs * spec.period).astype(int)
        assert np.allclose(spectrum[bins], b.line_amplitudes, rtol=1e-6)


def _frf(g: np.ndarray, snr_db: float) -> FRF:
    f = np.arange(1.0, g.size + 1)
    return FRF(
        f,
        np.abs(g),
        np.degrees(np.angle(g)),
        np.ones(g.size),
        0.0,
        [],
        snr_db=np.full(g.size, snr_db),
    )


def test_the_bla_splits_spread_into_noise_and_distortion():
    rng = np.random.default_rng(1)
    lines, sets, sigma_s = 400, 8, 0.05  # distortion 5% of the response: -26 dB

    def realisation() -> np.ndarray:
        noise = 0.01 * (rng.normal(size=lines) + 1j * rng.normal(size=lines)) / 2**0.5
        dist = sigma_s * (rng.normal(size=lines) + 1j * rng.normal(size=lines)) / 2**0.5
        return 1.0 + dist + noise

    # SNR 40 dB: each set's noise std is 1% of the response.
    nonlinear = best_linear_approximation(
        [_frf(realisation(), 40.0) for _ in range(sets)]
    )
    assert abs(float(np.median(nonlinear.distortion_db)) - (-26.0)) < 2.0
    assert abs(float(np.median(nonlinear.noise_db)) + 40.0) < 0.1
    assert nonlinear.distortion_detected.mean() > 0.95

    sigma_s = 0.0
    linear = best_linear_approximation([_frf(realisation(), 40.0) for _ in range(sets)])
    assert linear.distortion_detected.mean() < 0.1  # 5% by chance


def test_one_set_cannot_tell_distortion_from_noise():
    bla = best_linear_approximation([_frf(np.ones(5, complex), 30.0)])
    assert not bla.distortion_detected.any()
    assert spread_threshold(1) == float("inf")


@pytest.mark.parametrize(("cubic", "nonlinear"), [(0.0, False), (0.05, True)])
def test_a_recon_with_phase_sets_finds_distortion_only_when_there(
    tmp_path: Path, cubic: float, nonlinear: bool
):
    config = _config(tmp_path)
    asyncio.run(
        run_recon(config, panda=NoisyStage(config.rig, noise=0.5, cubic=cubic))  # type: ignore[arg-type]
    )

    record = config.latest_run_dir()
    assert len(list(record.glob("x_multisine_p*.h5"))) == 6
    with np.load(record / "x_multisine_frf.npz") as data:
        detected = data["distortion_detected_x"]
    report = (record / "report.md").read_text()
    assert "6 of 6 phase sets analysed" in report
    assert "every line of every set present" in report
    if nonlinear:
        assert detected.mean() > 0.7
        assert "x (driven): nonlinear distortion above the noise on" in report
    else:
        assert detected.mean() < 0.3
    assert (record / "x_multisine_x_nonlinear.svg").exists()
    assert (record / "x_multisine_p3_frf.npz").exists()

    reanalyse_recon(config, record)
    with np.load(record / "x_multisine_frf.npz") as again:
        assert np.array_equal(again["distortion_detected_x"], detected)
