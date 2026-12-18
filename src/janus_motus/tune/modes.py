"""
Lightly damped modes, measured on the stage where the modal fit cannot see
them.

The fit (stage_sim.fit_stage) bounds every mode's damping below by its
min_damping (1%): a peak far sharper than the FRF's resolution comes out at
that floor, with a residue fitted to the smeared peak. y's 122.6 Hz mode
(2026-12-15) rang at zeta 1.85e-4, and its y-y residue was 5x smaller and
~70 degrees from the fit's, which flips the sign of what a loop does to it:
the fit said the agnostic y gains damped it, the stage grew it at +0.09/s.

Two measurements fix one mode on one axis:

- open loop (an idle floor, the loop in reset): the mode's own pole, p, from
  the ringing's decay rate and frequency;
- closed loop (any run with known gains): the pole the loop moved it to,
  p + dp. First-order in the loop, the pole moves by
      dp = -r hd C / (1 + C P_rest)
  (r the residue, hd the hold and loop delay, C the PID's identified law,
  P_rest the plant without the mode), so r = -dp (1 + C P_rest) / (hd C).

fit_ringing gives a pole from a band-passed record (the log envelope's and
the unwrapped phase's slopes). A correction is a plan's "plant_modes" entry,
applied by StageModel.with_modes:
    {"near_hz": 122.7, "hz": 122.559, "zeta": 1.85e-4,
     "residues": {"y,y": [re, im]}, "source": "..."}
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Any

import numpy as np

from janus_motus.stage_sim import DEFAULT_ENCODER, StageModel
from janus_motus.tune.loop import TICK_S, controller_frf, plant_frf


@dataclass(frozen=True)
class Ringing:
    rate: float  # 1/s, growth (> 0) or decay (< 0) of the envelope
    hz: float

    @property
    def pole(self) -> complex:
        return complex(self.rate, 2 * np.pi * self.hz)


def fit_ringing(
    signal: np.ndarray, band: tuple[float, float], fs: float = 10_000.0,
    trim_s: float = 0.3,
) -> Ringing:  # fmt: skip
    """A single ringing mode in 'band' (Hz): its envelope's rate and frequency."""

    from scipy.signal import butter, hilbert, sosfiltfilt

    x = np.asarray(signal, float)
    sos = butter(3, band, "band", fs=fs, output="sos")
    b = sosfiltfilt(sos, x - x.mean())
    k = int(trim_s * fs)
    a = np.asarray(hilbert(b))[k : len(b) - k]
    t = np.arange(len(a)) / fs
    rate = float(np.polyfit(t, np.log(np.abs(a)), 1)[0])
    w = float(np.polyfit(t, np.unwrap(np.angle(a)), 1)[0])
    return Ringing(rate, w / (2 * np.pi))


def mode_index(model: StageModel, near_hz: float, tol: float = 0.02) -> int:
    hz = np.abs(model.poles) / (2 * np.pi)
    i = int(np.argmin(np.abs(hz - near_hz)))
    if abs(hz[i] - near_hz) > tol * near_hz:
        raise ValueError(f"no model mode within {tol:.0%} of {near_hz:g} Hz")
    return i


def residue_from_shift(
    model: StageModel,
    gains: dict[str, float],
    near_hz: float,
    open_loop: Ringing,
    closed_loop: Ringing,
    compute_s: float = 13e-6,
) -> complex:
    """
    Channel 0's residue for the mode near 'near_hz' (model reordered for the
    loop's axis), from its pole open loop and under 'gains' (module notes).
    """

    i = mode_index(model, near_hz)
    res = model.residues.copy()
    res[:, :, i] = 0
    rest = StageModel(model.poles, res, model.direct, model.info)
    f = open_loop.hz
    w = 2 * np.pi * f
    hd = (
        np.sinc(f * TICK_S)
        * np.exp(-1j * np.pi * f * TICK_S)
        * np.exp(-1j * w * (compute_s + 0.5 / DEFAULT_ENCODER.update_hz))
    )
    c = controller_frf(gains, np.array([f]))[0]
    p_rest = plant_frf(rest, np.array([f]), compute_s)[0]
    dp = closed_loop.pole - open_loop.pole
    return complex(-dp * (1 + c * p_rest) / (hd * c))


def correction(
    model: StageModel,
    axis: str,
    gains: dict[str, float],
    near_hz: float,
    open_loop: Ringing,
    closed_loop: Ringing,
    source: str,
) -> dict[str, Any]:
    """A plan's plant_modes entry for 'axis' ('model' reordered for it)."""

    r = residue_from_shift(model, gains, near_hz, open_loop, closed_loop)
    w = 2 * np.pi * open_loop.hz
    return {
        "near_hz": near_hz,
        "hz": round(open_loop.hz, 4),
        "zeta": float(f"{-open_loop.rate / w:.4g}"),
        "residues": {f"{axis},{axis}": [round(r.real, 5), round(r.imag, 5)]},
        "source": source,
    }


__all__ = [
    "Ringing",
    "correction",
    "fit_ringing",
    "mode_index",
    "residue_from_shift",
]
