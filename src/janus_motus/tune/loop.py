"""
SERVO_PID1's linear loop on one axis of the stage model (channel 0: the
model reordered for the PID's axis, StageModel.for_axis).

The PID's feedback on the measured position y (nm), u = -C(z) y, is
identified from the bit-exact model (pid_model.ServoPid) rather than written
down: fitted to its response to a random position, setpoint still, as a few
taps and the integrator,
    C(z) = -(sum_k g_k z^-k + c / (1 - 1/z)),
so every gain, KD and KV included, enters exactly as the FPGA computes it
(the hand-written KP + (KV + KD) DT_INV (1 - 1/z) + KI DT / (1 - 1/z) missed
KD's scale: 0.22 against 0.83 counts/nm at 300 Hz for one gain set,
2026-12-15). The feedforward does not touch the loop. The loop gain adds
the 10 kHz hold, the
command's compute delay and the encoder's mean age (half an update period):
    L = C(z) P_xx(f) sinc(f T) e^{-j pi f T} e^{-j w (compute + age)}
and S = 1 / (1 + L), the error's response to a position disturbance. Its
peak is the resonance the hardware shows (~24 Hz at the rig gains).

Perturbed plants (stage gain, extra delay, floor-damped modes lighter)
give the robustness term: the worst peak over them. |S| does not show
instability: closed_loop_growth gives the closed loop's slowest pole on each
(a slowly growing mode included), and the objective also runs a short
time-domain step (objective.py).
"""

from __future__ import annotations

from dataclasses import dataclass
from functools import lru_cache

import numpy as np

from janus_motus.pid_model import ServoPid
from janus_motus.stage_sim import DEFAULT_ENCODER, EncoderTiming, StageModel

TICK_S = 1e-4
FREQS = np.geomspace(1.0, 4_000.0, 1500)


@dataclass(frozen=True)
class Perturbation:
    """
    A plant the tune must also survive: stage gain x 'gain', 'delay_s' more,
    and every measured mode's residues (StageModel.with_modes, info
    measured_modes) x 'measured_residue' (magnitude and phase: what one
    pole shift measures to maybe 20-30%).
    """

    gain: float = 1.0
    delay_s: float = 0.0
    measured_residue: complex = 1.0

    @property
    def label(self) -> str:
        out = f"gain x{self.gain:g}, +{self.delay_s * 1e6:g} us"
        if self.measured_residue != 1.0:
            m = abs(self.measured_residue)
            deg = np.degrees(np.angle(self.measured_residue))
            out += f", measured modes x{m:.2g} at {deg:+.0f} deg"
        return out

    def model(self, base: StageModel) -> StageModel:
        out = base
        measured = list(base.info.get("measured_modes", []))
        if self.measured_residue != 1.0 and measured:
            res = base.residues.copy()
            res[:, :, measured] *= self.measured_residue
            out = StageModel(base.poles, res, base.direct, base.info)
        if self.gain == 1.0:
            return out
        return StageModel(
            out.poles, out.residues * self.gain, out.direct * self.gain, out.info
        )


NOMINAL = Perturbation()
_ROT = np.exp(1j * np.radians(25.0))
DEFAULT_PERTURBATIONS = (
    Perturbation(gain=0.8),
    Perturbation(gain=1.25),
    Perturbation(delay_s=20e-6),
    # Measured modes (none unless a plan's plant_modes names some): their
    # residues from one pole shift, so 30% and 25 degrees either way.
    Perturbation(measured_residue=1.3 * _ROT),
    Perturbation(measured_residue=1.3 / _ROT),
)


TAPS = 12  # the response's taps before the integrator's step
ID_TICKS = 3000  # identification length
ID_COUNTS = 4000  # largest position excitation tried, counts
MAX_RESPONSE = 3000.0  # DAC counts: kept under the output clamp


@lru_cache(maxsize=8192)
def _taps(key: tuple[tuple[str, float], ...]) -> tuple[np.ndarray, float]:
    """
    Least squares on a random excitation: u[k] = sum_i g_i y[k-i] + c S[k],
    S the running sum of y. The excitation is white +-1 noise (its running
    sum wanders, which is what shows the integrator), large enough that the
    output's 1-count rounding averages out, scaled down until the output
    stays off the clamp and the fit explains it to a few counts (a clamped
    integrator would not fit).
    """

    gains = dict(key)
    shape = np.random.default_rng(0).choice([-1.0, 1.0], ID_TICKS)
    amp = float(ID_COUNTS)
    while True:
        pos = np.round(amp * shape).astype(int)
        pid = ServoPid(gains)
        u = np.array([pid.tick(int(q), 0) for q in pos], float)
        y = pos * 0.256
        n = len(y)
        cols = [np.concatenate([np.zeros(i), y[: n - i]]) for i in range(TAPS)]
        cols.append(np.cumsum(y))
        a = np.stack(cols, axis=1)[TAPS:]
        coef = np.linalg.lstsq(a, u[TAPS:], rcond=None)[0]
        misfit = float(np.sqrt(np.mean((a @ coef - u[TAPS:]) ** 2)))
        clear = np.abs(u).max() <= MAX_RESPONSE and misfit <= 2.0
        if clear or amp <= 2:
            break
        amp = max(2.0, amp * min(MAX_RESPONSE / np.abs(u).max(), 1.0) / 2)
    return coef[:TAPS], float(coef[TAPS])


def controller_taps(gains: dict[str, float]) -> tuple[np.ndarray, float]:
    """
    The PID's linear feedback, identified from the bit-exact model (_taps):
    u[k] = sum_i g_i y[k-i] + c sum_{j<=k} y[j] (y nm, u DAC counts). Cached.
    """

    return _taps(tuple(sorted((k, float(v)) for k, v in gains.items())))


def controller_frf(gains: dict[str, float], f: np.ndarray) -> np.ndarray:
    """C(f), u = -C y: the identified taps (controller_taps)."""

    g, c = controller_taps(gains)
    z1 = np.exp(-2j * np.pi * np.asarray(f) * TICK_S)  # 1/z
    fir = sum(gk * z1**k for k, gk in enumerate(g))
    return -(fir + c / (1.0 - z1))


def plant_frf(
    model: StageModel,
    f: np.ndarray,
    compute_s: float = 13e-6,
    encoder: EncoderTiming = DEFAULT_ENCODER,
    p: Perturbation = NOMINAL,
) -> np.ndarray:
    """x's command (counts) to what the PID reads (nm), as the loop sees it."""

    f = np.asarray(f)
    w = 2 * np.pi * f
    hold = np.sinc(f * TICK_S) * np.exp(-1j * np.pi * f * TICK_S)
    age = 0.5 / encoder.update_hz
    delay = np.exp(-1j * w * (compute_s + age + p.delay_s))
    return p.gain * model.frf(f)[:, 0, 0] * hold * delay


def sensitivity(
    model: StageModel,
    gains: dict[str, float],
    f: np.ndarray = FREQS,
    p: Perturbation = NOMINAL,
    compute_s: float = 13e-6,
) -> np.ndarray:
    loop = controller_frf(gains, f) * plant_frf(model, f, compute_s, p=p)
    return 1.0 / (1.0 + loop)


def closed_loop_growth(
    model: StageModel,
    gains: dict[str, float],
    p: Perturbation = NOMINAL,
    compute_s: float = 13e-6,
    encoder: EncoderTiming = DEFAULT_ENCODER,
) -> tuple[float, float]:
    """
    The loop's slowest-decaying closed-loop pole: (growth rate 1/s, Hz);
    a rate >= 0 is unstable. Exact for the linear loop (channel 0 of the
    model, the others' commands 0) at the 10 kHz tick, however slowly a mode
    grows, where a time-domain step sees only what grows within it.

    The plant is discretised exactly per mode with the command held: the
    loop delay (compute + the encoder's mean age + p.delay_s, under one
    tick) splits each tick between the previous command and the new one.
    The controller is controller_taps' (the bit-exact PID's own response).
    """

    m = p.model(model)
    tick = TICK_S
    d = compute_s + 0.5 / encoder.update_hz + p.delay_s
    if not 0.0 <= d < tick:
        raise ValueError(f"loop delay {d * 1e6:.0f} us is not within one tick")
    poles = np.concatenate([m.poles, np.conj(m.poles)])
    r = np.concatenate([m.residues[0, 0], np.conj(m.residues[0, 0])])
    feed = float(m.direct[0, 0].real)
    ad = np.exp(poles * tick)
    b_new = r * (np.exp(poles * (tick - d)) - 1.0) / poles  # u over [d, tick)
    b_old = r * (ad - np.exp(poles * (tick - d))) / poles  # previous u, [0, d)
    g, c = controller_taps(gains)
    n, taps = len(poles), len(g)
    integ = abs(c) > 1e-15
    # State [x (n), u_prev, y[k-1] .. y[k-taps+1], J (the integrator's sum
    # of y up to k-1, when c != 0)]. y = sum x + feed u_prev;
    # u = sum_i g_i y[k-i] + c (J + y).
    iu = n
    iy = n + 1  # y[k-1] at iy, y[k-i] at iy + i - 1
    ij = iy + taps - 1
    k = ij + (1 if integ else 0)
    y_row = np.zeros(k, complex)
    y_row[:n] = 1.0
    y_row[iu] = feed
    u_row = (g[0] + c) * y_row
    for i in range(1, taps):
        u_row[iy + i - 1] += g[i]
    if integ:
        u_row[ij] += c
    a = np.zeros((k, k), complex)
    a[:n, :n] = np.diag(ad)
    a[:n] += np.outer(b_new, u_row)
    a[:n, iu] += b_old
    a[iu] = u_row
    if taps > 1:
        a[iy] = y_row
        for i in range(2, taps):
            a[iy + i - 1, iy + i - 2] = 1.0
    if integ:
        a[ij] = y_row
        a[ij, ij] += 1.0
    z = np.linalg.eigvals(a)
    z = z[np.abs(z) > 1e-12]
    i = int(np.argmax(np.abs(z)))
    return float(np.log(np.abs(z[i])) / tick), float(
        abs(np.angle(z[i])) / (2 * np.pi * tick)
    )


def peak_db(
    model: StageModel, gains: dict[str, float], p: Perturbation = NOMINAL
) -> tuple[float, float]:
    """The sensitivity peak (dB) and where it is (Hz)."""

    s = np.abs(sensitivity(model, gains, p=p))
    i = int(np.argmax(s))
    return float(20 * np.log10(s[i])), float(FREQS[i])


__all__ = [
    "DEFAULT_PERTURBATIONS",
    "closed_loop_growth",
    "controller_taps",
    "NOMINAL",
    "Perturbation",
    "controller_frf",
    "peak_db",
    "plant_frf",
    "sensitivity",
]
