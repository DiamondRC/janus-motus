"""
The NN's local (linearised) controller at moving operating points, and the
closed loop it makes with the measured stage: does the NN's own gain, which
depends on its velocity input, explain which directions ring and at what
frequency?

The controller response (controller_frf): nn_model, bit for bit as the
board computes it, run along a constant-speed reference (an operating
point: direction and speed, or rest) with the stage assumed on it, then
again with a small random-phase multisine added to one axis's position at a
time. The difference between the perturbed and unperturbed commands, at
the multisine's lines, over the perturbation, is the local controller
C(f) [command axis, position axis] in DAC counts per nm. The lines are the
stage FRF's own (whole Hz), the analysis record 1 s, so every line is a
bin; the run is warmed up first so the NN's memory has settled.

The closed loop (closed_loop): the measured MIMO stage response P(f) (nm
per count; the rig's baseline profile) with the controller K = -C (it acts
on the error, reference - position) and the loop's extra delay tau: the
return difference I + P K exp(-j 2 pi f tau) and the sensitivity S, its
inverse. Its peak (largest singular value) marks where the loop amplifies
disturbances: a lightly damped mode.

What this does not model: the plant's own nonlinearity (H2), the encoder's
15 kHz staircase (H3) and the NN's response to large signals: it is a
small-signal prediction. Hardware (Phase B) checks it.
"""

from __future__ import annotations

import dataclasses
import json
import math
from concurrent.futures import ProcessPoolExecutor
from dataclasses import dataclass
from pathlib import Path
from typing import Any

import numpy as np

from janus_motus.nn_model import NnConstants, initial_state, step

RATE = 10_000.0
WARM_TICKS = 3000  # 0.3 s: the NN's leaky memories settle (taus to 15 ms)
ANALYSIS_TICKS = 10_000  # 1 s: lines at whole Hz are exact bins
F_MAX = 450.0
AXES = ("x", "y", "z")
SPEEDS_MM_S = (0.5, 1.5, 3.0)
# The NN's output appears after its compute (nn_report: 1,626 cycles at
# 125 MHz, 13 µs); a tick of delay is the pessimistic bound.
TAUS_S = (13e-6, 100e-6)
# The stage: the 3-axis profile's stitched MIMO FRFs (2026-10-15).
DEFAULT_BASELINE = Path("examples/runs/profile/20261015-141040")


@dataclass(frozen=True)
class OperatingPoint:
    name: str  # "rest", "+x 1.5 mm/s"
    direction: tuple[float, float, float]
    speed_mm_s: float

    @classmethod
    def all(cls) -> list[OperatingPoint]:
        out = [cls("rest", (0.0, 0.0, 0.0), 0.0)]
        for axis in range(3):
            for sign in (1.0, -1.0):
                d = [0.0, 0.0, 0.0]
                d[axis] = sign
                for v in SPEEDS_MM_S:
                    label = f"{'+' if sign > 0 else '-'}{AXES[axis]} {v:g} mm/s"
                    out.append(cls(label, (d[0], d[1], d[2]), v))
        return out


def lines(freqs: np.ndarray) -> np.ndarray:
    """The FRF's lines up to F_MAX that are whole Hz (exact 1 s bins)."""

    f = freqs[(freqs >= 1.0) & (freqs <= F_MAX)]
    return f[np.isclose(f, np.round(f))]


@dataclass(frozen=True)
class Encoder:
    """
    What the NN's position input really is: the interferometer's position,
    updated at 'update_hz' (15.15 kHz measured: every 50 or 75 µs, never
    every 25 µs sample at 40 kHz), so each tick reads it 0-66 µs old by a
    varying amount; in whole counts of 'count_nm'; 'phase' of an update
    period after tick 0.
    """

    update_hz: float = 15_150.0
    count_nm: float = 0.256
    phase: float = 0.3

    def times(self, n: int) -> np.ndarray:
        """When the position each tick reads was taken (s)."""

        t = np.arange(n) / RATE
        u = 1.0 / self.update_hz
        return np.floor((t - self.phase * u) / u) * u + self.phase * u

    def counts(self, pos_nm: np.ndarray) -> np.ndarray:
        return np.round(pos_nm / self.count_nm) * self.count_nm


def ticks() -> np.ndarray:
    return np.arange(WARM_TICKS + ANALYSIS_TICKS) / RATE


def multisine(
    f: np.ndarray, rms_nm: float, seed: int, t: np.ndarray | None = None
) -> np.ndarray:
    """A random-phase multisine of 'rms_nm' at lines 'f', at times 't' (ticks)."""

    t = ticks() if t is None else t
    rng = np.random.default_rng(seed)
    amp = rms_nm * math.sqrt(2.0 / len(f))
    phase = rng.uniform(0, 2 * math.pi, len(f))
    return (amp * np.sin(2 * math.pi * f[:, None] * t[None, :] + phase[:, None])).sum(0)


def simulate(k: NnConstants, ref_nm: np.ndarray, pos_nm: np.ndarray) -> np.ndarray:
    """
    The NN's command (DAC counts, before rounding) each tick, fed the
    reference and the position (nm, from rest) [N, 3].
    """

    one = 2.0**k.pos_frac
    ref_q = np.round(ref_nm * one).astype(np.int64)
    pos_q = np.round(pos_nm * one).astype(np.int64)
    zero = np.zeros(k.n_axes, np.int64)
    state = initial_state(k, pos_q[0], ref_q[0], zero)
    out = np.zeros((len(ref_nm), k.n_axes))
    scale = 2.0**k.cmd_frac
    for n in range(len(ref_nm)):
        _, state = step(k, state, pos_q[n], ref_q[n])
        out[n] = state.command / scale
    return out


def _reference(op: OperatingPoint, t: np.ndarray | None = None) -> np.ndarray:
    t = ticks() if t is None else t
    return (op.speed_mm_s * 1e6 * t)[:, None] * np.asarray(op.direction)[None, :]


def controller_frf(
    controller: Path,
    op: OperatingPoint,
    f: np.ndarray,
    rms_nm: float = 20.0,
    on: str = "position",
    encoder: Encoder | None = None,
) -> np.ndarray:
    """
    C(f) [len(f), command axis, input axis], counts per nm, at 'op': the
    response to the position (on="position", the feedback path) or to the
    reference (on="reference": the stage held on the unperturbed path).
    With 'encoder', the position input is what the encoder reports (its
    update times and counts); C is still per nm of the stage's own motion.
    """

    k = NnConstants.from_export(controller)
    ref = _reference(op)
    t_seen = encoder.times(len(ref)) if encoder else ticks()

    def seen(pos_at: np.ndarray) -> np.ndarray:
        return encoder.counts(pos_at) if encoder else pos_at

    base_pos = seen(_reference(op, t_seen))
    base = simulate(k, ref, base_pos)
    sl = slice(WARM_TICKS, WARM_TICKS + ANALYSIS_TICKS)
    bins = np.round(f).astype(int)  # 1 s record: line f is bin f
    c = np.zeros((len(f), k.n_axes, k.n_axes), complex)
    for j in range(k.n_axes):
        pert = np.zeros_like(ref)
        pert[:, j] = multisine(f, rms_nm, seed=1000 + j)
        if on == "reference":
            cmd = simulate(k, ref + pert, base_pos)
        else:
            pert_seen = np.zeros_like(ref)
            pert_seen[:, j] = multisine(f, rms_nm, seed=1000 + j, t=t_seen)
            cmd = simulate(k, ref, seen(_reference(op, t_seen) + pert_seen))
        du = np.fft.rfft(cmd[sl] - base[sl], axis=0)[bins]
        dp = np.fft.rfft(pert[sl, j])[bins]
        c[:, :, j] = du / dp[:, None]
    return c


def _job(
    args: tuple[str, OperatingPoint, np.ndarray, float, str, Encoder | None],
) -> np.ndarray:
    controller, op, f, rms, on, encoder = args
    return controller_frf(Path(controller), op, f, rms, on, encoder)


def plant_frf(baseline: Path) -> tuple[np.ndarray, np.ndarray]:
    """
    The measured stage response P(f) [line, response axis, drive axis], nm
    per count, from a profile's <drive>_stitched.npz (H_<response>).
    """

    freqs = np.load(baseline / "x_stitched.npz")["freqs"]
    p = np.zeros((len(freqs), 3, 3), complex)
    for d, drive in enumerate(AXES):
        data = np.load(baseline / f"{drive}_stitched.npz")
        for r, resp in enumerate(AXES):
            p[:, r, d] = data[f"H_{resp}"]
    return freqs, p


def closed_loop(p: np.ndarray, c: np.ndarray, f: np.ndarray, tau: float) -> np.ndarray:
    """
    The sensitivity's largest singular value at each line: (I + P K e^-jwt)^-1
    with K = -C.
    """

    delay = np.exp(-2j * math.pi * f * tau)[:, None, None]
    loop = p @ (-c) * delay
    s = np.linalg.inv(np.eye(3)[None] + loop)
    return np.linalg.svd(s, compute_uv=False)[:, 0]


@dataclass
class Prediction:
    op: OperatingPoint
    f: np.ndarray
    sensitivity: dict[float, np.ndarray]  # tau -> |S| max singular value per line
    # tau -> the error's response to the reference, e/r [line, 3, 3]
    error_response: dict[float, np.ndarray] = dataclasses.field(
        default_factory=lambda: {}
    )

    def peak(
        self, tau: float, lo: float = 30.0, hi: float = F_MAX
    ) -> tuple[float, float]:
        s = self.sensitivity[tau]
        k = (self.f >= lo) & (self.f <= hi)
        i = int(np.argmax(s[k]))
        return float(self.f[k][i]), float(s[k][i])


def predict(
    controller: Path,
    baseline: Path,
    rms_nm: float = 20.0,
    workers: int | None = None,
    encoder: Encoder | None = None,
) -> list[Prediction]:
    freqs, p_all = plant_frf(baseline)
    f = lines(freqs)
    idx = np.searchsorted(freqs, f)
    p = p_all[idx]
    ops = OperatingPoint.all()
    jobs = [
        (str(controller), op, f, rms_nm, on, encoder)
        for on in ("position", "reference")
        for op in ops
    ]
    with ProcessPoolExecutor(max_workers=workers) as pool:
        cs = list(pool.map(_job, jobs))
    c_pos, c_ref = cs[: len(ops)], cs[len(ops) :]
    return [
        Prediction(
            op,
            f,
            {tau: closed_loop(p, c, f, tau) for tau in TAUS_S},
            {tau: error_response(p, c, cr, f, tau) for tau in TAUS_S},
        )
        for op, c, cr in zip(ops, c_pos, c_ref, strict=True)
    ]


def error_response(
    p: np.ndarray, c_pos: np.ndarray, c_ref: np.ndarray, f: np.ndarray, tau: float
) -> np.ndarray:
    """
    The error's response to a reference injection, e/r [line, 3, 3]: with
    u = C_ref r + C_pos y and y = P e^-jwt u, e = r - y = (I - (I - P C_pos
    e^-jwt)^-1 P C_ref e^-jwt) r. Its poles are the sensitivity's; the
    feedforward path sets its zeros.
    """

    delay = np.exp(-2j * math.pi * f * tau)[:, None, None]
    eye = np.eye(3)[None]
    t = np.linalg.solve(eye - p @ c_pos * delay, p @ c_ref * delay)
    return eye - t


def summary(preds: list[Prediction]) -> list[str]:
    """
    Markdown: per operating point, the sensitivity's peak (dB) in the two
    oscillations' bands (50-150 and 150-300 Hz), and overall, per delay.
    """

    lines_out = [
        "| operating point | delay | peak 50-150 Hz | peak 150-300 Hz | overall peak |",
        "|---|---|---:|---:|---:|",
    ]
    for pr in preds:
        for tau in TAUS_S:
            a = pr.peak(tau, 50, 150)
            b = pr.peak(tau, 150, 300)
            c = pr.peak(tau, 30, F_MAX)
            cells = [
                f"{20 * math.log10(v):+.1f} dB @ {hz:.0f} Hz" for hz, v in (a, b, c)
            ]
            lines_out.append(
                f"| {pr.op.name} | {tau * 1e6:.0f} µs | " + " | ".join(cells) + " |"
            )
    return lines_out


def save(preds: list[Prediction], out: Path) -> Path:
    out.mkdir(parents=True, exist_ok=True)
    data: dict[str, Any] = {
        pr.op.name: {
            "direction": pr.op.direction,
            "speed_mm_s": pr.op.speed_mm_s,
            "f": pr.f.tolist(),
            "sensitivity": {
                f"{tau:g}": s.tolist() for tau, s in pr.sensitivity.items()
            },
            "error_response": {
                f"{tau:g}": {"re": e.real.tolist(), "im": e.imag.tolist()}
                for tau, e in pr.error_response.items()
            },
        }
        for pr in preds
    }
    path = out / "prediction.json"
    path.write_text(json.dumps(data))
    return path


def figure(preds: list[Prediction], out: Path, tau: float = TAUS_S[0]) -> list[Path]:
    """
    The sensitivity's peak singular value against frequency: one panel per
    axis and speed, + solid, - dashed, rest grey; the two oscillations'
    bands shaded.
    """

    # matplotlib's types are partial (as in plotting.py).
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    from janus_motus.figures import REF_GREY, TEXT, style

    style()
    rest = next(p for p in preds if p.op.speed_mm_s == 0.0)
    colours = {"x": "#257de0", "y": "#6a4ce2", "z": "#00b894"}
    fig, axes = plt.subplots(
        len(SPEEDS_MM_S), 3, figsize=(13.0, 3.0 * len(SPEEDS_MM_S)), sharex=True,
        sharey=True,
    )  # fmt: skip
    for row, v in enumerate(SPEEDS_MM_S):
        for col, axis in enumerate(AXES):
            ax = axes[row][col]
            ax.axvspan(50, 150, color="#f2a600", alpha=0.08, lw=0)
            ax.axvspan(150, 300, color="#ec4647", alpha=0.08, lw=0)
            ax.plot(rest.f, 20 * np.log10(rest.sensitivity[tau]), color=REF_GREY,
                    lw=1.2, label="rest")  # fmt: skip
            for pr in preds:
                d = pr.op.direction
                if pr.op.speed_mm_s != v or d[col] == 0:
                    continue
                sign = "+" if d[col] > 0 else "-"
                ax.plot(pr.f, 20 * np.log10(pr.sensitivity[tau]),
                        color=colours[axis], ls="-" if sign == "+" else "--",
                        lw=1.4, label=f"{sign}{axis}")  # fmt: skip
            ax.set_xscale("log")
            ax.set_title(f"moving along {axis} at {v:g} mm/s", loc="left", fontsize=9)
            if col == 0:
                ax.set_ylabel("sensitivity peak (dB)")
            if row == len(SPEEDS_MM_S) - 1:
                ax.set_xlabel("frequency (Hz)")
            ax.legend(loc="upper left", fontsize=7)
    fig.suptitle(
        "Predicted closed-loop sensitivity: the NN linearised at moving operating "
        "points, with the measured stage (50-150 and 150-300 Hz shaded)",
        x=0.02, ha="left", fontsize=11, fontweight="bold", color=TEXT,
    )  # fmt: skip
    out.mkdir(parents=True, exist_ok=True)
    paths = [out / "sensitivity.svg", out / "sensitivity.png"]
    fig.savefig(paths[0], bbox_inches="tight")
    fig.savefig(paths[1], dpi=140, bbox_inches="tight")
    plt.close(fig)
    return paths
