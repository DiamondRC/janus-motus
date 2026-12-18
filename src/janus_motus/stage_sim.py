"""
A time-domain simulation of the NN's closed loop on the stage: the
bit-exact NN, a stage model fitted to the measured MIMO FRFs, the 10 kHz
command hold and the encoder as the NN reads it. Where nn_linear's
per-frequency loop cannot follow the loop's timing
(the encoder's 15.15 kHz updates slip against the 10 kHz tick, a delay
modulated at about 150 Hz), this steps through time.

The stage model (fit_stage): vector fitting (Gustavsen and Semlyen, common
poles for all nine elements, numpy only) of the profile's stitched FRFs,
command (DAC counts) to position (nm). The measured FRF already holds two
timings the simulation models itself, so they come out before the fit:
  - the profile's command steps at 20 kHz and is captured at 40 kHz, so the
    stage's input lags its captured samples by 12.5 µs;
  - the encoder's staleness at the 40 kHz capture, on average half an update
    period (33 µs).
What stays in the model: the CK3M's 20 kHz resampling of the command and any
interferometer latency (in both the profile's path and the NN's).

The model is a sum of modes, z' = p z + u_j per pole p and input j, the
output 2 Re(sum r z) (conjugate pairs folded) plus a direct term: so the
state advances exactly over any interval with the command held, and the
simulation (ClosedLoop) is event-driven on a 1 µs grid (PandA polls its
encoders every 1 µs):
  - at each encoder update (every 1/15.15 kHz, rounded to the µs): the
    position, in whole counts, is what the NN will read next;
  - at each 10 kHz tick: the NN steps on the reference and the latest
    reported position; its whole-count command reaches the stage
    'compute_s' later (13 µs: nn_report's 1,626 cycles) and is held to the
    next.
"""

from __future__ import annotations

import json
import math
from collections.abc import Callable, Sequence
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

import numpy as np

from janus_motus.nn_linear import AXES, plant_frf
from janus_motus.nn_model import NnConstants, initial_state, step

TICK_US = 100  # 10 kHz
PROFILE_DELAY_S = 12.5e-6 + 33e-6  # the profile's command offset + encoder staleness


# --- vector fitting ------------------------------------------------------


def _start_poles(f_lo: float, f_hi: float, pairs: int) -> np.ndarray:
    w = 2 * np.pi * np.geomspace(f_lo, f_hi, pairs)
    return -w / 100.0 + 1j * w


def _basis(s: np.ndarray, poles: np.ndarray) -> np.ndarray:
    """
    The real basis: per real pole 1/(s-p); per complex pole (upper half)
    1/(s-p) + 1/(s-p*) and j/(s-p) - j/(s-p*).
    """

    cols = []
    for p in poles:
        if p.imag == 0:
            cols.append(1 / (s - p))
        else:
            a = 1 / (s - p)
            b = 1 / (s - np.conj(p))
            cols += [a + b, 1j * a - 1j * b]
    return np.stack(cols, axis=1)


def _realify(m: np.ndarray) -> np.ndarray:
    return np.vstack([m.real, m.imag])


def _lstsq_scaled(a: np.ndarray, b: np.ndarray) -> np.ndarray:
    norms = np.linalg.norm(a, axis=0)
    norms[norms == 0] = 1.0
    x = np.linalg.lstsq(a / norms, b, rcond=None)[0]
    return x / norms


def _relocate(
    s: np.ndarray,
    h: np.ndarray,
    w: np.ndarray,
    poles: np.ndarray,
    min_damping: float = 0.0,
) -> np.ndarray:
    """
    One relaxed pole relocation over all elements (h, w [elements, lines]):
    sigma = d + sum c phi with d free, and sum Re(sigma) = K for scale.
    """

    phi = _basis(s, poles)  # [K, n]
    n = phi.shape[1]
    k = len(s)
    rows = []
    rhs = []
    for hm, wm in zip(h, w, strict=True):
        a = np.hstack(
            [phi, np.ones((k, 1)), -hm[:, None] * np.hstack([phi, np.ones((k, 1))])]
        )
        a = _realify(a * wm[:, None])
        norms = np.linalg.norm(a, axis=0)
        norms[norms == 0] = 1.0
        q, r = np.linalg.qr(a / norms)
        rows.append(r[n + 1 :, n + 1 :] * 1.0)
        rows[-1] = rows[-1] * norms[n + 1 :]  # back to unscaled sigma unknowns
        rhs.append(np.zeros(n + 1))
    # The relaxation's non-triviality: the mean of Re(sigma) over the lines.
    scale = np.linalg.norm(w * h) / k
    extra = np.concatenate([phi.real.sum(0), [k]]) * scale / k
    a_all = np.vstack([*rows, extra[None, :]])
    b_all = np.concatenate([*rhs, [scale]])
    x = _lstsq_scaled(a_all, b_all)
    ct, dt = x[:n], x[n]
    if abs(dt) < 1e-8:
        dt = 1e-8
    # Zeros of sigma: eig(A - b ct / d).
    a_mat = np.zeros((n, n))
    bvec = np.zeros(n)
    i = 0
    for p in poles:
        if p.imag == 0:
            a_mat[i, i] = p.real
            bvec[i] = 1.0
            i += 1
        else:
            a_mat[i : i + 2, i : i + 2] = [[p.real, p.imag], [-p.imag, p.real]]
            bvec[i] = 2.0
            i += 2
    z = np.linalg.eigvals(a_mat - np.outer(bvec, ct) / dt)
    z = np.where(z.real > 0, -z.real + 1j * z.imag, z)  # stable
    # No resonance sharper than the data can show: damping at least
    # min_damping (the real part moved, the frequency kept).
    if min_damping > 0:
        zeta = min(min_damping, 0.999)
        floor = -zeta / math.sqrt(1 - zeta * zeta) * np.abs(z.imag)
        cplx_ = np.abs(z.imag) > 0
        z = np.where(cplx_ & (z.real > floor), floor + 1j * z.imag, z)
    real = np.sort(z[np.abs(z.imag) < 1e-9 * np.abs(z)].real)
    cplx = z[z.imag > 1e-9 * np.abs(z)]
    out = np.concatenate([real.astype(complex), cplx[np.argsort(cplx.imag)]])
    return out


def _residues(
    s: np.ndarray, h: np.ndarray, w: np.ndarray, poles: np.ndarray
) -> tuple[np.ndarray, np.ndarray]:
    """
    Per element, residues [elements, poles] and direct terms: a complex pole
    p has residue r (the model r/(s-p) + conj); a real pole's is stored
    halved, so the same doubled sum gives c/(s-p).
    """

    phi = _basis(s, poles)
    res = np.zeros((len(h), len(poles)), complex)
    d = np.zeros(len(h))
    for m, (hm, wm) in enumerate(zip(h, w, strict=True)):
        a = _realify(np.hstack([phi, np.ones((len(s), 1))]) * wm[:, None])
        c = _lstsq_scaled(a, _realify((wm * hm)[:, None])[:, 0])
        i = 0
        for q, p in enumerate(poles):
            if p.imag == 0:
                res[m, q] = c[i] / 2
                i += 1
            else:
                res[m, q] = c[i] + 1j * c[i + 1]
                i += 2
        d[m] = c[-1]
    return res, d


@dataclass
class StageModel:
    """Command (DAC counts) to position (nm), 3x3: poles (upper half),
    residues [out, in, pole], direct [out, in]."""

    poles: np.ndarray
    residues: np.ndarray
    direct: np.ndarray
    info: dict[str, Any] = field(default_factory=lambda: {})

    def frf(self, f: np.ndarray) -> np.ndarray:
        """H(f) [line, out, in]."""

        s = 2j * np.pi * np.asarray(f)[:, None]
        g = 1 / (s - self.poles[None, :]) + 0  # [K, N]
        gc = 1 / (s - np.conj(self.poles)[None, :])
        r = self.residues
        h = np.einsum("kn,oin->koi", g, r) + np.einsum("kn,oin->koi", gc, np.conj(r))
        return h + self.direct[None]

    def for_axis(self, axis: int) -> StageModel:
        """
        The same stage with 'axis' (0 x, 1 y, 2 z) reordered to channel 0, the
        others after it in their order: what a single-axis loop written for
        channel 0 (pid_sim, tune) needs to run on that axis.
        """

        if axis == 0:
            return self
        order = [axis, *(i for i in range(3) if i != axis)]
        return StageModel(
            self.poles,
            self.residues[order][:, order],
            self.direct[order][:, order],
            {**self.info, "axis_order": order},
        )

    def damping(self) -> np.ndarray:
        """Each pole's damping ratio."""

        return -self.poles.real / np.abs(self.poles)

    def at_floor(self) -> np.ndarray:
        """
        The poles the fit left at its damping floor (info min_damping): their
        damping was not identified, only bounded (a peak sharper than the
        FRF's resolution fits as the floor).
        """

        floor = self.info.get("min_damping")
        if floor is None:
            return np.zeros(len(self.poles), bool)
        return np.isclose(self.damping(), float(floor), rtol=0.0, atol=1e-9)

    def with_damping(self, zeta: np.ndarray) -> StageModel:
        """The same modes (frequency, residues) with damping ratios 'zeta'."""

        w = np.abs(self.poles)
        z = np.asarray(zeta, float)
        poles = w * (-z + 1j * np.sqrt(np.clip(1.0 - z**2, 0.0, None)))
        return StageModel(poles, self.residues, self.direct, dict(self.info))

    def with_modes(
        self, corrections: Sequence[dict[str, Any]], axes: Sequence[str] = "xyz"
    ) -> StageModel:
        """
        Measured modes in place of the fit's (tune.modes): each correction
        moves the pole nearest 'near_hz' to 'hz' at damping 'zeta' and sets
        the residues it names ("y,y": [re, im], output axis first). Indices
        are the model's own (x, y, z), before any for_axis.
        """

        if not corrections:
            return self
        poles = self.poles.copy()
        residues = self.residues.copy()
        names = list(axes)
        measured: list[int] = []
        for c in corrections:
            near = float(c["near_hz"])
            hz = np.abs(poles) / (2 * np.pi)
            i = int(np.argmin(np.abs(hz - near)))
            if abs(hz[i] - near) > 0.02 * near:
                raise ValueError(f"no model mode within 2% of {near:g} Hz")
            w = 2 * np.pi * float(c.get("hz", hz[i]))
            z = float(c.get("zeta", -poles[i].real / abs(poles[i])))
            poles[i] = w * (-z + 1j * math.sqrt(max(1.0 - z * z, 0.0)))
            for key, (re, im) in dict(c.get("residues", {})).items():
                out, inp = (names.index(a.strip()) for a in str(key).split(","))
                residues[out, inp, i] = complex(float(re), float(im))
            measured.append(i)
        info = {**self.info, "measured_modes": measured}
        return StageModel(poles, residues, self.direct.copy(), info)

    def save(self, path: Path) -> None:
        np.savez(path, poles=self.poles, residues=self.residues, direct=self.direct,
                 info=json.dumps(self.info))  # fmt: skip

    @classmethod
    def load(cls, path: Path) -> StageModel:
        d = np.load(path)
        return cls(d["poles"], d["residues"], d["direct"], json.loads(str(d["info"])))


def fit_stage(
    baseline: Path,
    f_lo: float = 5.0,
    f_hi: float = 6000.0,
    pairs: int = 40,
    iterations: int = 12,
    min_damping: float = 0.01,
    delay_s: float = PROFILE_DELAY_S,
) -> StageModel:
    """
    The stage model (module docstring) from a profile run's stitched FRFs,
    lines f_lo..f_hi, with 'delay_s' taken out first. Each element is
    weighted by its diagonals' geometric mean, so every element is fitted
    to the same relative accuracy as the axes it couples.
    """

    freqs, p = plant_frf(baseline)
    keep = (freqs >= f_lo) & (freqs <= f_hi)
    f = freqs[keep]
    target = p[keep] * np.exp(2j * np.pi * f * delay_s)[:, None, None]
    w0 = 2 * np.pi * 1000.0  # fit in s / w0: the basis stays well scaled
    s = 2j * np.pi * f / w0
    h = np.stack([target[:, o, i] for o in range(3) for i in range(3)])
    diag = np.abs(np.stack([target[:, i, i] for i in range(3)]))
    w = np.stack([1 / np.sqrt(diag[o] * diag[i]) for o in range(3) for i in range(3)])
    poles = _start_poles(max(f_lo, 1.0), f_hi, pairs) / w0
    for _ in range(iterations):
        poles = _relocate(s, h, w, poles, min_damping)
    res, d = _residues(s, h, w, poles)
    model = StageModel(
        poles * w0,
        res.reshape(3, 3, -1) * w0,
        d.reshape(3, 3),
        {
            "baseline": str(baseline),
            "f_lo": f_lo,
            "f_hi": f_hi,
            "pairs": pairs,
            "delay_removed_s": delay_s,
            "min_damping": min_damping,
        },  # fmt: skip
    )
    fit = model.frf(f)
    dg = np.abs(target.diagonal(axis1=1, axis2=2))  # [K, 3]
    err = np.abs(fit - target) / np.sqrt(dg[:, :, None] * dg[:, None, :])
    model.info["rel_error_median"] = float(np.median(err))
    model.info["rel_error_p95"] = float(np.percentile(err, 95))
    model.info["diag_error_db_max_40_400"] = float(
        max(
            np.abs(20 * np.log10(np.abs(fit[(f >= 40) & (f <= 400), i, i])
                                 / np.abs(target[(f >= 40) & (f <= 400), i, i]))).max()
            for i in range(3)
        )
    )  # fmt: skip
    return model


# --- the closed loop -----------------------------------------------------


@dataclass(frozen=True)
class EncoderTiming:
    update_hz: float = 15_150.0
    count_nm: float = 0.256
    phase: float = 0.3  # of an update period after t = 0


DEFAULT_ENCODER = EncoderTiming()


class Stage:
    """The model's state, advanced exactly with the command held."""

    def __init__(self, model: StageModel):
        self.p = model.poles  # [N]
        self.r = model.residues  # [out, in, N]
        self.d = model.direct
        self.z = np.zeros((3, len(self.p)), complex)  # [in, N]
        self.u = np.zeros(3)

    def advance(self, dt: float) -> None:
        e = np.exp(self.p * dt)
        self.z = self.z * e[None, :] + ((e - 1) / self.p)[None, :] * self.u[:, None]

    def position(self) -> np.ndarray:
        """nm [3]."""

        return 2 * np.einsum("oin,in->o", self.r, self.z).real + self.d @ self.u


@dataclass
class SimResult:
    reference_nm: np.ndarray  # [ticks, 3]: what the NN was given
    read_nm: np.ndarray  # [ticks, 3]: the position it read (counts x count_nm)
    command: np.ndarray  # [ticks, 3]: its whole-count outputs


# A controller in the loop: given the tick index and the encoder's last
# report (nm [3], whole counts x count_nm), the command it decides [3].
Controller = Callable[[int, np.ndarray], np.ndarray]


def run_loop(
    model: StageModel,
    controller: Controller,
    ticks: int,
    encoder: EncoderTiming = DEFAULT_ENCODER,
    compute_s: float = 13e-6,
    noise_nm: float = 0.0,
    seed: int = 0,
    disturbance_nm: np.ndarray | None = None,
) -> tuple[np.ndarray, np.ndarray]:
    """
    Any controller closing the loop on the model for 'ticks' 10 kHz ticks:
    each command lands 'compute_s' after its tick and is held to the next
    one landing; the encoder reports on its own clock, seen on PandA's 1 us
    poll, in whole counts. 'noise_nm': white noise on each report (RMS).
    'disturbance_nm' [ticks, 3]: a position disturbance added to each report
    (e.g. a recorded idle floor), by the tick it falls in.
    Returns (read nm [ticks, 3], command [ticks, 3]).
    """

    stage = Stage(model)
    rng = np.random.default_rng(seed)
    tick_s = TICK_US * 1e-6
    period = 1.0 / encoder.update_hz
    next_update = encoder.phase * period
    read = np.zeros(3)  # the encoder's last report, nm
    out_read = np.zeros((ticks, 3))
    out_cmd = np.zeros((ticks, 3))
    t = 0.0
    pending: np.ndarray | None = None
    for i in range(ticks):
        tick = i * tick_s
        apply_at = tick - tick_s + compute_s  # the previous tick's command
        # Events up to this tick: the previous command landing, updates.
        events: list[tuple[float, str]] = []
        if pending is not None:
            events.append((apply_at, "cmd"))
        while next_update <= tick + 1e-12:
            # PandA polls each 1 µs: an update is seen on the µs grid.
            events.append((math.ceil(next_update * 1e6 - 1e-6) * 1e-6, "enc"))
            next_update += period
        events.sort()
        for when, kind in events:
            if when > t:
                stage.advance(when - t)
                t = when
            if kind == "cmd":
                assert pending is not None
                stage.u = pending
                pending = None
            else:
                pos = stage.position()
                if noise_nm:
                    pos = pos + rng.normal(0.0, noise_nm, 3)
                if disturbance_nm is not None:
                    pos = pos + disturbance_nm[min(int(when / tick_s), ticks - 1)]
                read = np.round(pos / encoder.count_nm) * encoder.count_nm
        if tick > t:
            stage.advance(tick - t)
            t = tick
        pending = np.asarray(controller(i, read), np.float64)
        out_read[i] = read
        out_cmd[i] = pending
    return out_read, out_cmd


def simulate_loop(
    k: NnConstants,
    model: StageModel,
    reference_nm: np.ndarray,
    encoder: EncoderTiming = DEFAULT_ENCODER,
    compute_s: float = 13e-6,
    noise_nm: float = 0.0,
    seed: int = 0,
) -> SimResult:
    """
    The NN closing the loop on the model (module docstring) along
    'reference_nm' [ticks, 3] (from rest). 'noise_nm': white measurement
    noise added to each encoder update (RMS), before the counts.
    """

    one = 2.0**k.pos_frac
    ref_q = np.round(np.asarray(reference_nm) * one).astype(np.int64)
    state = [initial_state(k, np.zeros(3, np.int64), ref_q[0], np.zeros(3, np.int64))]

    def nn(i: int, read: np.ndarray) -> np.ndarray:
        pos_q = np.round(read * one).astype(np.int64)
        cmd, state[0] = step(k, state[0], pos_q, ref_q[i])
        return np.asarray(cmd)

    read, cmd = run_loop(
        model, nn, len(ref_q), encoder, compute_s, noise_nm=noise_nm, seed=seed
    )
    return SimResult(ref_q / one, read, cmd)


def simulate_open_loop(
    model: StageModel,
    command: np.ndarray,
    command_rate: float = 20_000.0,
    capture_rate: float = 40_000.0,
    encoder: EncoderTiming = DEFAULT_ENCODER,
) -> tuple[np.ndarray, np.ndarray]:
    """
    The profile, simulated: 'command' [n, 3] stepped at command_rate, the
    encoder's reports sampled at capture_rate. Returns (captured command,
    captured position nm), each [n * capture_rate / command_rate, 3].
    """

    k = round(capture_rate / command_rate)
    stage = Stage(model)
    dt = 1.0 / capture_rate
    period = 1.0 / encoder.update_hz
    next_update = encoder.phase * period
    read = np.zeros(3)
    t = 0.0
    m = len(command) * k
    cap_cmd = np.repeat(np.asarray(command, float), k, axis=0)
    cap_pos = np.zeros((m, 3))
    for i in range(m):
        tick = i * dt
        events: list[tuple[float, str]] = []
        while next_update <= tick + 1e-12:
            events.append((math.ceil(next_update * 1e6 - 1e-6) * 1e-6, "enc"))
            next_update += period
        if i % k == 0:
            events.append((tick, "cmd"))
        events.sort()
        for when, kind in events:
            if when > t:
                stage.advance(when - t)
                t = when
            if kind == "cmd":
                stage.u = cap_cmd[i]
            else:
                read = np.round(stage.position() / encoder.count_nm) * encoder.count_nm
        cap_pos[i] = read
    return cap_cmd, cap_pos


def simulate_ticks(
    model: StageModel,
    command: np.ndarray,
    encoder: EncoderTiming = DEFAULT_ENCODER,
    compute_s: float = 13e-6,
) -> tuple[np.ndarray, np.ndarray]:
    """
    The NN's timing with its commands given: command[i] [n, 3] is decided at
    tick i and reaches the stage compute_s later. Returns (sampled, at_tick)
    [n, 3] nm: the position at the latest encoder update at or before tick i
    (not yet in whole counts), and the position at tick i. The reference
    vector a training plant (export_plant) must reproduce.
    """

    n = len(command)
    stage = Stage(model)
    tick_s = TICK_US * 1e-6
    period = 1.0 / encoder.update_hz
    next_update = encoder.phase * period
    sampled = np.zeros((n, 3))
    at_tick = np.zeros((n, 3))
    last = np.zeros(3)
    t = 0.0
    for i in range(n):
        tick = i * tick_s
        events: list[tuple[float, str]] = []
        if i > 0:
            events.append((tick - tick_s + compute_s, "cmd"))
        while next_update <= tick + 1e-12:
            events.append((math.ceil(next_update * 1e6 - 1e-6) * 1e-6, "enc"))
            next_update += period
        events.sort()
        for when, kind in events:
            if when > t:
                stage.advance(when - t)
                t = when
            if kind == "cmd":
                stage.u = np.asarray(command[i - 1], float)
            else:
                last = stage.position()
        if tick > t:
            stage.advance(tick - t)
            t = tick
        sampled[i] = last
        at_tick[i] = stage.position()
    return sampled, at_tick


def export_plant(
    model_path: Path,
    out: Path,
    encoder: EncoderTiming = DEFAULT_ENCODER,
    compute_s: float = 13e-6,
    ticks: int = 4000,
    seed: int = 0,
) -> Path:
    """
    The stage as a training plant for nn-motion-control (its ModalPlant):
    'out' gets model.npz (the modes), timing.toml (the loop's timing),
    vector.npz (random whole-count commands and simulate_ticks' answer, the
    check an implementation must pass) and entry.toml (janus's nn/plants
    record).
    """

    model = StageModel.load(model_path)
    out.mkdir(parents=True, exist_ok=True)
    model.save(out / "model.npz")
    rng = np.random.default_rng(seed)
    # Steps held a few ticks: broadband, and every mode moves.
    hold = rng.integers(1, 8, ticks)
    levels = np.round(rng.normal(0.0, 200.0, (ticks, 3)))
    command = np.repeat(levels, hold, axis=0)[:ticks]
    sampled, at_tick = simulate_ticks(model, command, encoder, compute_s)
    np.savez(
        out / "vector.npz", command=command, sampled_nm=sampled, at_tick_nm=at_tick
    )
    info = model.info
    (out / "timing.toml").write_text(
        "# The loop's timing around the stage model (janus stage_sim).\n"
        f"servo_rate_hz = {1e6 / TICK_US:g}\n"
        "# A command decided at a tick reaches the stage this much later,\n"
        "# then holds to the next one's.\n"
        f"compute_s = {compute_s!r}\n"
        "# The encoder reports at update_hz, the first at phase/update_hz\n"
        "# after t = 0, each seen on PandA's 1 us poll (rounded up to the us).\n"
        "# The NN reads the latest report, in whole counts of count_nm.\n"
        f"encoder_update_hz = {encoder.update_hz!r}\n"
        f"encoder_phase = {encoder.phase!r}\n"
        f"count_nm = {encoder.count_nm!r}\n"
        "poll_s = 1e-6\n"
    )
    (out / "entry.toml").write_text(
        "# A plant model: what the stage does with a command.\n"
        'kind = "plant"\n'
        f'name = "{out.name}"\n'
        "description = \"Modal (vector-fitted) linear 3x3 stage with the NN loop's "
        'timing: 13 us command delay, 10 kHz hold, 15.15 kHz encoder"\n'
        f"rate_hz = {1e6 / TICK_US:g}\n"
        'axes = ["x", "y", "z"]\n'
        'units = "position nm from rest; command DAC counts"\n'
        "\n"
        "# y = 2 Re(sum_n r[out, in, n] z[in, n]) + direct @ u, z' = p z + u:\n"
        "# poles are the upper half-plane ones (real poles carry a halved residue).\n"
        "[source]\n"
        'repo = "janus-motus"\n'
        f'model = "{model_path}"\n'
        f'baseline = "{info.get("baseline", "")}"\n'
        f"poles = {len(model.poles)}\n"
        f"rel_error_median = {info.get('rel_error_median', float('nan')):.4f}\n"
        f"min_damping = {info.get('min_damping', 0.0)}\n"
        'made_with = "janus-motus sim export-plant"\n'
    )
    return out


__all__ = [
    "AXES",
    "StageModel",
    "export_plant",
    "fit_stage",
    "simulate_loop",
    "run_loop",
    "Controller",
    "simulate_open_loop",
    "simulate_ticks",
]


# --- replaying a session -------------------------------------------------


def _replay_job(args: tuple[Any, ...]) -> dict[str, Any]:
    import h5py

    model_path, controller, name, motion_um, inject, record, nm_per_count, rate, enc = (
        args
    )
    model = StageModel.load(Path(model_path))
    k = NnConstants.from_export(Path(controller))
    ref_nm = np.round(motion_um * 1000.0 / nm_per_count) * nm_per_count
    res = simulate_loop(k, model, ref_nm, encoder=enc)
    record = Path(record)
    record.mkdir(parents=True, exist_ok=True)
    # As PandA captures them: sample s holds what the NN used at tick s - 1.
    ref_c = np.round(res.reference_nm / nm_per_count).astype(np.int64)
    pos_c = np.round(res.read_nm / nm_per_count).astype(np.int64)
    ref_c = np.vstack([ref_c[:1], ref_c])
    pos_c = np.vstack([pos_c[:1], pos_c])
    with h5py.File(record / "nn_run.h5", "w") as f:
        for i in range(3):
            f[f"PGEN{i + 1}.OUT.Value"] = ref_c[:, i]
            f[f"INENC{i + 1}.VAL.Value"] = pos_c[:, i]
            f[f"NN.OUT{i}.Value"] = np.concatenate(
                [res.command[:1, i], res.command[:, i]]
            )
    result = {
        "simulated": True,
        "item": name,
        "inject": inject,
        "columns": {
            "axes": list(AXES),
            "ref": [f"PGEN{i + 1}.OUT" for i in range(3)],
            "pos": [f"INENC{i + 1}.VAL" for i in range(3)],
            "counts_per_unit": 1.0,
            "nm_per_count": nm_per_count,
            "rate_hz": rate,
        },
    }
    (record / "result.json").write_text(json.dumps(result))
    return {
        "item": name,
        "case": name,
        "controller": "nn",
        "repeat": 0,
        "record": str(record),
        "tripped": None,
        "rest": [0, 0, 0],
        "scores": {},
    }


def replay_session(
    config: Path,
    model_path: Path,
    controller: Path,
    out: Path,
    select: str = "",
    workers: int | None = None,
    encoder: EncoderTiming = DEFAULT_ENCODER,
) -> Path:
    """
    Every inject item of a session config (those whose name contains
    'select'), run through the simulated loop and recorded as the session
    would (session.json; per item nn_run.h5 and result.json) under 'out', so
    injection.report analyses it exactly as a hardware session.
    """

    from concurrent.futures import ProcessPoolExecutor

    from janus_motus.session import SessionConfig, item_cases

    cfg = SessionConfig.from_json(config)
    jobs = []
    for item in cfg.items:
        if select not in item.name:
            continue
        for case in item_cases(cfg, item):
            if not case.inject:
                continue
            jobs.append((str(model_path), str(controller), item.name, case.motion_um,
                         case.inject, str(out / item.name), cfg.rig.nm_per_count,
                         cfg.rate_hz, encoder))  # fmt: skip
    if not jobs:
        raise ValueError(f"no inject items in {config} matching {select!r}")
    out.mkdir(parents=True, exist_ok=True)
    with ProcessPoolExecutor(max_workers=workers) as pool:
        runs = list(pool.map(_replay_job, jobs))
    (out / "session.json").write_text(
        json.dumps(
            {
                "name": f"{cfg.name} (simulated)",
                "nn_controller": cfg.nn_controller,
                "simulated": True,
                "model": str(model_path),
                "runs": runs,
            },
            indent=1,
        )  # fmt: skip
    )
    return out
