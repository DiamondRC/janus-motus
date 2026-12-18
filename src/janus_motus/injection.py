"""
Closed-loop injection analysis: the
error's measured response to a multisine added to the reference, e/r, per
operating point (rest, or moving + or - along an axis at a speed), against
the prediction from the NN linearised there (nn_linear).

Each inject run (session item, shape "inject") put a periodic multisine on
one axis's reference; its windows are the stretches at constant speed,
tagged by direction. Each window is cut into whole periods; per period the
error e = reference - position (nm) on every axis, its linear trend removed
(the ramp's lag would leak), and the injection r (known exactly) are
transformed, and at each line

    G[i, j] = sum E_i conj(R_j) / sum |R_j|^2

over every period of every window of that operating point and injection
axis j. Three runs (j = x, y, z) give the full 3x3 response and its largest
singular value, the quantity predicted. The spread of the per-period
estimates gives each line's standard error.

Capture sample s holds table row s - 1: a window of rows [a, b) is
samples a + 1 .. b.
"""

from __future__ import annotations

import json
import math
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

import numpy as np

from janus_motus.nn_shadow import load_columns
from janus_motus.shapes import injection

AXES = ("x", "y", "z")
BANDS = ((50.0, 150.0), (150.0, 300.0))


def op_name(axis: str, speed_um_s: float, sign: str) -> str:
    """nn_linear's operating-point names: 'rest', '+x 1.5 mm/s'."""

    if sign == "rest" or speed_um_s <= 0:
        return "rest"
    return f"{sign}{axis} {speed_um_s / 1000:g} mm/s"


@dataclass
class Accumulator:
    lines: np.ndarray
    num: np.ndarray  # [line, 3 (error axis), 3 (injected axis)]
    den: np.ndarray  # [line, 3 (injected axis)]
    per_period: dict[int, list[np.ndarray]] = field(default_factory=lambda: {})
    periods: np.ndarray = field(default_factory=lambda: np.zeros(3, int))

    @classmethod
    def new(cls, lines: np.ndarray) -> Accumulator:
        n = len(lines)
        return cls(lines, np.zeros((n, 3, 3), complex), np.zeros((n, 3)))

    def response(self) -> np.ndarray:
        """G [line, 3, 3]; NaN in the columns not injected."""

        with np.errstate(invalid="ignore", divide="ignore"):
            g = self.num / self.den[:, None, :]
        g[:, :, self.den.sum(0) == 0] = np.nan
        return g

    def stderr(self) -> np.ndarray:
        """The standard error of |G[j, j]| per line [line, 3] (NaN: < 2 periods)."""

        out = np.full((len(self.lines), 3), np.nan)
        for j, rows in self.per_period.items():
            if len(rows) > 1:
                a = np.abs(np.asarray(rows))
                out[:, j] = a.std(0, ddof=1) / math.sqrt(len(rows))
        return out


Levels = dict[float, dict[str, Accumulator]]


def analyse_run(result: dict[str, Any], h5: Path, levels: Levels) -> None:
    """
    Add one inject run's periods into 'levels' (per injection level, nm RMS,
    then per operating point).
    """

    info = result["inject"]
    acc = levels.setdefault(float(info["rms_nm"]), {})
    cols = result["columns"]
    rate = float(cols.get("rate_hz", 10_000.0))
    n_period = round(info["period_s"] * rate)
    lines = np.asarray(info["lines_hz"])
    bins = np.round(lines * info["period_s"]).astype(int)
    j = AXES.index(info["inject_axis"])
    axes = list(cols["axes"])
    ref = load_columns(h5, cols["ref"]).astype(np.float64) * cols["counts_per_unit"]
    pos = load_columns(h5, cols["pos"]).astype(np.float64)
    err = np.zeros((len(ref), 3))
    for k, a in enumerate(axes):
        err[:, AXES.index(a)] = (ref[:, k] - pos[:, k]) * cols["nm_per_count"]
    # The table's rows 0..n-1 (sample = row + 1): the injection at each row.
    n_rows = max(w[1] for w in info["windows"]) + 1
    r_rows = injection(info, n_rows, rate)
    t = np.arange(n_period)
    for a, b, sign in info["windows"]:
        name = op_name(info["axis"], info["speed_um_s"], sign)
        if name not in acc:
            acc[name] = Accumulator.new(lines)
        ac = acc[name]
        for start in range(a, b - n_period + 1, n_period):
            s0 = start + 1  # the capture sample of table row 'start'
            if s0 + n_period > len(err):
                break
            e = err[s0 : s0 + n_period]
            # The ramp's lag (a trend) out, per axis.
            coef = np.polyfit(t, e, 1)
            e = e - (np.outer(t, coef[0]) + coef[1])
            r = r_rows[start : start + n_period]
            ef = np.fft.rfft(e, axis=0)[bins]  # [line, 3]
            rf = np.fft.rfft(r)[bins]  # [line]
            ac.num[:, :, j] += ef * np.conj(rf)[:, None]
            ac.den[:, j] += np.abs(rf) ** 2
            ac.per_period.setdefault(j, []).append(ef[:, j] / rf)
            ac.periods[j] += 1


def analyse_session(session: Path) -> Levels:
    raw = json.loads((session / "session.json").read_text())
    acc: Levels = {}
    for run in raw["runs"]:
        if run.get("tripped") or not run.get("record"):
            continue
        record = Path(run["record"])  # as run_report: relative to where it ran
        res_path = record / "result.json"
        if not res_path.exists():
            continue
        result = json.loads(res_path.read_text())
        if "inject" not in result or not (record / "nn_run.h5").exists():
            continue
        analyse_run(result, record / "nn_run.h5", acc)
    return acc


def largest_sv(g: np.ndarray) -> np.ndarray:
    """The largest singular value per line, where every column is measured."""

    out = np.full(len(g), np.nan)
    ok = ~np.isnan(g).any(axis=(1, 2))
    if ok.any():
        out[ok] = np.linalg.svd(g[ok], compute_uv=False)[:, 0]
    return out


def band_peak(
    f: np.ndarray, v: np.ndarray, lo: float, hi: float
) -> tuple[float, float]:
    k = (f >= lo) & (f <= hi) & ~np.isnan(v)
    if not k.any():
        return float("nan"), float("nan")
    i = int(np.argmax(v[k]))
    return float(f[k][i]), float(20 * math.log10(v[k][i]))


def compare(
    acc: dict[str, Accumulator], preds: list[Any], tau: float
) -> tuple[list[str], dict[str, Any]]:
    """Markdown and JSON: measured and predicted peaks per operating point."""

    by_name = {p.op.name: p for p in preds}
    lines = [
        "| operating point | periods (x/y/z injected) | measured peak 50-150 Hz | "
        "predicted | measured peak 150-300 Hz | predicted |",
        "|---|---|---:|---:|---:|---:|",
    ]
    data: dict[str, Any] = {}
    order = [p.op.name for p in preds]
    for name in sorted(acc, key=lambda n: order.index(n) if n in order else 99):
        ac = acc[name]
        g = ac.response()
        m = largest_sv(g)
        if np.isnan(m).all():
            # Not every axis injected: the injected diagonals' largest.
            m = np.nanmax(np.abs(np.diagonal(g, axis1=1, axis2=2)), axis=1)
        pr = by_name.get(name)
        cells = []
        entry: dict[str, Any] = {
            "lines_hz": ac.lines.tolist(),
            "periods": ac.periods.tolist(),
            "measured_sv": m.tolist(),
            "measured_re": np.nan_to_num(g.real).tolist(),
            "measured_im": np.nan_to_num(g.imag).tolist(),
            "stderr_diag": np.nan_to_num(ac.stderr()).tolist(),
        }
        for lo, hi in BANDS:
            mf, mv = band_peak(ac.lines, m, lo, hi)
            cells.append(f"{mv:+.1f} dB @ {mf:.0f} Hz")
            if pr is not None:
                psv = largest_sv(pr.error_response[tau])
                pf, pv = band_peak(pr.f, psv, lo, hi)
                cells.append(f"{pv:+.1f} dB @ {pf:.0f} Hz")
                entry[f"predicted_peak_{lo:g}_{hi:g}"] = [pf, pv]
            else:
                cells.append("-")
            entry[f"measured_peak_{lo:g}_{hi:g}"] = [mf, mv]
        data[name] = entry
        periods = "/".join(str(int(n)) for n in ac.periods)
        lines.append(f"| {name} | {periods} | " + " | ".join(cells) + " |")
    return lines, data


def figure(
    acc: dict[str, Accumulator],
    preds: list[Any],
    tau: float,
    out: Path,
    stem: str = "error_response",
    title: str = "",
) -> Path:
    """
    Per moving axis and speed: the predicted e/r (largest singular value)
    as lines, + solid and - dashed, rest grey; the measured as markers.
    """

    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    from janus_motus.figures import REF_GREY, TEXT, style

    style()
    colours = {"x": "#257de0", "y": "#6a4ce2", "z": "#00b894"}
    speeds = sorted({p.op.speed_mm_s for p in preds if p.op.speed_mm_s > 0})  # mm/s
    fig, axes = plt.subplots(
        len(speeds), 3, figsize=(13.0, 3.1 * len(speeds)), sharex=True, sharey=True
    )
    rest_pred = next((p for p in preds if p.op.name == "rest"), None)

    def measured(name: str) -> tuple[np.ndarray, np.ndarray] | None:
        ac = acc.get(name)
        if ac is None:
            return None
        g = ac.response()
        m = largest_sv(g)
        if np.isnan(m).all():
            m = np.nanmax(np.abs(np.diagonal(g, axis1=1, axis2=2)), axis=1)
        return ac.lines, m

    for row, v in enumerate(speeds):
        for col, axis in enumerate(AXES):
            ax = axes[row][col]
            ax.axvspan(50, 150, color="#f2a600", alpha=0.08, lw=0)
            ax.axvspan(150, 300, color="#ec4647", alpha=0.08, lw=0)
            if rest_pred is not None:
                db = 20 * np.log10(largest_sv(rest_pred.error_response[tau]))
                ax.plot(
                    rest_pred.f, db, color=REF_GREY, lw=1.0, label="rest, predicted"
                )
            mr = measured("rest")
            if mr is not None:
                ax.plot(mr[0], 20 * np.log10(mr[1]), "o", color=REF_GREY, ms=3,
                        label="rest, measured")  # fmt: skip
            for sign, ls, marker in (("+", "-", "o"), ("-", "--", "s")):
                name = op_name(axis, v * 1000, sign)
                pr = next((p for p in preds if p.op.name == name), None)
                c = colours[axis]
                if pr is not None:
                    db = 20 * np.log10(largest_sv(pr.error_response[tau]))
                    ax.plot(pr.f, db, color=c, ls=ls, lw=1.3,
                            label=f"{sign}{axis} predicted")  # fmt: skip
                mm = measured(name)
                if mm is not None:
                    ax.plot(mm[0], 20 * np.log10(mm[1]), marker, color=c, ms=4,
                            mfc="white" if sign == "-" else c,
                            label=f"{sign}{axis} measured")  # fmt: skip
            ax.set_xscale("log")
            ax.set_xlim(30, 460)
            ax.set_title(f"moving along {axis} at {v:g} mm/s", loc="left", fontsize=9)
            if col == 0:
                ax.set_ylabel("|e/r| largest SV (dB)")
            if row == len(speeds) - 1:
                ax.set_xlabel("frequency (Hz)")
            ax.legend(loc="upper left", fontsize=6, ncol=2)
    fig.suptitle(
        "Closed-loop injection: the error's response to the reference, measured "
        f"(markers) against the NN linearised there (lines){title}",
        x=0.02, ha="left", fontsize=11, fontweight="bold", color=TEXT,
    )  # fmt: skip
    out.mkdir(parents=True, exist_ok=True)
    path = out / f"{stem}.png"
    fig.savefig(path, dpi=140, bbox_inches="tight")
    fig.savefig(out / f"{stem}.svg", bbox_inches="tight")
    plt.close(fig)
    return path


def amplitude_figure(
    levels: Levels, preds: dict[float, list[Any]], tau: float, out: Path
) -> Path:
    """
    Per operating point measured at several levels: the measured e/r
    (markers) and the prediction at the same level (lines), one colour per
    level, light to dark as the level rises.
    """

    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    from janus_motus.figures import TEXT, style

    style()
    amps = sorted(levels)
    order = [p.op.name for p in preds[amps[0]]]
    names = sorted(
        {n for acc in levels.values() for n in acc},
        key=lambda n: order.index(n) if n in order else 99,
    )
    cols = min(3, len(names))
    rows = math.ceil(len(names) / cols)
    fig, axes = plt.subplots(
        rows, cols, figsize=(4.4 * cols, 3.1 * rows), sharex=True, sharey=True,
        squeeze=False,
    )  # fmt: skip
    cmap = plt.get_cmap("viridis")
    for k, name in enumerate(names):
        ax = axes[k // cols][k % cols]
        ax.axvspan(50, 150, color="#f2a600", alpha=0.08, lw=0)
        ax.axvspan(150, 300, color="#ec4647", alpha=0.08, lw=0)
        for i, amp in enumerate(amps):
            c = cmap(0.15 + 0.7 * i / max(1, len(amps) - 1))
            pr = next((p for p in preds[amp] if p.op.name == name), None)
            if pr is not None:
                db = 20 * np.log10(largest_sv(pr.error_response[tau]))
                ax.plot(pr.f, db, color=c, lw=1.1)
            ac = levels[amp].get(name)
            if ac is not None:
                g = ac.response()
                m = largest_sv(g)
                if np.isnan(m).all():
                    m = np.nanmax(np.abs(np.diagonal(g, axis1=1, axis2=2)), axis=1)
                ax.plot(ac.lines, 20 * np.log10(m), "o", color=c, ms=3.5,
                        label=f"{amp:g} nm")  # fmt: skip
        ax.set_xscale("log")
        ax.set_xlim(30, 460)
        ax.set_title(name, loc="left", fontsize=9)
        if k % cols == 0:
            ax.set_ylabel("|e/r| largest SV (dB)")
        ax.legend(loc="upper left", fontsize=7, title="injected (RMS)",
                  title_fontsize=7)  # fmt: skip
    for k in range(len(names), rows * cols):
        axes[k // cols][k % cols].axis("off")
    for ax in axes[-1]:
        ax.set_xlabel("frequency (Hz)")
    fig.suptitle(
        "Closed-loop injection by level: measured (markers) and the NN "
        "linearised at the same level (lines)",
        x=0.02, ha="left", fontsize=11, fontweight="bold", color=TEXT,
    )  # fmt: skip
    out.mkdir(parents=True, exist_ok=True)
    path = out / "amplitude.png"
    fig.savefig(path, dpi=140, bbox_inches="tight")
    fig.savefig(out / "amplitude.svg", bbox_inches="tight")
    plt.close(fig)
    return path


def report(
    session: Path,
    controller: Path,
    baseline: Path,
    tau: float = 13e-6,
) -> Path | None:
    """
    The analysis (module docstring) of a session's inject runs, into
    <session>/injection: injection.md and injection.json, per level a table
    and error_response[_<level>nm].png (the NN linearised at that level);
    with several levels, amplitude.png. None if the session has none.
    """

    from janus_motus.nn_linear import Encoder, predict

    levels = analyse_session(session)
    if not levels:
        return None
    out = session / "injection"
    out.mkdir(parents=True, exist_ok=True)
    md = [
        "# Closed-loop injection: measured against predicted",
        "",
        f"The error's response to a multisine on the reference (e/r, largest "
        f"singular value over the three injected axes), per operating point; "
        f"predicted from {controller.name} linearised there, with a multisine "
        f"of the same RMS and the encoder as the NN reads it (15.15 kHz updates, "
        f"whole counts), with the stage {baseline} and a {tau * 1e6:.0f} µs "
        f"delay (nn_linear). Peaks in dB.",
        "",
    ]
    data: dict[str, Any] = {}
    preds: dict[float, list[Any]] = {}
    several = len(levels) > 1
    if several:
        md += ["![by level](amplitude.png)", ""]
    for amp in sorted(levels):
        preds[amp] = predict(controller, baseline, rms_nm=amp, encoder=Encoder())
        table, data[f"{amp:g}"] = compare(levels[amp], preds[amp], tau)
        name = f"error_response_{amp:g}nm" if several else "error_response"
        figure(levels[amp], preds[amp], tau, out, name, f", {amp:g} nm RMS")
        md += [f"## Injected {amp:g} nm RMS", "", *table, "",
               f"![error response]({name}.png)", ""]  # fmt: skip
    if several:
        amplitude_figure(levels, preds, tau, out)
    (out / "injection.json").write_text(json.dumps(data))
    path = out / "injection.md"
    path.write_text("\n".join(md))
    return path
