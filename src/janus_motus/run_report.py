"""
Following-error reports for guarded runs, for any controller, any number of
axes, any path: metrics, figures and an animation from one run's record.

Signals (Signals.load): for each axis the controller drives, the reference
and the stage (µm from the measured rest) and the error, reference − stage
(nm); and the total, the error's norm across those axes (for one axis, |e|;
for three, the 3D distance). Only the run's scored rows (the path, not its
holds and lead-ins) unless asked otherwise.

Metrics (metrics): for every axis's signed error, mean, std, RMS, min, max,
peak-to-peak, the |e| sweep (mean, p50, p68, p90, p95, p99, p99.9, worst)
and the signed percentile bands (68, 90, 95, 99 %: lower, upper, width);
for the total (never negative), mean, std, RMS and its sweep.

Figures (figure, animate): a path view (one moved axis: reference and stage
against time; two: the plane at equal scale; three or more: an equal-scale
cube of the first three, the stage drawn at its error magnified ×k,
labelled), one error panel per axis with its 95 % band, and the total.
Long runs are drawn as a min/max envelope per pixel bin, so no peak is lost.

Colours as figures.py: the controller's (NN blue, PID orange), the
reference grey; every panel titled.
"""

from __future__ import annotations

# matplotlib's types are partial; as in plotting.py.
# pyright: reportUnknownMemberType=false, reportUnknownVariableType=false
# pyright: reportUnknownArgumentType=false, reportMissingModuleSource=false
# pyright: reportAttributeAccessIssue=false
import csv
import json
import os
import re
from collections.abc import Sequence
from concurrent.futures import ProcessPoolExecutor
from dataclasses import dataclass
from pathlib import Path
from typing import Any

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from PIL import Image  # noqa: E402

from janus_motus.figures import (  # noqa: E402
    COLOURS,
    LABELS,
    REF_GREY,
    TEXT,
    TEXT_2,
    nice,
    playback,
    style,
)
from janus_motus.nn_shadow import load_columns  # noqa: E402

RATE = 10_000.0
NM_PER_COUNT = 0.256
ABS_PERCENTILES = (50.0, 68.0, 90.0, 95.0, 99.0, 99.9)
BANDS = (68.0, 90.0, 95.0, 99.0)
TOTAL = "total"
# The norm over the moved axes only, where some driven axes are only held
# (the NN holding y and z on an x-only path): like for like with a
# controller that drives the moved axes alone.
TOTAL_MOVED = "total_moved"
# Points per drawn line before it is reduced to a min/max envelope.
MAX_POINTS = 4000
GIF_DPI = 80


# The window the stage's speed is averaged over.
SPEED_SMOOTH_S = 0.002
# The cube view draws y vertical and z into the page: a cone tilted from z
# then stands up, easier to follow (the data are not changed).
CUBE_ORDER = ("x", "z", "y")


def _speed(um: np.ndarray, idx: Sequence[int]) -> np.ndarray:
    if not len(idx) or len(um) < 2:
        return np.zeros(len(um))
    d = np.gradient(um[:, list(idx)], axis=0) * RATE  # µm/s
    return np.sqrt((d**2).sum(axis=1)) / 1000.0


def scored_samples(rows: Sequence[Any]) -> np.ndarray:
    """
    The capture samples of a run's scored rows: [a, b] (one stretch) or
    [[a, b], ...] (several, e.g. arcs without the hops between); table row r
    is sample r + 1.
    """

    spans = rows if isinstance(rows[0], list) else [rows]
    return np.concatenate([np.arange(int(a) + 1, int(b) + 1) for a, b in spans])


@dataclass(frozen=True)
class Signals:
    label: str
    controller: str  # nn | servo
    axes: tuple[str, ...]  # the axes the controller drives
    moved: tuple[str, ...]  # those the path moves
    t: np.ndarray  # s, from the start of the scored rows
    ref_um: np.ndarray  # [N, A]
    pos_um: np.ndarray  # [N, A]
    error_nm: np.ndarray  # [N, A], reference − stage
    output: np.ndarray  # [N, A], counts

    @property
    def ref_speed(self) -> np.ndarray:
        """The reference's speed along the path, over the moved axes (mm/s)."""

        return _speed(self.ref_um, [self.axes.index(a) for a in self.moved])

    @property
    def stage_speed(self) -> np.ndarray:
        """
        The stage's speed (mm/s), averaged over SPEED_SMOOTH_S: the encoder
        updates at about 15 kHz, so per-tick steps alternate.
        """

        idx = [self.axes.index(a) for a in self.moved]
        n = max(1, round(SPEED_SMOOTH_S * RATE))
        pos = self.pos_um[:, idx] if idx else self.pos_um[:, :1]
        if n > 1 and len(pos) > n:
            # Padded with the end values: zeros would fake a jump at each end.
            k = np.ones(n) / n
            padded = np.pad(pos, ((n, n), (0, 0)), mode="edge")
            pos = np.stack(
                [
                    np.convolve(padded[:, i], k, mode="same")[n:-n]
                    for i in range(pos.shape[1])
                ],
                axis=1,
            )
        return _speed(pos, list(range(pos.shape[1])))

    @property
    def total_nm(self) -> np.ndarray:
        return np.sqrt((self.error_nm**2).sum(axis=1))

    @classmethod
    def load(cls, record: Path, label: str = "", whole: bool = False) -> Signals:
        """
        A run directory (nn_run.h5 and result.json). Capture sample s holds
        what the loop ticked on together, the table's row s − 1, so
        the scored rows a..b are samples a + 1 .. b + 1.
        """

        r: dict[str, Any] = json.loads((record / "result.json").read_text())
        axes = tuple(r["axes"])
        h5 = record / "nn_run.h5"
        rig_axes = ("x", "y", "z")
        enc = [f"INENC{rig_axes.index(a) + 1}.VAL" for a in axes]
        pgen = [f"PGEN{i + 1}.OUT" for i in range(len(axes))]
        if r["kind"] == "nn":
            outs = [f"NN1.OUT{i}" for i in range(len(axes))]
        else:
            outs = [f"{r['loop']}.OUTPUT"]
        pos = load_columns(h5, enc).astype(np.float64)
        ref = load_columns(h5, pgen).astype(np.float64) * float(r["counts_per_unit"])
        out = load_columns(h5, outs).astype(np.float64)
        rest = np.asarray(r["rest_counts"], np.float64)
        rows = r.get("scored")
        sl: slice | np.ndarray
        if whole or rows is None:
            sl = slice(None)
        else:
            sl = scored_samples(rows)
            sl = sl[sl < len(pos)]  # the capture can end a sample short
        um = NM_PER_COUNT / 1000.0
        ref_um = (ref[sl] - rest) * um
        pos_um = (pos[sl] - rest) * um
        moved = tuple(a for i, a in enumerate(axes) if np.ptp(ref_um[:, i]) > 1e-3)
        return cls(
            label=label or record.name,
            controller=str(r["kind"]),
            axes=axes,
            moved=moved,
            t=np.arange(len(ref_um)) / RATE,
            ref_um=ref_um,
            pos_um=pos_um,
            error_nm=(ref_um - pos_um) * 1000.0,
            output=out[sl],
        )


def signed_metrics(e: np.ndarray) -> dict[str, float]:
    """One axis's signed error (nm)."""

    a = np.abs(e)
    m: dict[str, float] = {
        "mean": float(e.mean()),
        "std": float(e.std()),
        "rms": float(np.sqrt(np.mean(e**2))),
        "min": float(e.min()),
        "max": float(e.max()),
        "peak_to_peak": float(np.ptp(e)),
        "mean_abs": float(a.mean()),
    }
    for p in ABS_PERCENTILES:
        m[f"abs_p{p:g}"] = float(np.percentile(a, p))
    m["abs_worst"] = float(a.max())
    for band in BANDS:
        lo, hi = np.percentile(e, [(100 - band) / 2, (100 + band) / 2])
        m[f"band{band:g}_lo"] = float(lo)
        m[f"band{band:g}_hi"] = float(hi)
        m[f"band{band:g}_width"] = float(hi - lo)
    m.update(spectrum(e))
    return m


# Where the error's power lies (Hz): the share in each band, the strongest
# line. 150-300 Hz holds the NN's lightly damped mode.
SPECTRUM_BANDS = ((0.0, 50.0), (50.0, 150.0), (150.0, 300.0), (300.0, RATE / 2))


def spectrum(e: np.ndarray) -> dict[str, float]:
    if len(e) < 64:
        return {}
    x = (e - e.mean()) * np.hanning(len(e))
    power = np.abs(np.fft.rfft(x)) ** 2
    f = np.fft.rfftfreq(len(e), 1.0 / RATE)
    total = float(power[1:].sum()) or 1.0
    out: dict[str, float] = {}
    for lo, hi in SPECTRUM_BANDS:
        k = (f >= lo) & (f < hi) & (f > 0)
        out[f"power_{lo:g}_{hi:g}hz_share"] = float(power[k].sum() / total)
    out["peak_hz"] = float(f[1:][int(np.argmax(power[1:]))])
    return out


def total_metrics(n: np.ndarray) -> dict[str, float]:
    """The error norm (nm, never negative)."""

    m: dict[str, float] = {
        "mean": float(n.mean()),
        "std": float(n.std()),
        "rms": float(np.sqrt(np.mean(n**2))),
    }
    for p in ABS_PERCENTILES:
        m[f"p{p:g}"] = float(np.percentile(n, p))
    m["worst"] = float(n.max())
    return m


def metrics(s: Signals) -> dict[str, dict[str, float]]:
    """
    Per axis (signed) and the total; plus each axis's output range.
    """

    out: dict[str, dict[str, float]] = {}
    for i, axis in enumerate(s.axes):
        m = signed_metrics(s.error_nm[:, i])
        if i < s.output.shape[1]:
            o = s.output[:, i]
            m["output_rms"] = float(np.sqrt(np.mean(o**2)))
            m["output_max_abs"] = float(np.abs(o).max())
        out[axis] = m
    out[TOTAL] = total_metrics(s.total_nm)
    if s.moved and set(s.moved) != set(s.axes):
        idx = [s.axes.index(a) for a in s.moved]
        moved = np.sqrt((s.error_nm[:, idx] ** 2).sum(axis=1))
        out[TOTAL_MOVED] = total_metrics(moved)
    return out


def write_metrics(path: Path, s: Signals, m: dict[str, dict[str, float]]) -> list[Path]:
    """metrics.json and metrics.csv (one row per signal, one column per metric)."""

    path.mkdir(parents=True, exist_ok=True)
    meta = {
        "label": s.label,
        "controller": s.controller,
        "axes": list(s.axes),
        "moved": list(s.moved),
        "seconds": float(len(s.t) / RATE),
    }
    j = path / "metrics.json"
    j.write_text(json.dumps({**meta, "metrics": m}, indent=2))
    c = path / "metrics.csv"
    keys = list(dict.fromkeys(k for v in m.values() for k in v))
    with c.open("w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["signal", *keys])
        for name, v in m.items():
            w.writerow([name, *[v.get(k, "") for k in keys]])
    return [j, c]


# What metrics_table prints, per signal kind: (heading, key).
AXIS_COLUMNS = (
    ("mean", "mean"), ("std", "std"), ("RMS", "rms"), ("mean |e|", "mean_abs"),
    ("p50", "abs_p50"), ("p68", "abs_p68"), ("p90", "abs_p90"), ("p95", "abs_p95"),
    ("p99", "abs_p99"), ("p99.9", "abs_p99.9"), ("worst", "abs_worst"),
    ("95% band", "band95"), ("99% band", "band99"),
)  # fmt: skip
TOTAL_COLUMNS = (
    ("mean", "mean"), ("std", "std"), ("RMS", "rms"), ("p50", "p50"), ("p68", "p68"),
    ("p90", "p90"), ("p95", "p95"), ("p99", "p99"), ("p99.9", "p99.9"),
    ("worst", "worst"),
)  # fmt: skip


def _cell(m: dict[str, float], key: str) -> str:
    if key.startswith("band"):
        return f"{m[key + '_lo']:,.1f} .. {m[key + '_hi']:,.1f}"
    return f"{m[key]:,.2f}" if key == "mean" else f"{m[key]:,.1f}"


def metrics_table(m: dict[str, dict[str, float]]) -> list[str]:
    """Markdown: the axes' signed metrics, then the total's."""

    axes = [k for k in m if k not in (TOTAL, TOTAL_MOVED)]
    lines = [
        "| axis | " + " | ".join(h for h, _ in AXIS_COLUMNS) + " |",
        "|---|" + "---:|" * len(AXIS_COLUMNS),
    ]
    for a in axes:
        lines.append(
            f"| {a} | " + " | ".join(_cell(m[a], k) for _, k in AXIS_COLUMNS) + " |"
        )
    lines += [
        "",
        "| total (norm) | " + " | ".join(h for h, _ in TOTAL_COLUMNS) + " |",
        "|---|" + "---:|" * len(TOTAL_COLUMNS),
        "| all driven: " + ", ".join(axes) + " | "
        + " | ".join(_cell(m[TOTAL], k) for _, k in TOTAL_COLUMNS) + " |",
    ]  # fmt: skip
    if TOTAL_MOVED in m:
        cells = " | ".join(_cell(m[TOTAL_MOVED], k) for _, k in TOTAL_COLUMNS)
        lines.append(f"| moved only | {cells} |")
    return lines


def aggregate(
    runs: Sequence[dict[str, dict[str, float]]],
) -> dict[str, dict[str, tuple[float, float]]]:
    """Each metric's mean and sample std over repeats."""

    out: dict[str, dict[str, tuple[float, float]]] = {}
    for signal in runs[0]:
        out[signal] = {}
        for key in runs[0][signal]:
            v = np.array([r[signal][key] for r in runs if key in r.get(signal, {})])
            spread = float(v.std(ddof=1)) if len(v) > 1 else 0.0
            out[signal][key] = (float(v.mean()), spread)
    return out


def aggregate_table(
    agg: dict[str, dict[str, tuple[float, float]]], n: int
) -> list[str]:
    """Markdown: mean ± std over n repeats, as metrics_table."""

    def cell(m: dict[str, tuple[float, float]], key: str) -> str:
        if key.startswith("band"):
            lo, hi = m[key + "_lo"], m[key + "_hi"]
            return f"{lo[0]:,.1f} .. {hi[0]:,.1f}"
        mean, sd = m[key]
        digits = 2 if key == "mean" else 1
        if n < 2:
            return f"{mean:,.{digits}f}"
        return f"{mean:,.{digits}f} ± {sd:,.{digits}f}"

    axes = [k for k in agg if k not in (TOTAL, TOTAL_MOVED)]
    lines = [
        "| axis | " + " | ".join(h for h, _ in AXIS_COLUMNS) + " |",
        "|---|" + "---:|" * len(AXIS_COLUMNS),
    ]
    for a in axes:
        lines.append(
            f"| {a} | " + " | ".join(cell(agg[a], k) for _, k in AXIS_COLUMNS) + " |"
        )
    lines += [
        "",
        "| total (norm) | " + " | ".join(h for h, _ in TOTAL_COLUMNS) + " |",
        "|---|" + "---:|" * len(TOTAL_COLUMNS),
        "| all driven: " + ", ".join(axes) + " | "
        + " | ".join(cell(agg[TOTAL], k) for _, k in TOTAL_COLUMNS) + " |",
    ]  # fmt: skip
    if TOTAL_MOVED in agg:
        cells = " | ".join(cell(agg[TOTAL_MOVED], k) for _, k in TOTAL_COLUMNS)
        lines.append(f"| moved only | {cells} |")
    return lines


def envelope(
    t: np.ndarray, y: np.ndarray, points: int = MAX_POINTS
) -> tuple[np.ndarray, np.ndarray]:
    """
    At most 'points' samples: below that, as is; above, each bin's min and
    max in time order, so no peak is lost when drawn.
    """

    n = len(y)
    if n <= points:
        return t, y
    bins = points // 2
    edges = np.linspace(0, n, bins + 1).astype(int)
    tt = np.empty(2 * bins)
    yy = np.empty(2 * bins)
    for b in range(bins):
        seg = y[edges[b] : edges[b + 1]]
        i_lo, i_hi = int(np.argmin(seg)), int(np.argmax(seg))
        first, second = sorted((i_lo, i_hi))
        tt[2 * b] = t[edges[b] + first]
        tt[2 * b + 1] = t[edges[b] + second]
        yy[2 * b] = seg[first]
        yy[2 * b + 1] = seg[second]
    return tt, yy


@dataclass
class Layout:
    fig: plt.Figure
    path: Any  # the path axes (2D or 3D)
    speed: Any  # the speeds' panel
    errors: list[Any]  # one per axis
    total: Any
    view: str  # time | plane | cube
    k: float  # error magnification in the path view (1: none)
    shown: np.ndarray  # stage as drawn in the path view [N, 2 or 3]
    ref: np.ndarray  # reference as drawn [N, 2 or 3]
    path_axes: tuple[str, ...]


def _layout(s: Signals, title: str) -> Layout:
    n_ax = len(s.axes)
    rows = n_ax + 2  # the speeds, each axis's error, the total
    fig = plt.figure(figsize=(10.0, 1.6 * rows + 0.8))
    grid = fig.add_gridspec(
        rows, 2, width_ratios=(1.0, 1.45), hspace=0.6, wspace=0.34, top=0.92
    )
    moved = s.moved or s.axes[:1]
    idx = [s.axes.index(a) for a in moved]
    if len(moved) >= 3:
        view = "cube"
        path = fig.add_subplot(grid[:, 0], projection="3d")
        use = idx[:3]
        names = [s.axes[i] for i in use]
        if set(names) == set(CUBE_ORDER):
            use = [s.axes.index(a) for a in CUBE_ORDER]
    elif len(moved) == 2:
        view = "plane"
        path = fig.add_subplot(grid[:, 0])
        use = idx
    else:
        view = "time"
        path = fig.add_subplot(grid[:, 0])
        use = idx[:1]
    ref = s.ref_um[:, use]
    pos = s.pos_um[:, use]
    span = float(np.ptp(ref, axis=0).max()) if len(ref) else 1.0
    if view == "time":
        k = 1.0
        shown = pos
    else:
        err = pos - ref
        k = nice(0.12 * span / max(float(np.abs(err).max()), 1e-9))
        shown = ref + k * err
    path_axes = tuple(s.axes[i] for i in use)
    if view == "cube":
        centre = (ref.max(axis=0) + ref.min(axis=0)) / 2.0
        half = 0.55 * span
        path.set_xlim(centre[0] - half, centre[0] + half)
        path.set_ylim(centre[1] - half, centre[1] + half)
        path.set_zlim(centre[2] - half, centre[2] + half)
        path.set_box_aspect((1, 1, 1))
        for setter, a in zip(
            (path.set_xlabel, path.set_ylabel, path.set_zlabel), path_axes, strict=True
        ):
            setter(f"{a} (µm)", fontsize=8)
        path.tick_params(labelsize=7)
        path.set_title(f"path grey, stage error ×{k:g}", fontsize=9)
    elif view == "plane":
        path.set_aspect("equal")
        path.set_xlabel(f"{path_axes[0]} (µm from rest)")
        path.set_ylabel(f"{path_axes[1]} (µm from rest)")
        path.set_title(f"path grey, stage error ×{k:g}", loc="left")
    else:
        path.set_xlabel("time (s)")
        path.set_ylabel(f"{path_axes[0]} (µm from rest)")
        path.set_title("reference grey, stage", loc="left")
    speed = fig.add_subplot(grid[0, 1])
    speed.set_ylabel("speed (mm/s)")
    speed.set_title("speed (grey: reference)", loc="left", fontsize=9)
    speed.tick_params(labelbottom=False)
    errors = []
    for row, axis in enumerate(s.axes, start=1):
        ax = fig.add_subplot(grid[row, 1], sharex=speed)
        ax.set_ylabel(f"{axis} error (nm)")
        held = "" if axis in s.moved else " (held at rest)"
        ax.set_title(f"{axis}{held}", loc="left", fontsize=9)
        ax.tick_params(labelbottom=False)
        errors.append(ax)
    total = fig.add_subplot(grid[n_ax + 1, 1], sharex=speed)
    total.set_ylabel("total (nm)")
    total.set_xlabel("time (s)")
    total.set_title(
        "total |e|" if n_ax == 1 else f"total (norm {', '.join(s.axes)})",
        loc="left", fontsize=9,
    )  # fmt: skip
    fig.suptitle(title, x=0.02, ha="left", fontsize=11, fontweight="bold", color=TEXT)
    return Layout(fig, path, speed, errors, total, view, k, shown, ref, path_axes)


def _bands(ax: Any, m: dict[str, float]) -> None:
    for key in ("band95_lo", "band95_hi"):
        ax.axhline(m[key], color=TEXT_2, lw=0.7, ls="--")
    note = f"95% band {m['band95_lo']:,.0f} .. {m['band95_hi']:,.0f} nm"
    ax.text(1.0, 1.02, note, transform=ax.transAxes, ha="right", va="bottom",
            fontsize=7, color=TEXT_2)  # fmt: skip


def title_of(s: Signals) -> str:
    return f"{s.label}: {LABELS.get(s.controller, s.controller)}"


def figure(
    s: Signals, out: Path, name: str, m: dict[str, dict[str, float]] | None = None
) -> list[Path]:
    """
    The whole run at once (SVG and PNG): the path view, each axis's error
    with its 95 % band, and the total.
    """

    style()
    m = m or metrics(s)
    lay = _layout(s, title_of(s))
    colour = COLOURS[s.controller]
    t = s.t
    if lay.view == "cube":
        lay.path.plot(*lay.ref.T, color=REF_GREY, lw=0.8)
        lay.path.plot(*lay.shown[:: max(1, len(t) // 20_000)].T, color=colour, lw=0.8)
    elif lay.view == "plane":
        step = max(1, len(t) // 20_000)
        lay.path.plot(lay.ref[::step, 0], lay.ref[::step, 1], color=REF_GREY, lw=1.2)
        lay.path.plot(lay.shown[::step, 0], lay.shown[::step, 1], color=colour, lw=0.7)
    else:
        lay.path.plot(*envelope(t, lay.ref[:, 0]), color=REF_GREY, lw=2.0)
        lay.path.plot(*envelope(t, lay.shown[:, 0]), color=colour, lw=0.8)
    for i, ax in enumerate(lay.errors):
        ax.plot(*envelope(t, s.error_nm[:, i]), color=colour, lw=0.6)
        _bands(ax, m[s.axes[i]])
    ref_v, stage_v = s.ref_speed, s.stage_speed
    lay.speed.plot(*envelope(t, ref_v), color=REF_GREY, lw=1.6)
    lay.speed.plot(*envelope(t, stage_v), color=colour, lw=0.6)
    lay.speed.text(1.0, 1.02, f"reference median {np.median(ref_v):,.2f}, peak "
                   f"{ref_v.max():,.2f} mm/s", transform=lay.speed.transAxes,
                   ha="right", va="bottom", fontsize=7, color=TEXT_2)  # fmt: skip
    lay.total.plot(*envelope(t, s.total_nm), color=TEXT, lw=0.6)
    rms = m[TOTAL]["rms"]
    lay.total.text(1.0, 1.02, f"RMS {rms:,.0f} · p99 {m[TOTAL]['p99']:,.0f} · worst "
                   f"{m[TOTAL]['worst']:,.0f} nm", transform=lay.total.transAxes,
                   ha="right", va="bottom", fontsize=7, color=TEXT_2)  # fmt: skip
    out.mkdir(parents=True, exist_ok=True)
    paths = [out / f"{name}.svg", out / f"{name}.png"]
    lay.fig.savefig(paths[0], bbox_inches="tight")
    lay.fig.savefig(paths[1], dpi=130, bbox_inches="tight")
    plt.close(lay.fig)
    return paths


def animate(
    s: Signals,
    out: Path,
    name: str,
    m: dict[str, dict[str, float]] | None = None,
    frames: int = 150,
    fps: int = 15,
) -> Path:
    """
    The run drawing on (GIF): the path view with a trail and the stage's
    marker, each axis's error and the total, in step; playback labelled.
    """

    style()
    m = m or metrics(s)
    lay = _layout(s, title_of(s))
    colour = COLOURS[s.controller]
    t = s.t
    n = len(t)
    step = max(1, n // 20_000)
    if lay.view == "cube":
        lay.path.plot(*lay.ref[::step].T, color=REF_GREY, lw=0.8)
        (trail,) = lay.path.plot([], [], [], color=colour, lw=1.2)
        (mark,) = lay.path.plot([], [], [], "o", color=colour, ms=6, mec="white")
    elif lay.view == "plane":
        lay.path.plot(lay.ref[::step, 0], lay.ref[::step, 1], color=REF_GREY, lw=1.0)
        (trail,) = lay.path.plot([], [], color=colour, lw=1.2)
        (mark,) = lay.path.plot([], [], "o", color=colour, ms=6, mec="white")
    else:
        lay.path.plot(*envelope(t, lay.ref[:, 0]), color=REF_GREY, lw=2.0)
        lay.path.set_xlim(0, t[-1])
        (trail,) = lay.path.plot([], [], color=colour, lw=0.9)
        (mark,) = lay.path.plot([], [], "o", color=colour, ms=6, mec="white")
    lines = []
    for i, ax in enumerate(lay.errors):
        e = s.error_nm[:, i]
        ax.set_xlim(0, t[-1])
        pad = 0.1 * max(float(np.ptp(e)), 1.0)
        ax.set_ylim(float(e.min()) - pad, float(e.max()) + pad)
        _bands(ax, m[s.axes[i]])
        (ln,) = ax.plot([], [], color=colour, lw=0.6)
        lines.append((ln, e))
    tot = s.total_nm
    ref_v, stage_v = s.ref_speed, s.stage_speed
    lay.speed.set_xlim(0, t[-1])
    lay.speed.set_ylim(0, max(float(ref_v.max()), float(stage_v.max()), 1e-3) * 1.15)
    lay.speed.plot(*envelope(t, ref_v), color=REF_GREY, lw=1.6)
    (vline,) = lay.speed.plot([], [], color=colour, lw=0.6)
    readout = lay.fig.text(0.02, 0.86, "", fontsize=9, color=TEXT, family="monospace")
    lay.total.set_ylim(0, float(tot.max()) * 1.1)
    (tline,) = lay.total.plot([], [], color=TEXT, lw=0.6)
    magnified = f" · path view: stage error ×{lay.k:g}" if lay.view != "time" else ""
    lay.fig.text(0.02, 0.005, playback(n / RATE, frames, fps) + magnified,
                 color=TEXT_2, fontsize=8)  # fmt: skip
    tail = max(50, n // 8)

    def draw(i: int):  # type: ignore[no-untyped-def]
        j = max(2, int((i + 1) / frames * n))
        a = max(0, j - tail) if lay.view != "time" else 0
        sh = lay.shown
        if lay.view == "cube":
            trail.set_data_3d(sh[a:j:step, 0], sh[a:j:step, 1], sh[a:j:step, 2])
            mark.set_data_3d([sh[j - 1, 0]], [sh[j - 1, 1]], [sh[j - 1, 2]])
        elif lay.view == "plane":
            trail.set_data(sh[a:j:step, 0], sh[a:j:step, 1])
            mark.set_data([sh[j - 1, 0]], [sh[j - 1, 1]])
        else:
            trail.set_data(*envelope(t[:j], sh[:j, 0], MAX_POINTS // 2))
            mark.set_data([t[j - 1]], [sh[j - 1, 0]])
        for ln, e in lines:
            ln.set_data(*envelope(t[:j], e[:j], MAX_POINTS // 2))
        tline.set_data(*envelope(t[:j], tot[:j], MAX_POINTS // 2))
        vline.set_data(*envelope(t[:j], stage_v[:j], MAX_POINTS // 2))
        readout.set_text(
            f"t {t[j - 1]:6.2f} s\n"
            f"v reference {ref_v[j - 1]:5.2f} mm/s\n"
            f"v stage     {stage_v[j - 1]:5.2f} mm/s\n"
            f"error       {tot[j - 1]:5.0f} nm"
        )
        return []

    # Blitted: the static parts (axes, ticks, titles, the reference) drawn
    # once; each frame restores them and draws only what moves, once, and is
    # taken straight from the canvas (36 s a GIF before, drawn whole twice).
    moving = [trail, mark, tline, vline, readout, *(ln for ln, _ in lines)]
    for artist in moving:
        artist.set_animated(True)
    lay.fig.set_dpi(GIF_DPI)
    canvas = lay.fig.canvas
    canvas.draw()
    background = canvas.copy_from_bbox(lay.fig.bbox)

    def render(i: int) -> Image.Image:
        draw(i)
        canvas.restore_region(background)
        for artist in moving:
            if artist.axes is not None:
                artist.axes.draw_artist(artist)
            else:
                lay.fig.draw_artist(artist)
        return Image.fromarray(np.asarray(canvas.buffer_rgba())[..., :3])

    # One palette for every frame, from the last (it holds every colour the
    # animation uses; the first has barely any of the stage's colour, which
    # then came out grey): smaller files, no per-frame quantising search.
    last = render(frames - 1)
    # ...with swatches of the figure's own colours, so a colour drawn in
    # only a few pixels (a thin line) is never merged into a nearby grey.
    swatch = 48
    keys = [COLOURS["nn"], COLOURS["servo"], REF_GREY, TEXT, TEXT_2, "#ffffff"]
    source = Image.new("RGB", (last.width, last.height + swatch), "white")
    source.paste(last, (0, 0))
    for k, colour in enumerate(keys):
        source.paste(
            colour, (k * swatch, last.height, (k + 1) * swatch, last.height + swatch)
        )
    palette = source.quantize(colors=64, method=Image.Quantize.MEDIANCUT)
    images = [
        render(i).quantize(palette=palette, dither=Image.Dither.NONE)
        for i in range(frames)
    ]
    out.mkdir(parents=True, exist_ok=True)
    path = out / f"{name}.gif"
    images[0].save(
        path,
        save_all=True,
        append_images=images[1:],
        duration=round(1000 / fps),
        loop=0,
    )
    plt.close(lay.fig)
    return path


__all__ = [
    "Signals",
    "aggregate",
    "aggregate_table",
    "animate",
    "figure",
    "metrics",
    "metrics_table",
    "write_metrics",
]


def _group(job: tuple[Any, ...]) -> tuple[list[dict[str, dict[str, float]]], list[str]]:
    """
    One item/case/controller: every repeat's metrics written, and repeat 1's
    figure and animation; returns the metrics and the report's link lines.
    Top level, so a process pool can run it.
    """

    label, runs, where, out, figures_too, gifs, nn_label = job
    LABELS["nn"] = nn_label  # a worker process: the session's network
    per_run: list[dict[str, dict[str, float]]] = []
    first: Signals | None = None
    for r in runs:
        sig = Signals.load(Path(r["record"]), label=label)
        m = metrics(sig)
        write_metrics(where / f"rep{r['repeat'] + 1}", sig, m)
        per_run.append(m)
        if first is None:
            first = sig
    links: list[str] = []
    if figures_too and first is not None:
        figs = figure(first, where, "run", per_run[0])
        rel = figs[0].relative_to(out)
        links.append(f"Figure (repeat 1): [{rel}]({rel})")
        if gifs:
            g = animate(first, where, "run", per_run[0]).relative_to(out)
            links.append(f"Animation (repeat 1): [{g}]({g})")
    return per_run, links


def report_session(
    session: Path,
    gifs: bool = True,
    all_cases: bool = False,
    workers: int | None = None,
) -> Path:
    """
    Every item, case and controller of a session (session.json): each
    repeat's metrics, the mean ± std over repeats, and repeat 1's figure and
    animation (items with at most FIGURE_CASES cases, or every case with
    all_cases); into <session>/report, with report.md. The groups render in
    parallel ('workers' processes, default one per core, at most one per
    group); the report reads the same either way.
    """

    raw = json.loads((session / "session.json").read_text())
    # Sessions before the nn_controller field ran v13t-stage46.
    nn_label = f"NN ({raw.get('nn_controller') or 'v13t-stage46'})"
    LABELS["nn"] = nn_label
    groups: dict[tuple[str, str, str], list[dict[str, Any]]] = {}
    for r in raw["runs"]:
        if r.get("tripped"):
            continue
        groups.setdefault((r["item"], r["case"], r["controller"]), []).append(r)
    cases_per_item: dict[str, set[str]] = {}
    for item, case, _ in groups:
        cases_per_item.setdefault(item, set()).add(case)
    out = session / "report"
    jobs: list[tuple[Any, ...]] = []
    for (item, case, ctrl), runs in groups.items():
        runs.sort(key=lambda r: r["repeat"])
        where = out / item.replace(" ", "_") / f"{case}_{ctrl}".replace(" ", "_")
        figures_too = all_cases or len(cases_per_item[item]) <= FIGURE_CASES
        # Injection items' references are a multisine on passes: no GIFs.
        gif = gifs and not item.startswith(("floor", "inject"))
        jobs.append((f"{item}/{case}", runs, where, out, figures_too, gif, nn_label))
    n = min(workers or os.cpu_count() or 1, len(jobs)) or 1
    if n > 1:
        with ProcessPoolExecutor(max_workers=n) as pool:
            results = list(pool.map(_group, jobs))
    else:
        results = [_group(job) for job in jobs]

    lines = [
        f"# Following-error report: {raw.get('name', session.name)}",
        "",
        f"Board: {raw.get('idn', '?')}. Every figure in nm. Per axis: the signed "
        "error reference − stage (mean, std, RMS), |e| (mean, percentiles, worst) "
        "and the signed percentile bands; the total is the error's norm over the "
        "controller's axes. Mean ± std over the repeats where there are several. "
        "Only each run's scored path (not its holds and lead-ins).",
        "",
    ]
    all_metrics: dict[tuple[str, str, str], list[dict[str, dict[str, float]]]] = {}
    for (key, runs), (per_run, links) in zip(groups.items(), results, strict=True):
        item, case, ctrl = key
        all_metrics[key] = per_run
        lines += [f"## {item} / {case}: {LABELS.get(ctrl, ctrl)} (n = {len(runs)})", ""]
        lines += aggregate_table(aggregate(per_run), len(runs))
        if links:
            lines += ["", *links]
        lines.append("")
    matrix, _ = line_matrix(session, all_metrics)
    lines[4:4] = matrix  # after the header, before the items
    out.mkdir(parents=True, exist_ok=True)
    if any(r["item"].startswith("inject") for r in raw["runs"]):
        from janus_motus.injection import report as injection_report
        from janus_motus.nn_linear import DEFAULT_BASELINE
        from janus_motus.nn_shadow import CONTROLLERS

        controller = CONTROLLERS / str(raw.get("nn_controller", "v13t-stage46"))
        inj = injection_report(session, controller, DEFAULT_BASELINE)
        if inj is not None:
            lines[4:4] = [
                "## Closed-loop injection",
                "",
                f"Measured against predicted: [{inj.relative_to(session)}]"
                f"(../{inj.relative_to(session)}).",
                "",
            ]
    (out / "report.md").write_text("\n".join(lines) + "\n")
    return out / "report.md"


FIGURE_CASES = 4
DIRECTION_ITEM = re.compile(
    r"^(line|drift|arcs)_([+-][xyz](?:[+-][xyz])?)_([\d.]+)mm_s$"
)
KIND_TITLES = {
    "line": "straight lines",
    "drift": "drifting circles (velocity in one quadrant)",
    "arcs": "quarter-wind arcs (velocity in one quadrant)",
}


# The two oscillations of the NN closed loop: about 80 Hz (rung by
# -z) and about 200 Hz (y-dominant; rung by -x, +-y, +z).
MODE_BANDS = (("80 Hz", "power_50_150hz_share"), ("200 Hz", "power_150_300hz_share"))


def _mode_share(
    m: dict[str, dict[str, float]], key: str = "power_150_300hz_share"
) -> float:
    """
    The share of the error's power in a band over every driven axis (each
    axis's share weighted by its power): a mode shows on an axis that is only
    held (the 200 Hz one is y-dominant).
    """

    axes = [a for a in m if a not in (TOTAL, TOTAL_MOVED)]
    power = [m[a]["rms"] ** 2 for a in axes]
    total = sum(power) or 1.0
    shares = [m[a].get(key, 0.0) for a in axes]
    return sum(p * sh for p, sh in zip(power, shares, strict=True)) / total


def line_matrix(
    session: Path, groups: dict[tuple[str, str, str], list[dict[str, dict[str, float]]]]
) -> tuple[list[str], list[Path]]:
    """
    For <kind>_<direction>_<speed>mm_s items (kind line, drift or arcs;
    direction +x, or +x-z for a plane): the error of the moved axis (one
    direction) or of the moved axes together, and the share of the error's
    power at 150-300 Hz over all axes, against speed, per direction: a table
    and a figure per kind.
    """

    rows: dict[tuple[str, str, str], dict[float, tuple[float, ...]]] = {}
    for (item, _, ctrl), runs in groups.items():
        hit = DIRECTION_ITEM.match(item)
        if not hit:
            continue
        kind, direction, speed = hit.group(1), hit.group(2), float(hit.group(3))
        key = (
            direction[1]
            if len(direction) == 2
            else (TOTAL_MOVED if TOTAL_MOVED in runs[0] else TOTAL)
        )
        rms = [r[key]["rms"] for r in runs]
        p99 = [r[key]["abs_p99" if len(direction) == 2 else "p99"] for r in runs]
        shares = [
            float(np.mean([_mode_share(r, k) for r in runs])) for _, k in MODE_BANDS
        ]
        rows.setdefault((kind, ctrl, direction), {})[speed] = (
            float(np.mean(rms)),
            float(np.mean(p99)),
            *shares,
        )
    if not rows:
        return [], []
    out_lines: list[str] = []
    paths: list[Path] = []
    out = session / "report"
    out.mkdir(parents=True, exist_ok=True)
    style()
    palette = ["#257de0", "#6a4ce2", "#00b894", "#f2a600"]
    for kind in ("line", "drift", "arcs"):
        mine = {k: v for k, v in rows.items() if k[0] == kind}
        if not mine:
            continue
        speeds = sorted({v for d in mine.values() for v in d})
        directions = sorted({k[2] for k in mine}, key=lambda d: ("xyz".index(d[1]), d))
        out_lines += [
            f"## Direction matrix: {KIND_TITLES[kind]}",
            "",
            "RMS / p99 |e| in nm (the moved axis; the moved axes' norm for a "
            "plane), and the share of the error's power over all axes in the "
            "NN's two oscillations' bands: 50-150 Hz (about 80 Hz) and "
            "150-300 Hz (about 200 Hz); mean over repeats.",
            "",
            "| controller | direction | "
            + " | ".join(f"{v:g} mm/s" for v in speeds)
            + " |",
            "|---|---|" + "---:|" * len(speeds),
        ]
        controllers = sorted(
            {k[1] for k in mine},
            key=lambda c: ({"nn": 0, "servo": 1}.get(c, 2), c),
        )
        for ctrl in controllers:
            for d in directions:
                cells = mine.get((kind, ctrl, d))
                if not cells:
                    continue
                row = []
                for v in speeds:
                    if v in cells:
                        rms, p99, low, high = cells[v]
                        row.append(
                            f"{rms:,.0f} / {p99:,.0f} "
                            f"(80 Hz {100 * low:.0f}%, 200 Hz {100 * high:.0f}%)"
                        )
                    else:
                        row.append("-")
                label = LABELS.get(ctrl, ctrl)
                out_lines.append(f"| {label} | {d} | " + " | ".join(row) + " |")
        out_lines.append("")
        fig, (a1, a2, a3) = plt.subplots(1, 3, figsize=(13.0, 4.0))
        # The figure shows one controller: the NN if the session ran it.
        shown = controllers[0]
        for n, d in enumerate(directions):
            cells = mine.get((kind, shown, d))
            if not cells:
                continue
            vs = sorted(cells)
            positive = d[0] == "+"
            c = (
                palette[("xyz".index(d[1])) % len(palette)]
                if len(d) == 2
                else palette[n % 4]
            )
            style_args = {
                "ls": "-" if positive else "--",
                "marker": "o" if positive else "s",
                "color": c,
                "label": d,
            }
            a1.plot(vs, [cells[v][0] for v in vs], **style_args)
            a2.plot(vs, [100 * cells[v][2] for v in vs], **style_args)
            a3.plot(vs, [100 * cells[v][3] for v in vs], **style_args)
        a1.set_xlabel("speed (mm/s)")
        a1.set_ylabel("RMS error (nm)")
        a1.set_title(
            f"{LABELS.get(shown, shown)}, {KIND_TITLES[kind]}: error",
            loc="left",
            fontsize=9,
        )
        bands = (("50-150 Hz", "~80 Hz"), ("150-300 Hz", "~200 Hz"))
        for ax, (band, label) in zip((a2, a3), bands, strict=True):
            ax.set_xlabel("speed (mm/s)")
            ax.set_ylabel(f"error power at {band}, all axes (%)")
            ax.set_title(f"the {label} oscillation's share", loc="left", fontsize=9)
            ax.set_ylim(0, 100)
        a3.legend(loc="best", ncols=3)
        for ax in (a1, a2, a3):
            ax.set_xticks(speeds)
        name = f"{kind}_matrix"
        figs = [out / f"{name}.svg", out / f"{name}.png"]
        fig.savefig(figs[0], bbox_inches="tight")
        fig.savefig(figs[1], dpi=140, bbox_inches="tight")
        plt.close(fig)
        paths += figs
        out_lines += [f"![{kind} matrix]({name}.png)", ""]
    return out_lines, paths
