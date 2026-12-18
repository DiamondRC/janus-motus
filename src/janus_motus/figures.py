"""
Figures and animations for the write-up, from a comparison session's runs.

Static (PNG and SVG, for print): the tracking gain of the PID against the
NN (one path, and the stage/reference gain against frequency over every
suite case, the PID's largest marked); drive.json, both controllers' error
over the run; two NN repeats on the drive ramp, side by side; the percentile
sweep (p50, p95, p99, worst) per item.

Animated (GIF, for presenting): NN and PID side by side on one x-only path
as a time series, slowed down and labelled so; and the NN on 3D workspace
paths, the true-scale path with the stage drawn at its error magnified (an
error of tens of nm on a path of hundreds of µm is invisible at true scale),
beside the error over time.

Colours: the reference palette's categorical slots 1 and 2 (blue the NN,
orange the PID; validated as a pair, all-pairs, both modes), the reference
in neutral grey; text in text inks; a legend or direct label on every
panel, since orange sits under 3:1 on white.
"""

from __future__ import annotations

# matplotlib's types are partial; as in plotting.py.
# pyright: reportUnknownMemberType=false, reportUnknownVariableType=false
# pyright: reportUnknownArgumentType=false, reportUnknownLambdaType=false
# pyright: reportMissingModuleSource=false, reportAttributeAccessIssue=false
import json
from dataclasses import dataclass
from pathlib import Path
from typing import Any

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from matplotlib import animation  # noqa: E402
from matplotlib.figure import Figure  # noqa: E402
from matplotlib.lines import Line2D  # noqa: E402

from janus_motus.nn_shadow import load_columns  # noqa: E402

NN_BLUE = "#257de0"
PID_ORANGE = "#f47230"
REF_GREY = "#8c8c8c"
TEXT = "#191919"
TEXT_2 = "#666666"
GRID = "#e6e6e6"
COLOURS = {"nn": NN_BLUE, "servo": PID_ORANGE}
LABELS = {"nn": "NN (v13t-stage46)", "servo": "SERVO_PID (reference gains)"}
RATE = 10_000.0
NM_PER_COUNT = 0.256
HOLD = 2000  # the suite's 0.2 s hold before the path (samples)


def style() -> None:
    plt.rcParams.update(
        {
            "figure.facecolor": "white",
            "axes.facecolor": "white",
            "axes.edgecolor": GRID,
            "axes.labelcolor": TEXT_2,
            "axes.titlecolor": TEXT,
            "axes.titlesize": 10,
            "axes.titleweight": "bold",
            "axes.labelsize": 9,
            "axes.grid": True,
            "grid.color": GRID,
            "grid.linewidth": 0.6,
            "xtick.color": TEXT_2,
            "ytick.color": TEXT_2,
            "xtick.labelsize": 8,
            "ytick.labelsize": 8,
            "axes.spines.top": False,
            "axes.spines.right": False,
            "legend.fontsize": 8,
            "legend.frameon": False,
            "font.family": "DejaVu Sans",
            "lines.linewidth": 1.4,
        }
    )


@dataclass
class Run:
    item: str
    case: str
    controller: str
    repeat: int
    record: Path
    tripped: str | None
    scores: dict[str, float]

    @property
    def result(self) -> dict[str, Any]:
        return json.loads((self.record / "result.json").read_text())

    def trace(self, axes: tuple[str, ...] = ("x",)) -> tuple[np.ndarray, np.ndarray]:
        """
        (reference, position) [N, len(axes)] in µm from the measured rest, one
        row per capture sample. No shift: capture sample s already holds the
        reference and the position the loop ticked on together.
        """

        r = self.result
        names = list(r["axes"])
        idx = [names.index(a) for a in axes]
        encoders = [f"INENC{i + 1}.VAL" for i in idx]
        pgens = [f"PGEN{i + 1}.OUT" for i in idx]
        h5 = self.record / "nn_run.h5"
        pos = load_columns(h5, encoders).astype(np.float64)
        ref = load_columns(h5, pgens).astype(np.float64) * float(r["counts_per_unit"])
        rest = np.asarray([r["rest_counts"][i] for i in idx], np.float64)
        um = NM_PER_COUNT / 1000.0
        return (ref - rest) * um, (pos - rest) * um

    def scored(self) -> slice:
        """
        The capture samples of the scored path: the run's recorded table rows
        a..b are samples a + 1 .. b + 1; a suite case without the
        record, its 1 s after the 0.2 s hold.
        """

        rows = self.result.get("scored")
        if rows is None:
            return slice(HOLD + 1, HOLD + 10_001)
        spans = rows if isinstance(rows[0], list) else [rows]
        # From the first scored sample to the last (a whole-path view).
        return slice(int(spans[0][0]) + 1, int(spans[-1][1]) + 1)

    def moved_axes(self) -> tuple[str, ...]:
        r = self.result
        names = tuple(r["axes"])
        ref, _ = self.trace(names)
        sl = self.scored()
        return tuple(a for i, a in enumerate(names) if np.ptp(ref[sl, i]) > 1e-3)

    def output(self, axis_index: int = 0) -> np.ndarray:
        r = self.result
        field = f"NN1.OUT{axis_index}" if r["kind"] == "nn" else "SERVO_PID1.OUTPUT"
        return load_columns(self.record / "nn_run.h5", [field])[:, 0].astype(np.float64)


def load_runs(session: Path) -> list[Run]:
    raw = json.loads((session / "session.json").read_text())
    return [
        Run(
            r["item"],
            r["case"],
            r["controller"],
            int(r["repeat"]),
            Path(r["record"]),
            r["tripped"],
            r["scores"],
        )
        for r in raw["runs"]
    ]


def pick(
    runs: list[Run], item: str, case: str, controller: str, repeat: int = 0
) -> Run:
    for r in runs:
        if (r.item, r.case, r.controller, r.repeat) == (item, case, controller, repeat):
            return r
    raise KeyError(f"no run {item}/{case}/{controller}/rep {repeat + 1}")


def save(fig: Figure, out: Path, name: str) -> list[Path]:
    out.mkdir(parents=True, exist_ok=True)
    paths = [out / f"{name}.png", out / f"{name}.svg"]
    fig.savefig(paths[0], dpi=160, bbox_inches="tight")
    fig.savefig(paths[1], bbox_inches="tight")
    plt.close(fig)
    return paths


def main_line(ref: np.ndarray, pos: np.ndarray) -> tuple[float, float, float]:
    """
    The reference's strongest frequency line (Hz), the stage/reference
    amplitude ratio at it, and the reference's peak-to-peak (µm).
    """

    r = ref - ref.mean()
    p = pos - pos.mean()
    f = np.fft.rfftfreq(len(r), 1.0 / RATE)
    big_r, big_p = np.fft.rfft(r), np.fft.rfft(p)
    k = int(np.argmax(np.abs(big_r[1:]))) + 1
    return float(f[k]), float(np.abs(big_p[k]) / np.abs(big_r[k])), float(np.ptp(r))


def fig_resonance(runs: list[Run], out: Path, case: str = "spiral_07") -> list[Path]:
    """
    One path (x) under each controller, true scale; and the stage/reference
    gain at each suite case's main line against its frequency.
    """

    fig = plt.figure(figsize=(9.0, 6.4))
    grid = fig.add_gridspec(
        2, 2, height_ratios=(1, 1.15), hspace=0.42, wspace=0.12, top=0.86
    )
    t = (np.arange(10_000)) / RATE
    tops = [fig.add_subplot(grid[0, 0])]
    tops.append(fig.add_subplot(grid[0, 1], sharey=tops[0]))
    for ax, ctrl in zip(tops, ("nn", "servo"), strict=True):
        run = pick(runs, "suite_x", case, ctrl)
        ref, pos = run.trace()
        sl = slice(HOLD + 1, HOLD + 10_001)
        ax.plot(t, ref[sl, 0], color=REF_GREY, lw=2.2, label="reference")
        ax.plot(t, pos[sl, 0], color=COLOURS[ctrl], lw=1.1, label=f"stage, {ctrl}")
        rms = run.scores["x rms_error_nm"]
        ax.set_title(f"{LABELS[ctrl]}: RMS error {rms:,.0f} nm", loc="left")
        ax.set_xlabel("time (s)")
    tops[0].text(0.5, -9, "stage and reference overlap", ha="center",
                 color=TEXT_2, fontsize=8)  # fmt: skip
    handles = [
        Line2D([], [], color=REF_GREY, lw=2.2, label="reference"),
        Line2D([], [], color=NN_BLUE, lw=1.4, label="stage under the NN"),
        Line2D([], [], color=PID_ORANGE, lw=1.4, label="stage under the PID"),
    ]
    fig.legend(handles=handles, loc="upper left", bbox_to_anchor=(0.06, 0.955),
               ncols=3)  # fmt: skip
    tops[0].set_ylabel(f"{case}, x (µm from rest)")
    plt.setp(tops[1].get_yticklabels(), visible=False)

    ax = fig.add_subplot(grid[1, :])
    peak: tuple[float, float] | None = None  # the PID's largest gain, at f
    for ctrl in ("nn", "servo"):
        fs, gains = [], []
        for run in runs:
            if run.item != "suite_x" or run.controller != ctrl or run.tripped:
                continue
            if run.repeat != 0:
                continue
            ref, pos = run.trace()
            sl = slice(HOLD + 1, HOLD + 10_001)
            f, g, pp = main_line(ref[sl, 0], pos[sl, 0])
            if pp >= 0.2 and f >= 1.0:  # above the noise floor's reach
                fs.append(f)
                gains.append(g)
        ax.scatter(fs, gains, s=34, color=COLOURS[ctrl], edgecolor="white",
                   linewidth=1.2, label=LABELS[ctrl], zorder=3)  # fmt: skip
        if ctrl == "servo" and gains:
            i = int(np.argmax(gains))
            peak = (gains[i], fs[i])
    ax.axhline(1.0, color=REF_GREY, lw=1.2, ls="--", zorder=1)
    ax.text(1.05, 1.08, "perfect tracking (gain 1)", color=TEXT_2, fontsize=8)
    if peak is not None and peak[0] > 1.0:
        ax.annotate(
            f"PID's largest: {peak[0]:.1f}× at {peak[1]:.0f} Hz",
            (peak[1], peak[0]), xytext=(8, 0), textcoords="offset points",
            color=TEXT, fontsize=8, va="center",
        )  # fmt: skip
    ax.set_xscale("log")
    ax.set_yscale("log")
    from matplotlib.ticker import FixedLocator, FuncFormatter, NullFormatter

    plain = FuncFormatter(lambda v, _: f"{v:g}")
    ax.xaxis.set_major_locator(FixedLocator([1, 2, 5, 10, 20, 50, 100, 200]))
    ax.yaxis.set_major_locator(FixedLocator([0.5, 1, 2, 5, 10, 20]))
    for axis in (ax.xaxis, ax.yaxis):
        axis.set_major_formatter(plain)
        axis.set_minor_formatter(NullFormatter())
    ax.set_xlabel("the path's main frequency (Hz)")
    ax.set_ylabel("stage / reference amplitude")
    ax.set_title(
        "Workspace suite, x component: tracking gain at each path's main line",
        loc="left",
    )
    ax.legend(loc="upper left")
    fig.suptitle(
        "Tracking gain at each path's main frequency: the NN against the PID",
        x=0.06, y=1.0, ha="left", fontsize=12, fontweight="bold", color=TEXT,
    )  # fmt: skip
    return save(fig, out, f"pid_resonance_{case}")


def fig_drive(runs: list[Run], out: Path, repeat: int = 2) -> list[Path]:
    """
    drive.json: the reference, and each controller's error over the run,
    the plateau window shaded.
    """

    fig, (top, bot) = plt.subplots(
        2, 1, figsize=(9.0, 5.2), sharex=True, height_ratios=(1, 1.6)
    )
    nn = pick(runs, "drive", "drive", "nn", repeat)
    ref, _ = nn.trace()
    t = np.arange(len(ref)) / RATE
    top.plot(t, ref[:, 0], color=REF_GREY, lw=1.8)
    top.set_ylabel("reference x (µm)")
    speed = float(np.abs(np.diff(ref[:, 0])).max()) * RATE
    top.set_title(
        f"drive: {float(np.ptp(ref[:, 0])):,.0f} µm move, {speed:,.0f} µm/s peak",
        loc="left",
    )
    for ctrl in ("servo", "nn"):
        run = pick(runs, "drive", "drive", ctrl, repeat)
        r, p = run.trace()
        e = (r[:, 0] - p[:, 0]) * 1000.0
        tt = np.arange(len(e)) / RATE
        bot.plot(tt, e, color=COLOURS[ctrl], lw=1.0, label=LABELS[ctrl])
    for ax in (top, bot):
        ax.axvspan(4, 10, color=GRID, alpha=0.5, lw=0)
    bot.text(7, bot.get_ylim()[1] * 0.85, "plateau window", ha="center",
             color=TEXT_2, fontsize=8)  # fmt: skip
    bot.set_ylabel("following error x (nm)")
    bot.set_xlabel("time (s)")
    bot.legend(loc="upper right")
    key = "drive lead moving +"
    leads = {
        c: abs(pick(runs, "drive", "drive", c, repeat).scores.get(key, np.nan))
        for c in ("servo", "nn")
    }
    count = len({r.repeat for r in runs if r.item == "drive"})
    bot.set_title(
        f"Error, repeat {repeat + 1} of {count}: mean lead while moving, "
        f"PID {leads['servo']:.0f} nm, NN {leads['nn']:.0f} nm",
        loc="left",
    )
    return save(fig, out, "drive_error")


def fig_burst(runs: list[Run], out: Path, bad: int = 0, good: int = 2) -> list[Path]:
    """
    The NN on drive.json's ramp: a repeat that rang up its ~225 Hz mode,
    against one that did not.
    """

    fig, axes = plt.subplots(2, 1, figsize=(9.0, 4.8), sharex=True, sharey=True)
    for ax, rep in zip(axes, (bad, good), strict=True):
        run = pick(runs, "drive", "drive", "nn", rep)
        r, p = run.trace()
        e = (r[:, 0] - p[:, 0]) * 1000.0
        sl = slice(24_000, 36_000)
        t = np.arange(len(e))[sl] / RATE
        ax.plot(t, e[sl], color=NN_BLUE, lw=0.8)
        worst = np.abs(e[sl]).max()
        ax.set_title(
            f"NN, repeat {rep + 1}: worst {worst:,.0f} nm in this span", loc="left"
        )
        ax.set_ylabel("error x (nm)")
    axes[-1].set_xlabel("time (s), on the outbound ramp")
    fig.suptitle(
        f"The NN on the drive ramp: repeat {bad + 1} against repeat {good + 1}",
        x=0.06, ha="left", fontsize=12, fontweight="bold", color=TEXT,
    )  # fmt: skip
    return save(fig, out, "nn_drive_ramp")


SWEEP_ITEMS = (
    ("floor_start", "hold (30 s, n = 1)", "x {}_error_nm"),
    ("moves_10", "±10 µm moves", "x {}_error_nm"),
    ("moves_50", "±50 µm moves", "x {}_error_nm"),
    ("trapezoid_a", "trapezoid A", "x {}_error_nm"),
    ("drive", "drive window", "drive window |e| {}"),
    ("drive", "drive, whole run", "x {}_error_nm"),
)


def fig_sweep(runs: list[Run], out: Path) -> list[Path]:
    """
    The |error| percentile sweep per item: p50, p95, p99, worst; the mean
    over repeats with its spread, log scale.
    """

    keys = (("p50", "p50"), ("p95", "p95"), ("p99", "p99"), ("worst", "max"))
    fig, axes = plt.subplots(1, 4, figsize=(11.0, 3.8), sharey=True)
    x = np.arange(len(SWEEP_ITEMS))
    for ax, (title, short) in zip(axes, keys, strict=True):
        for j, ctrl in enumerate(("nn", "servo")):
            means, spreads = [], []
            for item, _, pattern in SWEEP_ITEMS:
                key = pattern.format(short if pattern.startswith("x") else title)
                vals = [
                    r.scores[key]
                    for r in runs
                    if (
                        r.item == item
                        or (item == "floor_start" and r.item == "floor start")
                    )
                    and r.controller == ctrl
                    and not r.tripped
                    and key in r.scores
                ]
                means.append(np.mean(vals) if vals else np.nan)
                spreads.append(np.std(vals, ddof=1) if len(vals) > 1 else 0.0)
            ax.errorbar(
                x + (j - 0.5) * 0.28, means, yerr=spreads, fmt="o", ms=6,
                color=COLOURS[ctrl], ecolor=COLOURS[ctrl], elinewidth=1,
                markeredgecolor="white", label=LABELS[ctrl],
            )  # fmt: skip
        ax.set_title(title, loc="left")
        ax.set_yscale("log")
        ax.set_xticks(
            x, [label for _, label, _ in SWEEP_ITEMS], rotation=40, ha="right"
        )
    from matplotlib.ticker import FixedLocator, FuncFormatter, NullFormatter

    axes[0].yaxis.set_major_locator(FixedLocator([1, 3, 10, 30, 100, 300, 1000]))
    axes[0].yaxis.set_major_formatter(FuncFormatter(lambda v, _: f"{v:g}"))
    axes[0].yaxis.set_minor_formatter(NullFormatter())
    axes[0].set_ylim(2, 600)
    axes[0].set_ylabel("|following error| x (nm)")
    axes[0].legend(loc="upper left")
    count = len({r.repeat for r in runs if r.item == "drive"})
    fig.suptitle(
        f"The percentile sweep, x: mean over {count} interleaved repeats "
        "(bars: spread)",
        x=0.06, y=1.04, ha="left", fontsize=12, fontweight="bold", color=TEXT,
    )  # fmt: skip
    return save(fig, out, "percentile_sweep")


def nice(v: float) -> float:
    """The 1-2-5 step at or below v."""

    exp = np.floor(np.log10(max(v, 1e-12)))
    for m in (5, 2, 1):
        if m * 10**exp <= v:
            return float(m * 10**exp)
    return float(10**exp)


def gif_side_by_side(
    runs: list[Run],
    out: Path,
    case: str = "spiral_07",
    frames: int = 150,
    fps: int = 15,
) -> Path:
    """
    NN and PID on one x-only path, as time series drawing on, side by side
    on the same scale; slowed (labelled).
    """

    traces = {}
    for ctrl in ("nn", "servo"):
        ref, pos = pick(runs, "suite_x", case, ctrl).trace()
        sl = slice(HOLD + 1, HOLD + 10_001)
        traces[ctrl] = (ref[sl, 0], pos[sl, 0])
    n = len(traces["nn"][0])
    t = np.arange(n) / RATE
    seconds = frames / fps
    slow = seconds / (n / RATE)
    lim = max(np.abs(v).max() for pair in traces.values() for v in pair) * 1.1

    fig, axes = plt.subplots(1, 2, figsize=(7.6, 3.4), sharey=True)
    lines = {}
    for ax, ctrl in zip(axes, ("nn", "servo"), strict=True):
        ax.set_xlim(0, t[-1])
        ax.set_ylim(-lim, lim)
        ax.set_title(LABELS[ctrl], loc="left")
        ax.set_xlabel("time (s)")
        (r_line,) = ax.plot([], [], color=REF_GREY, lw=2.2, label="reference")
        (p_line,) = ax.plot([], [], color=COLOURS[ctrl], lw=1.2, label="stage")
        (dot,) = ax.plot([], [], "o", color=COLOURS[ctrl], ms=7, mec="white")
        lines[ctrl] = (r_line, p_line, dot)
    axes[0].set_ylabel(f"{case}, x (µm from rest)")
    fig.text(
        0.01, 0.01,
        f"grey: reference · colour: the stage · {slow:.0f}× slow motion · x axis · "
        "same scale both panels",
        color=TEXT_2, fontsize=8,
    )  # fmt: skip
    fig.tight_layout(rect=(0, 0.04, 1, 1))

    def draw(i: int):  # type: ignore[no-untyped-def]
        k = max(2, int((i + 1) / frames * n))
        artists = []
        for ctrl, (r_line, p_line, dot) in lines.items():
            ref, pos = traces[ctrl]
            r_line.set_data(t[:k], ref[:k])
            p_line.set_data(t[:k], pos[:k])
            dot.set_data([t[k - 1]], [pos[k - 1]])
            artists += [r_line, p_line, dot]
        return artists

    anim = animation.FuncAnimation(fig, draw, frames=frames, blit=True)
    path = out / f"nn_vs_pid_{case}.gif"
    out.mkdir(parents=True, exist_ok=True)
    anim.save(path, writer=animation.PillowWriter(fps=fps), dpi=100)
    plt.close(fig)
    return path


def playback(seconds: float, frames: int, fps: int) -> str:
    """How fast the animation runs against the stage: speed-up or slow motion."""

    ratio = seconds / (frames / fps)
    if 0.95 <= ratio <= 1.05:
        return "real time"
    if ratio > 1:
        return f"{ratio:.1f}× speed"
    slow = 1 / ratio
    return f"{slow:.1f}× slow motion" if slow < 3 else f"{slow:.0f}× slow motion"


def gif_path(run: Run, out: Path, name: str, frames: int = 150, fps: int = 15) -> Path:
    """
    The NN on a path: the path at true scale (x-y for a planar one, an
    equal-scale cube for 3D), the stage drawn at its error magnified ×k
    (labelled), beside the error norm over time.
    """

    axes = run.moved_axes()
    planar = len(axes) == 2
    ref, pos = run.trace(("x", "y", "z") if not planar else axes)
    sl = run.scored()
    ref, pos = ref[sl], pos[sl]
    err = pos - ref
    span = float(np.ptp(ref, axis=0).max())
    norm_nm = np.sqrt((err**2).sum(axis=1)) * 1000.0
    k = nice(0.12 * span / max(float(np.abs(err).max()), 1e-9))
    shown = ref + k * err
    n = len(ref)
    t = np.arange(n) / RATE
    step = max(1, n // 20_000)  # drawn points, not data
    label = playback(n / RATE, frames, fps)
    what = "error norm" if planar else "3D error"

    fig = plt.figure(figsize=(8.4, 3.9))
    if planar:
        ax_p = fig.add_subplot(1, 2, 1)
        ax_p.plot(ref[::step, 0], ref[::step, 1], color=REF_GREY, lw=0.8, alpha=0.8)
        (trail,) = ax_p.plot([], [], color=NN_BLUE, lw=1.3)
        (mark,) = ax_p.plot([], [], "o", color=NN_BLUE, ms=6, mec="white")
        ax_p.set_aspect("equal")
        ax_p.set_xlabel(f"{axes[0]} (µm from rest)")
        ax_p.set_ylabel(f"{axes[1]} (µm from rest)")
    else:
        ax_p = fig.add_subplot(1, 2, 1, projection="3d")
        ax_p.plot(ref[::step, 0], ref[::step, 1], ref[::step, 2], color=REF_GREY,
                  lw=0.8, alpha=0.8)  # fmt: skip
        (trail,) = ax_p.plot([], [], [], color=NN_BLUE, lw=1.3)
        (mark,) = ax_p.plot([], [], [], "o", color=NN_BLUE, ms=6, mec="white")
        # One scale on every axis: a cube around the path, so a magnified
        # error on one axis looks as large as it is on any other.
        centre = (ref.max(axis=0) + ref.min(axis=0)) / 2.0
        half = 0.55 * span
        ax_p.set_xlim(centre[0] - half, centre[0] + half)
        ax_p.set_ylim(centre[1] - half, centre[1] + half)
        ax_p.set_zlim(centre[2] - half, centre[2] + half)
        ax_p.set_box_aspect((1, 1, 1))
        ax_p.set_xlabel("x (µm)", fontsize=8)
        ax_p.set_ylabel("y (µm)", fontsize=8)
        ax_p.set_zlabel("z (µm)", fontsize=8)
        ax_p.tick_params(labelsize=7)
    ax_p.set_title(f"{name}: path grey, stage blue, error ×{k:g}", fontsize=9)
    ax = fig.add_subplot(1, 2, 2)
    ax.set_xlim(0, t[-1])
    ax.set_ylim(0, norm_nm.max() * 1.1)
    ax.set_xlabel("time (s)")
    ax.set_ylabel(f"{what} (nm)")
    rms = float(np.sqrt(np.mean(norm_nm**2)))
    ax.set_title(f"NN {what} over the path (RMS {rms:,.0f} nm)", loc="left")
    (eline,) = ax.plot([], [], color=NN_BLUE, lw=0.8)
    fig.text(
        0.01, 0.01,
        f"{label} · true-scale path ({span:,.0f} µm) · stage error magnified ×{k:g}",
        color=TEXT_2, fontsize=8,
    )  # fmt: skip
    fig.tight_layout(rect=(0, 0.04, 1, 1))
    tail = max(50, n // 8)

    def draw(i: int):  # type: ignore[no-untyped-def]
        j = max(2, int((i + 1) / frames * n))
        a = max(0, j - tail)
        if planar:
            trail.set_data(shown[a:j:step, 0], shown[a:j:step, 1])
            mark.set_data([shown[j - 1, 0]], [shown[j - 1, 1]])
        else:
            trail.set_data_3d(
                shown[a:j:step, 0], shown[a:j:step, 1], shown[a:j:step, 2]
            )
            mark.set_data_3d([shown[j - 1, 0]], [shown[j - 1, 1]], [shown[j - 1, 2]])
        eline.set_data(t[:j:step], norm_nm[:j:step])
        return [trail, mark, eline]

    anim = animation.FuncAnimation(fig, draw, frames=frames, blit=False)
    path = out / f"nn_{'xy' if planar else '3d'}_{name}.gif"
    out.mkdir(parents=True, exist_ok=True)
    anim.save(path, writer=animation.PillowWriter(fps=fps), dpi=100)
    plt.close(fig)
    return path


def gif_3d(
    runs: list[Run], out: Path, case: str, frames: int = 150, fps: int = 15
) -> Path:
    """The NN on a 3D workspace-suite path (gif_path)."""

    return gif_path(pick(runs, "suite_3d", case, "nn"), out, case, frames, fps)


def fig_x_compare(runs: list[Run], out: Path, item: str, repeat: int = 0) -> list[Path]:
    """
    An x-only path under both controllers: the reference (its envelope),
    and each controller's error, on one scale.
    """

    fig, (top, bot) = plt.subplots(
        2, 1, figsize=(9.0, 5.0), sharex=True, height_ratios=(1, 1.3)
    )
    nn = pick(runs, item, item, "nn", repeat)
    sl = nn.scored()
    ref, _ = nn.trace()
    t = np.arange(sl.stop - sl.start) / RATE
    top.plot(t, ref[sl, 0], color=REF_GREY, lw=1.0)
    top.set_ylabel("reference x (µm)")
    top.set_title(f"{item}: the reference on x", loc="left")
    for ctrl in ("servo", "nn"):
        run = pick(runs, item, item, ctrl, repeat)
        r, p = run.trace()
        s = run.scored()
        e = (r[s, 0] - p[s, 0]) * 1000.0
        rms = float(np.sqrt(np.mean(e**2)))
        bot.plot(np.arange(len(e)) / RATE, e, color=COLOURS[ctrl], lw=0.8,
                 label=f"{LABELS[ctrl]}: RMS {rms:,.0f} nm")  # fmt: skip
    bot.set_ylabel("following error x (nm)")
    bot.set_xlabel("time on the path (s)")
    bot.legend(loc="upper right")
    bot.set_title(f"Error, repeat {repeat + 1}", loc="left")
    return save(fig, out, f"x_compare_{item}")


COMPARE_ITEMS = ("drive", "trapezoid_a", "moves_10", "moves_50", "suite_x", "suite_3d")


def make_all(session: Path, gifs: bool = True) -> list[Path]:
    """
    Every figure the session's items support: the comparison set where its
    items are there (session_compare), and for each other item, NN vs PID on
    x where both ran it, and the NN's path GIF where it moved several axes.
    """

    style()
    nn = json.loads((session / "session.json").read_text()).get("nn_controller")
    LABELS["nn"] = f"NN ({nn or 'v13t-stage46'})"  # sessions before the field: v13t
    runs = load_runs(session)
    out = session / "figures"
    items = {r.item for r in runs}
    written: list[Path] = []
    if "suite_x" in items:
        written += fig_resonance(runs, out)
    if "drive" in items:
        written += fig_drive(runs, out)
        written += fig_burst(runs, out)
        written += fig_sweep(runs, out)
    if gifs and "suite_x" in items:
        written.append(gif_side_by_side(runs, out))
    if gifs and "suite_3d" in items:
        for case in ("spiral_04", "helix_01", "arc_01"):
            written.append(gif_3d(runs, out, case))
    for item in sorted(items - set(COMPARE_ITEMS)):
        if item.startswith("floor"):
            continue
        ctrls = {r.controller for r in runs if r.item == item and not r.tripped}
        nn = next(
            (
                r
                for r in runs
                if r.item == item and r.controller == "nn" and not r.tripped
            ),
            None,
        )
        if nn is None:
            continue
        if ctrls == {"nn", "servo"}:
            written += fig_x_compare(runs, out, item)
        elif gifs and len(nn.moved_axes()) >= 2:
            written.append(gif_path(nn, out, item))
    return written
