"""
The controller evaluation suite's workspace references, live.

nn/tools/draw_suite.py draws them with nn-motion-control's own generator
(the v13t training spec, the suite's seeds, anchored at rest) into
nn/controllers/<name>/references/suite_rest.npz: per family, [rows, steps, 3]
nm from rest at the NN's rate. Each chosen row is played as one guarded
closed-loop run (nn_run): a hold at rest, the path at its true rate, a
smooth return to rest, a hold.

Each row is drawn past the suite's 1 s case (draw_suite.py: case_seconds
then tail_seconds). The case is played as drawn; the tail is multiplied by
a minimum-jerk window from 1 to 0, so the path fades into rest. With the
path starting at rest, the fade keeps every point between the path and rest
(inside its own span), is C2, and adds at most |w'|.|p| to its speed.

Cases are filtered by the config's caps (peak displacement, speed); the
rest are listed as skipped. The suite stops at the first trip. Each case is
scored over its path alone, the 3D error norm: RMS, 95th percentile, max.
"""

from __future__ import annotations

import dataclasses
import json
from collections.abc import Callable, Sequence
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

import numpy as np

from janus_motus.ck3m import Ck3mSpec
from janus_motus.closed_run import path_score
from janus_motus.config import new_run_dir
from janus_motus.loops import NnLoop
from janus_motus.nn_run import NnRunConfig, NnRunResult, run_nn
from janus_motus.nn_shadow import CONTROLLERS
from janus_motus.panda import Connection
from janus_motus.rig import RigSpec

HOLD_S = 0.2


@dataclass(frozen=True)
class Case:
    family: str
    row: int
    path_um: np.ndarray  # [H, 3] from rest: the case
    tail_um: np.ndarray  # [T, 3]: the drawn path past it, to fade out

    @property
    def name(self) -> str:
        return f"{self.family}_{self.row:02d}"

    @property
    def peak_um(self) -> float:
        return float(np.abs(self.path_um).max())

    def peak_speed_um_s(self, rate_hz: float) -> float:
        return float(np.abs(np.diff(self.path_um, axis=0)).max() * rate_hz)


@dataclass(frozen=True)
class NnSuiteConfig:
    name: str
    rig: RigSpec
    controller: str
    out_dir: Path
    ck3m: Ck3mSpec | None = None
    references: str = "suite_rest.npz"
    families: tuple[str, ...] = ()  # () = all
    rows: tuple[int, ...] = (0, 1, 2, 3)
    # Skip cases past these (None: no cap).
    max_peak_um: float | None = None
    max_speed_um_s: float | None = None
    # The watchdog, per case: error and output limits; the window is the
    # case's own span plus the margin.
    max_error_um: float = 20.0
    max_output: float = 2100.0
    window_margin_um: float = 50.0
    rate_hz: float = 10_000.0
    block: str = "NN1"
    stop_on_trip: bool = True

    @classmethod
    def from_json(cls, path: str | Path) -> NnSuiteConfig:
        path = Path(path)
        raw: dict[str, Any] = json.loads(path.read_text())

        def rel(p: str) -> Path:
            q = Path(p)
            return q if q.is_absolute() else path.parent / q

        unknown = sorted(set(raw) - set(cls.__dataclass_fields__))
        if unknown:
            raise ValueError(f"{path}: unknown fields {unknown}")
        kwargs: dict[str, Any] = {}
        for key, value in raw.items():
            if key in ("rig", "out_dir", "ck3m"):
                continue
            kwargs[key] = tuple(value) if isinstance(value, list) else value  # pyright: ignore[reportUnknownArgumentType]
        return cls(
            rig=RigSpec.from_toml(rel(raw["rig"])),
            out_dir=rel(raw.get("out_dir", "runs")),
            ck3m=Ck3mSpec.from_toml(rel(raw["ck3m"])) if "ck3m" in raw else None,
            **kwargs,
        )

    @property
    def references_path(self) -> Path:
        return CONTROLLERS / self.controller / "references" / self.references


@dataclass
class Suite:
    meta: dict[str, Any]
    cases: list[Case]
    skipped: list[tuple[Case, str]] = field(default_factory=lambda: [])


def load_suite(cfg: NnSuiteConfig) -> Suite:
    path = cfg.references_path
    if not path.exists():
        raise FileNotFoundError(f"{path}: draw it with nn/tools/draw_suite.py")
    data = np.load(path)
    meta: dict[str, Any] = json.loads(str(data["meta"]))
    if float(meta["rate_hz"]) != cfg.rate_hz:
        raise ValueError(
            f"{path} is drawn at {meta['rate_hz']} Hz, the NN ticks at {cfg.rate_hz:g}"
        )
    families = list(cfg.families) or list(meta["families"])
    case_steps = round(float(meta.get("case_seconds", 1.0)) * cfg.rate_hz)
    suite = Suite(meta, [])
    for family in families:
        if family not in meta["families"]:
            raise ValueError(
                f"No family {family!r} in {path} ({', '.join(meta['families'])})"
            )
        paths = data[family]
        for row in cfg.rows:
            if not 0 <= row < len(paths):
                raise ValueError(f"{family} has rows 0-{len(paths) - 1}, not {row}")
            drawn = paths[row].astype(np.float64) / 1000.0
            case = Case(family, row, drawn[:case_steps], drawn[case_steps:])
            why: list[str] = []
            if cfg.max_peak_um is not None and case.peak_um > cfg.max_peak_um:
                why.append(f"peak {case.peak_um:,.1f} um > {cfg.max_peak_um:g}")
            speed = case.peak_speed_um_s(cfg.rate_hz)
            if cfg.max_speed_um_s is not None and speed > cfg.max_speed_um_s:
                why.append(f"speed {speed:,.0f} um/s > {cfg.max_speed_um_s:g}")
            if why:
                suite.skipped.append((case, "; ".join(why)))
            else:
                suite.cases.append(case)
    return suite


def fade_out(tail: np.ndarray) -> np.ndarray:
    """
    'tail' [T, A] times a minimum-jerk window from 1 (its first sample's
    predecessor) to 0 (its last): C2 into rest.
    """

    n = len(tail)
    if n == 0:
        return tail
    s = np.arange(1, n + 1) / n
    window = 1.0 - s**3 * (10.0 - 15.0 * s + 6.0 * s * s)
    return tail * window[:, None]


def reference(case: Case, rate_hz: float) -> tuple[np.ndarray, slice]:
    """
    The whole reference [N, 3] um (hold, case, faded tail, hold) and the
    slice of it that is the case.
    """

    if len(case.tail_um) == 0:
        raise ValueError(
            f"{case.name} has no tail to fade to rest: redraw the references "
            "with nn/tools/draw_suite.py (tail_seconds)"
        )
    hold = np.zeros((round(HOLD_S * rate_hz), case.path_um.shape[1]))
    ref = np.vstack([hold, case.path_um, fade_out(case.tail_um), hold])
    return ref, slice(len(hold), len(hold) + len(case.path_um))


@dataclass
class CaseResult:
    case: Case
    record: Path | None
    tripped: str | None
    rms_nm: float = float("nan")
    p50_nm: float = float("nan")
    p95_nm: float = float("nan")
    p99_nm: float = float("nan")
    max_nm: float = float("nan")
    max_output: float = float("nan")

    def row(self, rate_hz: float) -> str:
        c = self.case
        trip = self.tripped or ""
        return (
            f"| {c.name} | {c.peak_um:,.2f} | {c.peak_speed_um_s(rate_hz):,.0f} | "
            f"{self.rms_nm:,.1f} | {self.p50_nm:,.1f} | {self.p95_nm:,.1f} | "
            f"{self.p99_nm:,.1f} | {self.max_nm:,.1f} | "
            f"{self.max_output:,.0f} | {trip} |"
        )


TABLE_HEAD = [
    "| case | peak um | peak speed um/s | RMS nm | p50 nm | p95 nm | p99 nm "
    "| worst nm | max output | trip |",
    "|---|---:|---:|---:|---:|---:|---:|---:|---:|---|",
]


def score(h5: Path, cfg: NnSuiteConfig, path_slice: slice) -> dict[str, float]:
    """
    The 3D error norm over the path (closed_run.path_score).
    """

    loop = NnLoop(cfg.rig, 3, cfg.block)
    return path_score(h5, cfg.rig, loop, loop.counts_per_unit, path_slice)


async def run_suite(
    panda: Connection,
    cfg: NnSuiteConfig,
    suite: Suite,
    echo: Callable[[str], None] = print,
    kill: Callable[[str], Any] | None = None,
) -> tuple[Path, list[CaseResult]]:
    """
    Every case in turn, each its own guarded run; stops at the first trip
    (stop_on_trip). Writes summary.md and summary.json.
    """

    record = new_run_dir(cfg.out_dir / cfg.name)
    results: list[CaseResult] = []
    for n, case in enumerate(suite.cases, 1):
        ref, path_slice = reference(case, cfg.rate_hz)
        echo(
            f"[{n}/{len(suite.cases)}] {case.name}: peak {case.peak_um:,.2f} um, "
            f"{case.peak_speed_um_s(cfg.rate_hz):,.0f} um/s, "
            f"{len(ref) / cfg.rate_hz:.2f} s"
        )
        run_cfg = NnRunConfig(
            name=case.name,
            rig=cfg.rig,
            controller=cfg.controller,
            out_dir=record,
            ck3m=cfg.ck3m,
            block=cfg.block,
            rate_hz=cfg.rate_hz,
            reference_um=ref,
            max_error_um=cfg.max_error_um,
            max_output=cfg.max_output,
            window_margin_um=cfg.window_margin_um,
        )
        result: NnRunResult = await run_nn(
            panda, run_cfg, echo=lambda _: None, kill=kill
        )
        cr = CaseResult(case, result.record, result.watch.trip)
        h5 = result.record / "nn_run.h5"
        if h5.exists():
            sc = score(h5, cfg, path_slice)
            cr.rms_nm, cr.p50_nm, cr.p95_nm = sc["rms_nm"], sc["p50_nm"], sc["p95_nm"]
            cr.p99_nm, cr.max_nm, cr.max_output = (
                sc["p99_nm"],
                sc["max_nm"],
                sc["max_output"],
            )
        results.append(cr)
        echo(
            f"    RMS {cr.rms_nm:,.1f} nm, p50 {cr.p50_nm:,.1f}, p95 "
            f"{cr.p95_nm:,.1f}, p99 {cr.p99_nm:,.1f}, worst {cr.max_nm:,.1f} nm, "
            f"output to {cr.max_output:,.0f}"
            + (f"; TRIPPED: {cr.tripped}" if cr.tripped else "")
        )
        if cr.tripped and cfg.stop_on_trip:
            echo("Stopping the suite at the first trip (the CK3M motors were killed).")
            break
    write_summary(record, cfg, suite, results)
    return record, results


def summary_lines(
    cfg: NnSuiteConfig, suite: Suite, results: Sequence[CaseResult]
) -> list[str]:
    lines = [
        f"# NN {cfg.controller}: workspace suite ({cfg.name})",
        "",
        f"References: {cfg.references_path.name}, {suite.meta.get('note', '')}; seed "
        f"{suite.meta.get('seed')} + family index. Error: 3D norm over each path.",
        "",
        *TABLE_HEAD,
        *(r.row(cfg.rate_hz) for r in results),
    ]
    if suite.skipped:
        lines += ["", "Skipped (past this config's caps):"]
        lines += [f"- {c.name}: {why}" for c, why in suite.skipped]
    return lines


def write_summary(
    record: Path, cfg: NnSuiteConfig, suite: Suite, results: Sequence[CaseResult]
) -> None:
    (record / "summary.md").write_text(
        "\n".join(summary_lines(cfg, suite, results)) + "\n"
    )
    (record / "summary.json").write_text(
        json.dumps(
            {
                "controller": cfg.controller,
                "references": str(cfg.references_path),
                "meta": suite.meta,
                "config": {
                    f.name: getattr(cfg, f.name)
                    for f in dataclasses.fields(cfg)
                    if f.name not in ("rig", "ck3m", "out_dir")
                },
                "cases": [
                    {
                        "case": r.case.name,
                        "peak_um": r.case.peak_um,
                        "peak_speed_um_s": r.case.peak_speed_um_s(cfg.rate_hz),
                        "rms_nm": r.rms_nm,
                        "p50_nm": r.p50_nm,
                        "p95_nm": r.p95_nm,
                        "p99_nm": r.p99_nm,
                        "max_nm": r.max_nm,
                        "max_output": r.max_output,
                        "tripped": r.tripped,
                        "record": str(r.record) if r.record else None,
                    }
                    for r in results
                ],
                "skipped": [{"case": c.name, "why": why} for c, why in suite.skipped],
            },
            indent=2,
            default=str,
        )
    )
