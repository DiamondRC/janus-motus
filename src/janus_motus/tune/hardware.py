"""
`tune hw`: TuRBO on the stage, from a `tune sim` result.

Safety, in order:
- the search space is an envelope around the sim best (each gain within x/÷
  'envelope', default 1.5), and the trust region starts small (length 0.2,
  at most 0.4 of it): the stage only sees small steps from vetted gains;
- every candidate is first scored in simulation; one the sim says trips (a
  reference, or instability on any perturbed plant) never reaches the stage
  and is scored as the sim scored it;
- each reference runs through run_closed: the watchdog armed, the motors
  killed on a trip; after a trip the motors are re-armed (every arm check)
  and the trial ends; past 'max_trips' trips the tune stops;
- the rig's gains are written back to the PID and read back after every
  trial and however the tune ends (configure_pid), and checked against
  what the rig asks for.

The score is the sim objective's, from measured metrics (Evaluator.combine),
normalised to the rig gains' metrics. Before the search the rig gains run the
tracking references 'baseline_repeats' times and their mean measured metrics
replace the simulated ones (baseline.json): the sim has no disturbance, so its
noise-floor metrics (drive window std 2.6 nm against 24-29 nm on the stage)
would otherwise dominate the score. The tripping references keep the sim's
baseline: at the rig gains they trip, and the sim matches the stage up to the
trip (tune check-sim). The GP learns its observation noise. At the end the
best gain set is re-run 'incumbent_repeats' times and reported by its mean.

Writes <out_dir>/<plan name>_hw/<stamp>/: plan.json, baseline.json,
evaluations.jsonl (one line per trial, with every run's record path),
baseline/<n>/... and trials/<n>/... (the runs), summary.md, best.json,
gains.toml. `rescore` recomputes a run's scores against another baseline.
"""

from __future__ import annotations

import asyncio
import json
import time
from collections.abc import Awaitable, Callable
from dataclasses import dataclass, replace
from pathlib import Path
from typing import Any

import numpy as np

from janus_motus.closed_run import ClosedResult, run_closed
from janus_motus.config import new_run_dir
from janus_motus.loops import ServoLoop
from janus_motus.panda import Connection, configure_pid
from janus_motus.rig import RigSpec
from janus_motus.rig.core import PID_FIELD_FORMATS, field_resolution
from janus_motus.session import Rearm, score_run
from janus_motus.tune.objective import CaseScore, Evaluator, Score, TuneConfig
from janus_motus.tune.space import GainSpace, quantise

SETTLE_S = 0.3  # run_closed's settle before the table plays
REARM_AFTER_S = 2.0  # as session: let the stage settle before re-arming


@dataclass(frozen=True)
class HwSettings:
    budget: int = 100
    envelope: float = 1.5
    max_trips: int = 10
    incumbent_repeats: int = 2
    baseline_repeats: int = 3
    n_init: int = 4
    warm_radius: float = 0.1
    length: float = 0.2
    length_max: float = 0.4

    @classmethod
    def from_dict(cls, raw: dict[str, Any]) -> HwSettings:
        known = set(cls.__dataclass_fields__)
        unknown = sorted(set(raw) - known)
        if unknown:
            raise ValueError(f"hardware: unknown fields {unknown}")
        return cls(**raw)


class TooManyTripsError(RuntimeError):
    pass


def sim_best(run: Path) -> dict[str, float]:
    """The best gains of a `tune sim` run directory."""

    raw = json.loads((run / "best.json").read_text())
    return {k: float(v) for k, v in raw["gains"].items()}


def trial_rig(rig: RigSpec, gains: dict[str, float]) -> RigSpec:
    """
    The rig with a trial's full gain set (searched and fixed, as the sim
    vetted it): a gain the envelope holds at zero (off) runs at zero, not at
    the rig's value.
    """

    pid = rig.require_pid()
    return replace(rig, pid=replace(pid, gains={**pid.gains, **gains}))


def measured_case(
    ev: Evaluator,
    role: str,
    item: Any,
    case: Any,
    result: ClosedResult,
    scores: dict[str, float],
) -> CaseScore:
    """A run's metrics under the objective's names (session's score_run keys)."""

    ax = ev.cfg.axis
    m = {
        "rms": float(scores.get(f"{ax} rms_error_nm", np.nan)),
        "p99": float(scores.get(f"{ax} p99_error_nm", np.nan)),
        "max": float(scores.get(f"{ax} max_error_nm", np.nan)),
    }
    if item.kind == "drive":
        m["window_std"] = float(scores.get("drive window std", np.nan))
        m["run_rms"] = float(scores.get("drive run RMS", np.nan))
        leads = [abs(v) for k, v in scores.items() if k.startswith("drive lead moving")]
        m["lead"] = float(np.mean(leads)) if leads else 0.0
    tripped_at = None
    if result.tripped:
        length_s = len(case.motion_um) / ev.cfg.session.rate_hz
        t = (result.watch.tripped_at or 0.0) - SETTLE_S
        tripped_at = float(min(max(t / length_s, 0.0), 1.0))
        m["max"] = max(
            m["max"] if np.isfinite(m["max"]) else 0.0, ev.cfg.limit_nm(item)
        )
    for k, v in m.items():
        if not np.isfinite(v):
            m[k] = ev.baseline.get(f"{item.name}/{case.name}/{k}", 1.0) * 10.0
    return CaseScore(item.name, case.name, role, m, tripped_at)


async def restore(
    panda: Connection, rig: RigSpec, echo: Callable[[str], None]
) -> list[str]:
    """The rig's gains back on the PID, read back and checked. Problems."""

    pid = rig.require_pid()
    got = await configure_pid(panda, pid)
    problems: list[str] = []
    for name, want in pid.all_gains().items():
        try:
            have = float(got[name])
        except (KeyError, ValueError):
            problems.append(f"{name}: read back {got.get(name)!r}")
            continue
        # The board reads back its grid value (or, a fake, what was written):
        # either is within one step of the rig's.
        step = field_resolution(name) if name in PID_FIELD_FORMATS else 1e-9
        if abs(have - quantise(name, float(want))) > step:
            problems.append(f"{name}: {have} on the board, the rig has {want}")
    echo(
        "Rig gains restored and read back."
        if not problems
        else "RESTORING THE RIG GAINS FAILED: " + "; ".join(problems)
    )
    return problems


class HardwareTune:
    def __init__(
        self,
        cfg: TuneConfig,
        space: GainSpace,
        panda: Connection,
        root: Path,
        kill: Callable[[str], Any] | None,
        rearm: Rearm | None,
        echo: Callable[[str], None] = print,
        settings: HwSettings | None = None,
    ):
        self.cfg = cfg
        self.space = space
        self.panda = panda
        self.root = root
        self.kill = kill
        self.rearm = rearm
        self.echo = echo
        self.hw = settings or HwSettings.from_dict(cfg.hardware)
        self.ev = Evaluator(cfg)
        self.trips = 0
        self.n = 0
        self.log = root / "evaluations.jsonl"

    async def run_case(
        self, rig: RigSpec, role: str, item: Any, case: Any, where: Path
    ) -> CaseScore:
        session = replace(self.cfg.session, rig=rig)
        loop = ServoLoop(rig)
        axes = [a.name for a in rig.axes][:3]
        idx = [axes.index(a) for a in loop.axes]
        result = await run_closed(
            self.panda,
            rig,
            loop,
            case.motion_um[:, idx],
            where,
            session.rate_hz,
            session.guard_for(item, "servo"),
            echo=lambda _: None,
            kill=self.kill,
            extra={"tune": self.cfg.name, "item": item.name, "case": case.name},
        )
        scores = score_run(session, item, case, loop, result)
        cs = measured_case(self.ev, role, item, case, result, scores)
        cs.metrics["record"] = str(result.record)  # type: ignore[assignment]
        if result.tripped:
            self.trips += 1
            self.echo(f"      TRIPPED: {result.watch.trip}")
        return cs

    async def trial(self, gains: dict[str, float], label: str) -> tuple[Score, str]:
        """One gain set on the stage (or rejected by the sim). (score, how)."""

        sim = self.ev(gains)
        if sim.trips:
            self.echo(f"  {label}: rejected by the sim ({'; '.join(sim.trips)})")
            return sim, "rejected by sim"
        rig = trial_rig(self.cfg.session.axis_rig, gains)
        cases: list[CaseScore] = []
        how = "stage"
        try:
            for role, item, case in self.ev.cases:
                where = self.root / "trials" / label / item.name / case.name
                cs = await self.run_case(rig, role, item, case, where)
                cases.append(cs)
                if cs.tripped_at is not None:
                    how = "tripped"
                    break
        finally:
            await restore(self.panda, self.cfg.session.axis_rig, self.echo)
        # The references a trip cut short count as not survived.
        done = {(c.item, c.case) for c in cases}
        for role, item, case in self.ev.cases:
            if (item.name, case.name) not in done:
                base = {
                    k.split("/")[-1]: v * 10.0
                    for k, v in self.ev.baseline.items()
                    if k.startswith(f"{item.name}/{case.name}/")
                }
                cases.append(CaseScore(item.name, case.name, role, base, 0.0))
        clean = [
            CaseScore(c.item, c.case, c.role,
                      {k: v for k, v in c.metrics.items() if k != "record"},
                      c.tripped_at)
            for c in cases
        ]  # fmt: skip
        score = self.ev.combine(gains, clean)
        score.cases = cases
        return score, how

    async def after_trip(self) -> None:
        """After a tripped trial (recorded first): stop, or re-arm."""

        if self.trips > self.hw.max_trips:
            raise TooManyTripsError(f"{self.trips} trips (max {self.hw.max_trips})")
        if self.rearm is None:
            raise TooManyTripsError("a trip, and no re-arming (--no-arm)")
        await asyncio.sleep(REARM_AFTER_S)
        axes = [a.name for a in self.cfg.session.rig.axes][:3]
        lines, refused = await self.rearm(axes)
        for line in lines:
            self.echo(f"    {line}")
        if refused:
            raise TooManyTripsError("re-arming refused: " + "; ".join(refused))

    async def measure_baseline(self, repeats: int) -> dict[str, float]:
        """
        The rig gains on the stage: every tracking reference 'repeats' times,
        mean metrics by 'item/case/metric'. A reference that trips at the rig
        gains keeps its simulated baseline. Each run is logged (kind
        "baseline").
        """

        rig = self.cfg.session.axis_rig
        got: dict[str, list[float]] = {}
        try:
            for i in range(repeats):
                cases: list[CaseScore] = []
                for role, item, case in self.ev.cases:
                    if role != "tracking":
                        continue
                    where = self.root / "baseline" / f"{i + 1}" / item.name / case.name
                    cs = await self.run_case(rig, role, item, case, where)
                    cases.append(cs)
                    if cs.tripped_at is not None:
                        await self.after_trip()
                        continue
                    for k, v in cs.metrics.items():
                        if k != "record":
                            got.setdefault(f"{item.name}/{case.name}/{k}", []).append(
                                float(v)
                            )
                self.record_baseline(i + 1, cases)
        finally:
            await restore(self.panda, rig, self.echo)
        return {k: float(np.mean(v)) for k, v in got.items()}

    def record_baseline(self, repeat: int, cases: list[CaseScore]) -> None:
        line = {
            "trial": 0,
            "kind": "baseline",
            "how": "stage",
            "repeat": repeat,
            "gains": {n: self.cfg.rig_gains[n] for n in self.space.names},
            "time": time.strftime("%Y-%m-%dT%H:%M:%S"),
            "cases": [c.__dict__ for c in cases],
        }
        with open(self.log, "a") as fh:
            fh.write(json.dumps(line) + "\n")

    def record(
        self,
        x: np.ndarray,
        gains: dict[str, float],
        score: Score,
        how: str,
        kind: str,
        trial: int | None = None,
    ) -> None:
        line = {
            "trial": self.n if trial is None else trial,  # a repeat: the trial's
            "kind": kind,  # "search" or "incumbent"
            "how": how,
            "x_unit": [float(v) for v in x],
            # The searched gains and every fixed one that differs from the
            # rig (an off gain held at zero), so a trial can be rebuilt.
            "gains": {
                n: gains[n]
                for n in (*self.space.names, *self.space.fixed)
                if n in self.space.names or gains[n] != self.cfg.rig_gains.get(n)
            },
            "time": time.strftime("%Y-%m-%dT%H:%M:%S"),
            **score.as_dict(),
        }
        with open(self.log, "a") as fh:
            fh.write(json.dumps(line) + "\n")


def stored_cases(row: dict[str, Any]) -> list[CaseScore]:
    """A logged trial's per-case metrics (without the record paths)."""

    return [
        CaseScore(c["item"], c["case"], c["role"],
                  {k: v for k, v in c["metrics"].items() if k != "record"},
                  c["tripped_at"])
        for c in row["cases"]
    ]  # fmt: skip


def rescored(ev: Evaluator, row: dict[str, Any]) -> Score:
    """A logged trial's score against ev's (current) baseline."""

    return ev.combine({**ev.cfg.rig_gains, **row["gains"]}, stored_cases(row))


def load_baseline(path: Path) -> dict[str, float]:
    """baseline.json, or a run directory holding one."""

    f = path / "baseline.json" if path.is_dir() else path
    raw = json.loads(f.read_text())
    return {k: float(v) for k, v in raw["measured"].items()}


def write_baseline(root: Path, measured: dict[str, float], source: str) -> None:
    (root / "baseline.json").write_text(
        json.dumps({"source": source, "measured": measured}, indent=1)
    )


def prior_from(
    run: Path, ev: Evaluator | None = None
) -> list[tuple[np.ndarray, float]]:
    """
    A previous `tune hw` run's search trials, for --resume: rescored against
    ev's baseline when given (so they compare with the new trials).
    """

    out: list[tuple[np.ndarray, float]] = []
    log = run / "evaluations.jsonl"
    if not log.exists():
        return out
    for line in log.read_text().splitlines():
        r = json.loads(line)
        if r.get("kind") == "search":
            total = rescored(ev, r).total if ev is not None else float(r["total"])
            out.append((np.asarray(r["x_unit"], float), total))
    return out


async def run_hw(
    cfg: TuneConfig,
    sim_run: Path,
    panda: Connection,
    kill: Callable[[str], Any] | None,
    rearm: Rearm | None,
    echo: Callable[[str], None] = print,
    resume: Path | None = None,
    confirm: Callable[[str], Awaitable[bool]] | None = None,
    baseline: Path | None = None,
    baseline_only: bool = False,
) -> Path:
    from janus_motus.tune.optimiser import optimise

    hw = HwSettings.from_dict(cfg.hardware)
    if cfg.agnostic:
        # No gains are known: no rig-gains baseline is run (on another axis
        # they are not even this axis's); scores use the fixed reference.
        if baseline is not None or baseline_only:
            raise ValueError("an agnostic plan has no rig-gains baseline")
        hw = replace(hw, baseline_repeats=0)
    measured: dict[str, float] | None = None
    source = ""
    if resume is not None and (resume / "baseline.json").exists():
        if baseline is not None:
            raise ValueError(f"{resume} has its own baseline.json: no --baseline")
        measured, source = load_baseline(resume), str(resume / "baseline.json")
    elif baseline is not None:
        measured, source = load_baseline(baseline), str(baseline)
    best = sim_best(sim_run)
    full = cfg.space()
    if resume is not None:
        plan = json.loads((resume / "plan.json").read_text())
        # The saved envelope, fixed gains included (an off gain stays off).
        env = GainSpace.from_dict(plan["space"])
        root = resume
    else:
        env = full.around({**cfg.rig_gains, **best}, hw.envelope)
        root = new_run_dir(cfg.session.out_dir / f"{cfg.name}_hw")
        prior = []
        (root / "plan.json").write_text(
            json.dumps(
                {
                    "plan": str(cfg.path),
                    "sim_run": str(sim_run),
                    "sim_best": best,
                    "objective": {
                        "preset": cfg.objective.preset,
                        "weights": cfg.objective.weights,
                        "ceiling_db": cfg.objective.ceiling_db,
                        "floor_nm": cfg.objective.floor_nm,
                    },
                    "settings": hw.__dict__,
                    "space": env.as_dict(),
                    "rig_gains": cfg.rig_gains,
                },
                indent=1,
            )
        )
    tune = HardwareTune(cfg, env, panda, root, kill, rearm, echo, hw)
    if measured is not None:
        tune.ev.use_baseline(measured)
    prior = prior_from(resume, tune.ev) if resume is not None else []
    tune.n = len(prior)
    loop = asyncio.get_running_loop()
    centre = np.clip(env.unit({**cfg.rig_gains, **best}), 0.0, 1.0)
    first = env.gains(centre)
    echo(
        f"Hardware tune in {root}: {hw.budget} trials in an envelope x/÷"
        f"{hw.envelope:g} around the sim best; {len(prior)} resumed."
    )
    if confirm is not None and not await confirm(
        "First stage trial: " + ", ".join(f"{n} {first[n]:.6g}" for n in env.names)
    ):
        echo("Not run.")
        return root
    if measured is None and hw.baseline_repeats > 0:
        n_track = sum(r == "tracking" for r, _, _ in tune.ev.cases)
        echo(
            f"Baseline: the rig gains on the {n_track} tracking references, "
            f"x{hw.baseline_repeats}."
        )
        try:
            measured = await tune.measure_baseline(hw.baseline_repeats)
        except TooManyTripsError as exc:
            echo(f"Stopping: {exc}")
            return root
        source = "measured"
        tune.ev.use_baseline(measured)
        if resume is not None:
            prior = prior_from(resume, tune.ev)
    if measured is not None:
        write_baseline(root, measured, source)
        echo(baseline_table(cfg, tune.ev, measured))
    if baseline_only:
        return root

    def f(x: np.ndarray) -> float:
        tune.n += 1
        gains = env.gains(x)
        shown = ", ".join(f"{n} {gains[n]:.4g}" for n in env.names)
        echo(f"[{tune.n}/{hw.budget}] {shown}")
        score, how = asyncio.run_coroutine_threadsafe(
            tune.trial(gains, f"{tune.n:03d}"), loop
        ).result()
        tune.record(x, gains, score, how, "search")
        trips = f"; {', '.join(score.trips)}" if score.trips else ""
        echo(f"    score {score.total:.4g} ({how}{trips})")
        if how == "tripped":
            asyncio.run_coroutine_threadsafe(tune.after_trip(), loop).result()
        return score.total

    stopped = ""
    result = None
    try:
        result = await asyncio.to_thread(
            optimise, f, len(env.dims), hw.budget, seed=1, n_init=hw.n_init,
            warm_start=centre[None], restart_policy="stop", warm_radius=hw.warm_radius,
            noise="learned", prior=prior, length=hw.length, length_max=hw.length_max,
        )  # fmt: skip
    except TooManyTripsError as exc:
        stopped = str(exc)
        echo(f"Stopping the tune: {exc}")
    finally:
        await restore(panda, cfg.session.rig, echo)
    rows = [json.loads(line) for line in tune.log.read_text().splitlines()]
    rows = [r for r in rows if r["kind"] != "baseline"]
    if resume is not None:
        # Trials of the run being resumed, against this run's baseline.
        for r in rows:
            r["total"] = rescored(tune.ev, r).total
    search = [r for r in rows if r["kind"] == "search" and r["how"] == "stage"]
    if not search:
        echo("No trial completed on the stage.")
        return root
    top = min(search, key=lambda r: r["total"])
    gains = {**cfg.rig_gains, **top["gains"]}
    repeats: list[float] = [top["total"]]
    if not stopped:
        for i in range(hw.incumbent_repeats):
            score, how = await tune.trial(gains, f"best_{i + 1}")
            tune.record(
                np.asarray(top["x_unit"]), gains, score, how, "incumbent", top["trial"]
            )
            repeats.append(score.total)
            echo(f"Incumbent repeat {i + 1}: {score.total:.4g} ({how})")
            if how == "tripped":
                break
    (root / "best.json").write_text(
        json.dumps(
            {"trial": top["trial"], "gains": top["gains"], "scores": repeats,
             "mean": float(np.mean(repeats)), "stopped": stopped, **top},
            indent=1,
        )
    )  # fmt: skip
    from janus_motus.tune.run import _snippet

    (root / "gains.toml").write_text(
        _snippet(
            gains,
            (
                *env.names,
                *(k for k, v in env.fixed.items() if v != cfg.rig_gains.get(k)),
            ),
            f"tune hw {root.name}: trial {top['trial']}, mean score "
            f"{np.mean(repeats):.4g} over {len(repeats)} runs",
        )
    )  # fmt: skip
    rows = [json.loads(line) for line in tune.log.read_text().splitlines()]
    rows = [r for r in rows if r["kind"] != "baseline"]
    (root / "summary.md").write_text(hw_summary(cfg, env, rows, top, repeats, stopped))
    echo((root / "summary.md").read_text())
    del result
    return root


def baseline_table(cfg: TuneConfig, ev: Evaluator, measured: dict[str, float]) -> str:
    """The rig gains' metrics: simulated against measured."""

    lines = [
        "| case | metric | rig gains, stage | rig gains, sim |",
        "|---|---|---|---|",
    ]
    for k, v in sorted(measured.items()):
        item, case, metric = k.split("/")
        lines.append(f"| {item} | {metric} | {v:.4g} | {ev.sim_baseline[k]:.4g} |")
    return "\n".join(lines)


def rescore(
    cfg: TuneConfig, run: Path, baseline: Path
) -> tuple[list[dict[str, Any]], str]:
    """
    Every stage trial of a `tune hw` run, scored against another baseline
    (a baseline.json, or a run holding one). (rows with "rescored", report).
    """

    ev = Evaluator(cfg)
    ev.use_baseline(load_baseline(baseline))
    rows = [
        json.loads(line)
        for line in (run / "evaluations.jsonl").read_text().splitlines()
    ]
    rows = [
        r for r in rows if r["kind"] != "baseline" and r["how"] != "rejected by sim"
    ]
    for r in rows:
        s = rescored(ev, r)
        r["rescored"] = s.total
        r["rescored_terms"] = s.terms
    by_old = sorted(rows, key=lambda r: r["total"])
    rank_old = {id(r): i + 1 for i, r in enumerate(by_old)}
    lines = [
        f"# tune hw {run.name}: rescored against {baseline}",
        "",
        "| trial | kind | score (run's baseline) | rank | rescored | rank "
        "| tracking | tripping |",
        "|---|---|---|---|---|---|---|---|",
    ]
    for i, r in enumerate(sorted(rows, key=lambda r: r["rescored"])):
        t = r["rescored_terms"]
        lines.append(
            f"| {r['trial']} | {r['kind']} | {r['total']:.4g} | {rank_old[id(r)]} "
            f"| {r['rescored']:.4g} | {i + 1} | {t['tracking']:.4g} "
            f"| {t['tripping']:.4g} |"
        )
    lines += ["", baseline_table(cfg, ev, ev.measured)]
    return rows, "\n".join(lines) + "\n"


def hw_summary(
    cfg: TuneConfig,
    env: GainSpace,
    rows: list[dict[str, Any]],
    top: dict[str, Any],
    repeats: list[float],
    stopped: str,
) -> str:
    on_stage = [r for r in rows if r["how"] in ("stage", "tripped")]
    lines = [
        f"# tune hw: {cfg.name}, objective {cfg.objective.preset}",
        "",
        f"{len(rows)} trials: {len(on_stage)} on the stage, "
        f"{sum(r['how'] == 'tripped' for r in rows)} tripped, "
        f"{sum(r['how'] == 'rejected by sim' for r in rows)} rejected by the sim."
        + (f" Stopped: {stopped}." if stopped else ""),
        "",
        f"Best: trial {top['trial']}, score {top['total']:.4g}; with its repeats "
        f"mean {np.mean(repeats):.4g} ({', '.join(f'{v:.4g}' for v in repeats)}).",
        "",
        "| gain | rig | best | envelope |",
        "|---|---|---|---|",
    ]
    for d in env.dims:
        lines.append(
            f"| {d.name} | {cfg.rig_gains.get(d.name, 0):.6g} "
            f"| {top['gains'][d.name]:.6g} | {d.lo:.4g}-{d.hi:.4g} |"
        )
    lines += ["", "| case | metric | best (stage) |", "|---|---|---|"]
    for c in top["cases"]:
        for k, v in c["metrics"].items():
            if k != "record":
                lines.append(f"| {c['item']} | {k} | {v:.4g} |")
    return "\n".join(lines) + "\n"


__all__ = [
    "HardwareTune",
    "HwSettings",
    "TooManyTripsError",
    "measured_case",
    "load_baseline",
    "prior_from",
    "rescore",
    "rescored",
    "restore",
    "run_hw",
    "sim_best",
    "trial_rig",
]
