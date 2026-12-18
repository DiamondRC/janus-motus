"""
`tune sim`: TuRBO over the gain space on the simulated stage, several seeds in
parallel processes (one torch thread each, so each seed replays exactly).

Writes <out_dir>/<plan name>/<stamp>/:
  plan.json            the tune plan as run (objective, space, baseline)
  screen.json          agnostic plans: the linear map, the screened terms,
                       the space searched and the starting pool (screen.py)
  evaluations.jsonl    every evaluation as it happens: seed, index, gains,
                       score, terms, trips, per-case metrics
  summary.md           the best per seed and overall against the rig gains
  best.json            the best gain set and its full score
  gains.toml           a [pid.gains] snippet (the rig is never edited)
"""

from __future__ import annotations

import json
import multiprocessing
import os
import time
from collections.abc import Callable
from concurrent.futures import ProcessPoolExecutor, as_completed
from pathlib import Path
from typing import Any

import numpy as np

from janus_motus.config import new_run_dir
from janus_motus.tune.objective import Evaluator, Score, TuneConfig
from janus_motus.tune.screen import Screen, ScreenSettings, run_screen


def screen_settings(cfg: TuneConfig) -> ScreenSettings | None:
    """
    The plan's sim.screen: on by default for an agnostic plan (false turns
    it off, a dict sets ScreenSettings), off otherwise unless given.
    """

    spec = cfg.sim.get("screen", cfg.agnostic)
    if spec is False or spec is None:
        return None
    return ScreenSettings.from_spec(spec if isinstance(spec, dict) else None)


def _seed_job(
    args: tuple[str, str | None, int, int, int, str, str | None],
) -> dict[str, Any]:
    plan, objective, seed, budget, n_init, log, screened = args
    from janus_motus.tune.optimiser import optimise

    cfg = TuneConfig.from_json(plan, objective)
    names = cfg.space().names  # logged in full, searched or fixed
    space = cfg.space()
    pool = None
    if screened is not None:
        scr = Screen.load(Path(screened))
        space, pool = scr.space, scr.pool
    ev = Evaluator(cfg)
    start = time.time()

    def f(x: np.ndarray) -> float:
        gains = space.gains(x)
        s = ev(gains)
        record = {
            "seed": seed,
            "gains": {n: gains[n] for n in names},
            "x_unit": [float(v) for v in x],
            "elapsed_s": round(time.time() - start, 1),
            **s.as_dict(),
        }
        with open(log, "a") as fh:
            fh.write(json.dumps(record) + "\n")
        return s.total

    # The rig's own gains open every seed (in the space, so the GP knows
    # where today is), then TuRBO from a Sobol design. Agnostic: the Sobol
    # design alone, or (screened) designs drawn from the map's pool.
    prior: list[tuple[np.ndarray, float]] = []
    if not cfg.agnostic:
        rig_x = np.clip(space.unit(cfg.rig_gains), 0.0, 1.0)
        prior = [(rig_x, f(rig_x))]
    result = optimise(
        f, len(space.dims), budget, seed=seed, n_init=n_init, prior=prior, pool=pool
    )
    best = result.best
    return {
        "seed": seed,
        "best_y": best.y,
        "best_gains": space.gains(best.x_unit),
        "curve": [float(v) for v in result.best_curve()],
    }


def _snippet(gains: dict[str, float], names: tuple[str, ...], note: str) -> str:
    lines = [f"# {note}", "[pid.gains]"]
    lines += [f"{n} = {gains[n]:.10g}" for n in names]
    return "\n".join(lines) + "\n"


def run_sim(
    cfg: TuneConfig,
    seeds: int | None = None,
    budget: int | None = None,
    jobs: int | None = None,
    objective: str | None = None,
    echo: Callable[[str], None] = print,
) -> Path:
    seeds = int(seeds or cfg.sim.get("seeds", 4))
    budget = int(budget or cfg.sim.get("budget", 100))
    n_init = int(cfg.sim.get("n_init", 12))
    jobs_all = jobs
    jobs = min(seeds, int(jobs or multiprocessing.cpu_count()))
    root = new_run_dir(cfg.session.out_dir / cfg.name)
    log = root / "evaluations.jsonl"
    space = cfg.space()
    ev = Evaluator(cfg)
    base = None if cfg.agnostic else ev(cfg.rig_gains)
    # Thread pinning for every pool below (screening's included): one
    # BLAS/OpenMP thread per worker (see the seed pool).
    for var in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS", "MKL_NUM_THREADS"):
        os.environ.setdefault(var, "1")
    settings = screen_settings(cfg)
    screen: Screen | None = None
    if settings is not None:
        screen = run_screen(
            cfg, objective, int(jobs_all or multiprocessing.cpu_count()), settings, echo
        )
        screen.save(root / "screen.json")
    (root / "plan.json").write_text(
        json.dumps(
            {
                "plan": str(cfg.path),
                "objective": {
                    "preset": cfg.objective.preset,
                    "weights": cfg.objective.weights,
                    "ceiling_db": cfg.objective.ceiling_db,
                    "floor_nm": cfg.objective.floor_nm,
                },
                "references": cfg.roles,
                "plant": str(cfg.plant),
                "rest_counts": cfg.rest_counts,
                "axis": cfg.axis,
                "agnostic": cfg.agnostic,
                "reference_nm": cfg.reference_nm if cfg.agnostic else None,
                "space": space.as_dict(),
                "searched": None if screen is None else screen.space.as_dict(),
                "perturbations": [p.label for p in cfg.perturbations],
                "seeds": seeds,
                "budget": budget,
                "n_init": n_init,
                "rig_gains": None if cfg.agnostic else cfg.rig_gains,
                "fixed_fields": space.fixed,
                "rig_score": None if base is None else base.as_dict(),
            },
            indent=1,
        )
    )
    echo(
        (
            f"Rig gains score {base.total:.4g} ({_terms(base)}). "
            if base is not None
            else f"Agnostic on {cfg.axis}: no gains known, the whole device range. "
        )
        + f"{seeds} seeds x {budget} evaluations on {jobs} processes -> {root}"
    )
    results: list[dict[str, Any]] = []
    # One BLAS/OpenMP thread per worker (set above): the workers are the
    # parallelism, and each one's idle pool spinning against the others' (8
    # workers x 24 threads, an eigenvalue solve per plant per evaluation)
    # once made every evaluation 10x slower. Spawned workers read these at
    # import.
    screened = None if screen is None else str(root / "screen.json")
    ctx = multiprocessing.get_context("spawn")
    plan = str(cfg.path)
    with ProcessPoolExecutor(jobs, mp_context=ctx) as pool:
        futs = [
            pool.submit(
                _seed_job,
                (plan, objective, s + 1, budget, n_init, str(log), screened),
            )
            for s in range(seeds)
        ]
        for fut in as_completed(futs):
            r = fut.result()
            results.append(r)
            echo(f"seed {r['seed']}: best {r['best_y']:.4g}")
    results.sort(key=lambda r: r["best_y"])
    best = results[0]
    score = ev(best["best_gains"])
    (root / "best.json").write_text(
        json.dumps(
            {"seed": best["seed"], "gains": best["best_gains"], **score.as_dict()},
            indent=1,
        )
    )
    (root / "gains.toml").write_text(
        _snippet(
            best["best_gains"],
            space.names,
            f"tune sim {root.name}, objective {cfg.objective.preset}, "
            f"score {score.total:.4g}"
            + (f" (rig {base.total:.4g})" if base is not None else " (agnostic)"),
        )
    )
    text = summary(cfg, base, score, best, results)
    if screen is not None:
        text += "\n" + screen.report()
    text += "\n" + feasibility(log, space.names, cfg.objective.ceiling_db)
    (root / "summary.md").write_text(text)
    echo((root / "summary.md").read_text())
    return root


def _terms(s: Score) -> str:
    t = ", ".join(f"{k} {v:.3g}" for k, v in s.terms.items())
    return t + (f"; trips: {', '.join(s.trips)}" if s.trips else "")


def summary(
    cfg: TuneConfig,
    base: Score | None,
    score: Score,
    best: dict[str, Any],
    results: list[dict[str, Any]],
) -> str:
    names = cfg.space().names
    lines = [
        f"# tune sim: {cfg.name}, objective {cfg.objective.preset}",
        "",
        f"Weights {cfg.objective.weights}, |S| ceiling {cfg.objective.ceiling_db} dB.",
        "",
        "| | score | " + " | ".join(score.terms) + " | trips |",
        "|---|---|" + "---|" * len(score.terms) + "---|",
    ]
    rows = [(f"best (seed {best['seed']})", score)]
    if base is not None:
        rows.insert(0, ("rig gains", base))
    for label, s in rows:
        lines.append(
            f"| {label} | {s.total:.4g} | "
            + " | ".join(f"{v:.3g}" for v in s.terms.values())
            + f" | {', '.join(s.trips) or '-'} |"
        )
    if base is None:
        lines += [
            "",
            f"Agnostic on {cfg.axis}: no gains known; metrics against "
            f"{cfg.reference_nm:g} nm.",
            "",
            "| gain | tuned |",
            "|---|---|",
        ]
        lines += [f"| {n} | {best['best_gains'][n]:.6g} |" for n in names]
        lines += ["", "| case | metric | tuned |", "|---|---|---|"]
        for c in score.cases:
            lines += [f"| {c.item} | {k} | {v:.4g} |" for k, v in c.metrics.items()]
        lines += ["", "| plant | tuned peak |S| |", "|---|---|"]
        for k, (db, hz) in score.sensitivity.items():
            lines.append(f"| {k} | {db:.1f} dB @ {hz:.0f} Hz |")
        lines += [
            "",
            "Seeds: " + ", ".join(f"{r['seed']}: {r['best_y']:.4g}" for r in results),
        ]
        return "\n".join(lines) + "\n"
    lines += ["", "| gain | rig | tuned | ratio |", "|---|---|---|---|"]
    for n in names:
        r, t = cfg.rig_gains.get(n, 0.0), best["best_gains"][n]
        ratio = f"{t / r:.3g}" if r else "-"
        lines.append(f"| {n} | {r:.6g} | {t:.6g} | {ratio} |")
    lines += ["", "| case | metric | rig | tuned |", "|---|---|---|---|"]
    for b, c in zip(base.cases, score.cases, strict=True):
        for k in c.metrics:
            lines.append(
                f"| {c.item} | {k} | {b.metrics[k]:.4g} | {c.metrics[k]:.4g} |"
            )
    lines += ["", "| plant | rig peak |S| | tuned peak |S| |", "|---|---|---|"]
    for k, (db, hz) in score.sensitivity.items():
        bdb, bhz = base.sensitivity[k]
        lines.append(
            f"| {k} | {bdb:.1f} dB @ {bhz:.0f} Hz | {db:.1f} dB @ {hz:.0f} Hz |"
        )
    lines += [
        "",
        "Seeds: " + ", ".join(f"{r['seed']}: {r['best_y']:.4g}" for r in results),
    ]
    return "\n".join(lines) + "\n"


def feasibility(log: Path, names: tuple[str, ...], ceiling_db: float) -> str:
    """
    The map of the gain space the evaluations drew: how many were stable
    (no trip, no unstable perturbed plant), how many of those kept |S|
    under the ceiling ("allowed"), and each gain's range over the allowed
    ones and over the best tenth of them.
    """

    rows = [json.loads(line) for line in log.read_text().splitlines() if line]
    stable = [r for r in rows if not r["trips"]]
    allowed = [r for r in stable if r["terms"]["sensitivity_excess_db"] <= 0.0]
    lines = [
        "## Map of the gain space",
        "",
        f"{len(rows)} evaluations: {len(stable)} stable "
        f"({len(stable) / max(len(rows), 1):.0%}), {len(allowed)} allowed "
        f"(stable, |S| within {ceiling_db:g} dB; "
        f"{len(allowed) / max(len(rows), 1):.0%}).",
    ]
    reasons: dict[str, int] = {}
    for r in rows:
        for t in r["trips"]:
            key = t.split(" on ")[0] if " on " in t else "case trip"
            if key.startswith("growing"):
                key = "growing mode"
            elif "/" in key:
                key = "case trip"
            reasons[key] = reasons.get(key, 0) + 1
    if reasons:
        lines.append(
            "Failures (per evaluation, any plant): "
            + ", ".join(f"{k} {v}" for k, v in sorted(reasons.items()))
            + "."
        )
    if allowed:
        allowed.sort(key=lambda r: r["total"])
        top = allowed[: max(1, len(allowed) // 10)]
        lines += [
            "",
            "| gain | allowed min | allowed max | best tenth min | best tenth max |",
            "|---|---|---|---|---|",
        ]
        for n in names:
            a = [r["gains"][n] for r in allowed]
            t = [r["gains"][n] for r in top]
            lines.append(
                f"| {n} | {min(a):.3g} | {max(a):.3g} | {min(t):.3g} | {max(t):.3g} |"
            )
    return "\n".join(lines) + "\n"


__all__ = ["feasibility", "run_sim", "screen_settings", "summary"]
