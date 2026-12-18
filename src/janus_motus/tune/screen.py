"""
Before the BO on an agnostic plan: map the gain space cheaply, then screen
each term, so the BO starts where the objective says something.

A random start over the device range (9+ decades on every gain) almost
never lands where the loop is stable, damps every mode with margin and can
also track: on y, 13 of 2000 evaluations were stable and none within the
|S| ceiling (2026-12-15). Outside that region every score is a trip, so the
GP has nothing to follow. This module needs no gains either, only the
loop's own structure:

1. Loop terms. A gain is a loop term if it moves the PID's linear feedback
   (controller_taps, setpoint still); the rest (feedforward) only act
   through the setpoint and cannot change stability.
2. Linear map. 'points' Sobol points over the loop terms (the others off).
   Each gets the closed loop's slowest pole and its peak |S| on the nominal
   and every perturbed plant, and its stiffness: the largest |S| at
   'stiff_hz' (low: how much of a slow disturbance it lets through). Allowed
   = every pole decaying and every peak within the ceiling. About 1 ms a
   point.
3. Screening, one term at a time (full evaluations). The stiffest allowed
   points, evaluated in order until 'bases' have no trip (or 'tries' have
   been), are the bases. Each other term is set at 'levels' values
   log-spaced over its range on each base. A term that trips at every
   level on every base is fixed off (KPFF0: |setpoint| x setpoint saturates
   from one LSB); otherwise its range shrinks to the levels that ran clean,
   one level wider either side.
4. Pool. The 'pool' stiffest allowed points, as starting points (their loop
   terms from the map, the others a Sobol draw over their screened range).
   Every seed's design draws from it (optimiser.optimise's 'pool').

Nothing here knows a gain value; a term is "off" only if the evaluation
showed it.
"""

from __future__ import annotations

import json
import multiprocessing
import os
from collections.abc import Callable, Sequence
from concurrent.futures import ProcessPoolExecutor
from dataclasses import asdict, dataclass, field
from pathlib import Path
from typing import Any

import numpy as np

from janus_motus.tune.loop import (
    NOMINAL,
    closed_loop_growth,
    controller_taps,
    peak_db,
    sensitivity,
)
from janus_motus.tune.objective import Evaluator, TuneConfig
from janus_motus.tune.space import Dim, GainSpace

PROBES = 4  # random points a term must leave the feedback unchanged at


@dataclass(frozen=True)
class ScreenSettings:
    points: int = 16384
    stiff_hz: tuple[float, ...] = (1.0, 5.0, 20.0)
    bases: int = 16
    tries: int = 96
    levels: int = 8
    pool: int = 512
    seed: int = 7

    @classmethod
    def from_spec(cls, spec: dict[str, Any] | None) -> ScreenSettings:
        spec = dict(spec or {})
        known = set(cls.__dataclass_fields__)
        unknown = sorted(set(spec) - known)
        if unknown:
            raise ValueError(f"sim.screen: unknown fields {unknown}")
        if "stiff_hz" in spec:
            spec["stiff_hz"] = tuple(float(v) for v in spec["stiff_hz"])
        return cls(**spec)


@dataclass
class Screen:
    """What the map and the screening found, and the space the BO searches."""

    space: GainSpace
    pool: np.ndarray  # [m, len(space.dims)]
    loop_terms: tuple[str, ...]
    points: int
    stable: int
    allowed: int
    bases: list[dict[str, Any]] = field(default_factory=lambda: [])
    terms: dict[str, dict[str, Any]] = field(default_factory=lambda: {})
    settings: ScreenSettings = field(default_factory=ScreenSettings)

    def as_dict(self) -> dict[str, Any]:
        return {
            "settings": asdict(self.settings),
            "loop_terms": list(self.loop_terms),
            "points": self.points,
            "stable": self.stable,
            "allowed": self.allowed,
            "bases": self.bases,
            "terms": self.terms,
            "space": self.space.as_dict(),
            "pool": self.pool.tolist(),
        }

    def save(self, path: Path) -> None:
        path.write_text(json.dumps(self.as_dict(), indent=1))

    @classmethod
    def load(cls, path: Path) -> Screen:
        raw: dict[str, Any] = json.loads(Path(path).read_text())
        return cls(
            space=GainSpace.from_dict(raw["space"]),
            pool=np.asarray(raw["pool"], float).reshape(-1, len(raw["space"]["dims"])),
            loop_terms=tuple(raw["loop_terms"]),
            points=int(raw["points"]),
            stable=int(raw["stable"]),
            allowed=int(raw["allowed"]),
            bases=list(raw["bases"]),
            terms=dict(raw["terms"]),
            settings=ScreenSettings.from_spec(raw["settings"]),
        )

    def report(self) -> str:
        n = max(self.points, 1)
        lines = [
            "## Screening (before the BO)",
            "",
            f"Loop terms (move the linear feedback): {', '.join(self.loop_terms)}; "
            "the others act through the setpoint only.",
            "",
            f"Linear map, {self.points} points over the loop terms: "
            f"{self.stable} stable on every plant ({self.stable / n:.1%}), "
            f"{self.allowed} allowed (and |S| within the ceiling; "
            f"{self.allowed / n:.1%}).",
            "",
            f"Bases: {sum(not b['trips'] for b in self.bases)} trip-free of "
            f"{len(self.bases)} stiffest allowed points evaluated in full.",
        ]
        if self.terms:
            lines += [
                "",
                "| term | levels clean | verdict | range searched | best x base |",
                "|---|---|---|---|---|",
            ]
            for name, t in self.terms.items():
                rng = (
                    f"{t['lo']:.3g} .. {t['hi']:.3g}" if t["verdict"] == "kept" else "-"
                )
                best = f"{t['best_ratio']:.3g}" if t["best_ratio"] is not None else "-"
                lines.append(
                    f"| {name} | {t['clean']}/{t['levels']} | {t['verdict']} | "
                    f"{rng} | {best} |"
                )
        lines += ["", f"Pool: {len(self.pool)} starting points."]
        return "\n".join(lines) + "\n"


def _off(d: Dim) -> float:
    return 0.0 if d.off else d.lo


def loop_terms(space: GainSpace, seed: int = 0) -> tuple[str, ...]:
    """
    The searched gains that move the linear feedback: at PROBES random
    points, the identified taps with the gain off and at its top differ.
    """

    rng = np.random.default_rng(seed)
    out: list[str] = []
    for i, d in enumerate(space.dims):
        for _ in range(PROBES):
            x = rng.uniform(0.0, 1.0, len(space.dims))
            a = space.gains(x)
            b = dict(a)
            a[d.name], b[d.name] = _off(d), d.hi
            ga, ca = controller_taps(a)
            gb, cb = controller_taps(b)
            if not (np.allclose(ga, gb, rtol=1e-9, atol=0) and ca == cb):
                out.append(space.names[i])
                break
    return tuple(out)


def linear_point(
    ev: Evaluator, gains: dict[str, float], stiff_hz: Sequence[float]
) -> dict[str, float]:
    """Worst growth (1/s), its Hz, worst peak |S| (dB) and stiffness."""

    worst, at = -np.inf, 0.0
    plants = (NOMINAL, *ev.perturbations)
    for p in plants:
        rate, hz = closed_loop_growth(ev.model, gains, p)
        if rate > worst:
            worst, at = rate, hz
        if rate >= 0.0:
            break
    if worst >= 0.0:
        return {"growth": worst, "hz": at, "peak_db": np.inf, "stiff": np.inf}
    db = max(peak_db(ev.model, gains, p)[0] for p in plants)
    f = np.asarray(stiff_hz, float)
    stiff = float(np.abs(sensitivity(ev.model, gains, f)).max())
    return {"growth": float(worst), "hz": float(at), "peak_db": db, "stiff": stiff}


# --- process pool (spawned workers rebuild the evaluator once) ---------------

_EV: dict[tuple[str, str | None], Evaluator] = {}


def _evaluator(plan: str, objective: str | None) -> Evaluator:
    key = (plan, objective)
    if key not in _EV:
        _EV[key] = Evaluator(TuneConfig.from_json(plan, objective))
    return _EV[key]


def _linear_job(
    args: tuple[str, str | None, tuple[float, ...], list[dict[str, float]]],
) -> list[dict[str, float]]:
    plan, objective, stiff_hz, gains = args
    ev = _evaluator(plan, objective)
    return [linear_point(ev, g, stiff_hz) for g in gains]


def _full_job(
    args: tuple[str, str | None, list[dict[str, float]]],
) -> list[dict[str, Any]]:
    plan, objective, gains = args
    ev = _evaluator(plan, objective)
    out: list[dict[str, Any]] = []
    for g in gains:
        s = ev(g)
        out.append({"total": s.total, "trips": s.trips})
    return out


class _Runner:
    """Map a job over chunks, in a spawned pool (jobs > 1) or in process."""

    def __init__(self, jobs: int):
        self.jobs = max(1, jobs)
        self.pool: ProcessPoolExecutor | None = None

    def __enter__(self) -> _Runner:
        if self.jobs > 1:
            for var in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS", "MKL_NUM_THREADS"):
                os.environ.setdefault(var, "1")
            ctx = multiprocessing.get_context("spawn")
            self.pool = ProcessPoolExecutor(self.jobs, mp_context=ctx)
        return self

    def __exit__(self, *exc: object) -> None:
        if self.pool is not None:
            self.pool.shutdown()

    def map(
        self, fn: Callable[[Any], list[Any]], head: tuple[Any, ...], items: list[Any]
    ) -> list[Any]:
        if not items:
            return []
        k = self.jobs if self.pool is None else self.jobs * 4
        size = max(1, -(-len(items) // k))
        chunks = [items[i : i + size] for i in range(0, len(items), size)]
        args = [(*head, c) for c in chunks]
        if self.pool is None:
            parts = [fn(a) for a in args]
        else:
            parts = list(self.pool.map(fn, args))
        return [r for part in parts for r in part]


def _sobol(dim: int, n: int, seed: int) -> np.ndarray:
    from torch.quasirandom import SobolEngine

    return SobolEngine(dim, scramble=True, seed=seed).draw(n).double().numpy()


def term_range(
    d: Dim, levels: Sequence[float], clean: Sequence[bool]
) -> tuple[str, float, float]:
    """
    The verdict on one screened term from its levels (ascending) and
    whether any base ran clean at each: ("off", 0, 0) if none did, else
    ("kept", lo, hi) over the clean levels widened by one level either side.
    """

    ok = [i for i, c in enumerate(clean) if c]
    if not ok:
        return ("off", 0.0, 0.0)
    lo = levels[ok[0] - 1] if ok[0] > 0 else d.lo
    hi = levels[ok[-1] + 1] if ok[-1] + 1 < len(levels) else d.hi
    return ("kept", float(max(lo, d.lo)), float(min(hi, d.hi)))


def run_screen(
    cfg: TuneConfig,
    objective: str | None = None,
    jobs: int = 1,
    settings: ScreenSettings | None = None,
    echo: Callable[[str], None] = print,
) -> Screen:
    st = settings or ScreenSettings()
    space = cfg.space()
    plan = str(cfg.path)
    loops = loop_terms(space, st.seed)
    loop_idx = [space.names.index(n) for n in loops]
    others = [d for d in space.dims if d.name not in loops]
    off = {d.name: _off(d) for d in others}

    # 2. The linear map over the loop terms.
    u = _sobol(len(loops), st.points, st.seed)
    x_full = np.zeros((st.points, len(space.dims)))
    x_full[:, loop_idx] = u
    gains = [{**space.gains(x), **off} for x in x_full]
    echo(
        f"Screening: loop terms {', '.join(loops)}; linear map of {st.points} "
        f"points on {jobs} processes"
    )
    with _Runner(jobs) as run:
        lin = run.map(_linear_job, (plan, objective, st.stiff_hz), gains)
        stable = [i for i, r in enumerate(lin) if r["growth"] < 0.0]
        ceiling = cfg.objective.ceiling_db
        allowed = [i for i in stable if lin[i]["peak_db"] <= ceiling]
        allowed.sort(key=lambda i: lin[i]["stiff"])
        echo(
            f"  {len(stable)} stable ({len(stable) / st.points:.1%}), "
            f"{len(allowed)} allowed ({len(allowed) / st.points:.1%})"
        )

        # 3. Bases: the stiffest allowed points, in full, until enough run clean.
        bases: list[dict[str, Any]] = []
        step = max(jobs, 1)
        nxt = 0
        while sum(not b["trips"] for b in bases) < st.bases and nxt < min(
            st.tries, len(allowed)
        ):
            batch = allowed[nxt : min(nxt + step, st.tries, len(allowed))]
            nxt += len(batch)
            res = run.map(_full_job, (plan, objective), [gains[i] for i in batch])
            for i, r in zip(batch, res, strict=True):
                bases.append(
                    {
                        "gains": {n: gains[i][n] for n in space.names},
                        "stiff": lin[i]["stiff"],
                        "peak_db": lin[i]["peak_db"],
                        "total": r["total"],
                        "trips": r["trips"],
                    }
                )
        clean = [b for b in bases if not b["trips"]][: st.bases]
        echo(f"  bases: {len(clean)} clean of {len(bases)} evaluated")

        # Each other term, one at a time, at every level on every clean base.
        terms: dict[str, dict[str, Any]] = {}
        dims: list[Dim] = []
        fixed = dict(space.fixed)
        if clean:
            jobs_list: list[dict[str, float]] = []
            index: list[tuple[str, int, int]] = []
            levels_of: dict[str, list[float]] = {}
            for d in others:
                lv = [
                    d.value(d.off + (1.0 - d.off) * k / (st.levels - 1))
                    for k in range(st.levels)
                ]
                levels_of[d.name] = lv
                for j, v in enumerate(lv):
                    for b, base in enumerate(clean):
                        g = {**space.fixed, **base["gains"], d.name: v}
                        jobs_list.append(g)
                        index.append((d.name, j, b))
            echo(f"  screening {len(others)} terms: {len(jobs_list)} evaluations")
            res = run.map(_full_job, (plan, objective), jobs_list)
            for d in others:
                lv = levels_of[d.name]
                ok = [False] * len(lv)
                best: float | None = None
                for (name, j, b), r in zip(index, res, strict=True):
                    if name != d.name or r["trips"]:
                        continue
                    ok[j] = True
                    ratio = r["total"] / clean[b]["total"]
                    best = ratio if best is None else min(best, ratio)
                verdict, lo, hi = term_range(d, lv, ok)
                terms[d.name] = {
                    "verdict": verdict,
                    "levels": len(lv),
                    "clean": sum(ok),
                    "level_values": lv,
                    "level_clean": ok,
                    "lo": lo,
                    "hi": hi,
                    "best_ratio": best,
                }
        for d in space.dims:
            t = terms.get(d.name)
            if t is None:
                dims.append(d)
            elif t["verdict"] == "off":
                fixed[d.name] = _off(d)
            elif t["lo"] < t["hi"]:
                dims.append(Dim(d.name, t["lo"], t["hi"], d.log, d.off))
            else:
                fixed[d.name] = t["lo"]
        reduced = GainSpace(tuple(dims), fixed)

    # 4. The pool: the stiffest allowed points in the reduced space.
    picks = allowed[: st.pool]
    pool = np.zeros((len(picks), len(reduced.dims)))
    free = [i for i, d in enumerate(reduced.dims) if d.name not in loops]
    fill = _sobol(max(len(free), 1), max(len(picks), 1), st.seed + 1)
    for r, i in enumerate(picks):
        for c, d in enumerate(reduced.dims):
            if d.name in loops:
                pool[r, c] = d.unit(gains[i][d.name])
        if free:
            pool[r, free] = fill[r, : len(free)]
    return Screen(
        space=reduced,
        pool=np.clip(pool, 0.0, 1.0),
        loop_terms=loops,
        points=st.points,
        stable=len(stable),
        allowed=len(allowed),
        bases=bases,
        terms=terms,
        settings=st,
    )


__all__ = [
    "Screen",
    "ScreenSettings",
    "linear_point",
    "loop_terms",
    "run_screen",
    "term_range",
]
