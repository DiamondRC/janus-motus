"""
What a tune minimises, chosen per plan: "tracking", "tripping" or "blend".

The references are a session plan's items (examples/session_tune.json), each
tagged in the tune plan as a tracking or a tripping reference. Every case is
simulated on the stage model with SERVO_PID1 (pid_sim) exactly as the session
would play it (table = rest + motion, in nm), and scored over its scored rows:

Every metric enters as a ratio r = (m + floor) / (ref + floor), floor
'floor_nm' (default 5 nm, so a metric near zero, a lead of 0.6 nm, cannot
dominate), and ratios combine geometrically (in log space), so the same
proportional improvement counts the same wherever it is made:

- tracking: ref = the rig gains' value (measured on the stage where tune hw
  gave a baseline, else simulated): a drive item's window std, run RMS and
  mean |lead| (weights 1, 1, 0.5); any other item's RMS and p99 |error|.
- tripping: ref = the item's watchdog limit, for the peak and the RMS |error|
  (the margin to a trip; at the rig's gains these items trip).
- sensitivity: dB of peak |S| above 'ceiling_db', worst over the nominal and
  the perturbed plants (loop.py); every 3 dB x w_sensitivity doubles the
  score. A perturbed plant that a short move destabilises counts as a trip.

    tracking, tripping = geometric means of their cases' ratios
    score = exp((w_tk ln tracking + w_tp ln tripping) / (w_tk + w_tp))
            * 2 ** (w_sensitivity * excess_db / 3)

Agnostic plans ("agnostic": true) know no gains: tracking's ref is a fixed
'reference_nm' (100 nm) for every metric instead of the rig gains' (in log
space a constant ref only shifts every score alike, so the ranking is the
same), the space is every gain's whole writable range (space.py) and no seed
starts from the rig's gains (run.py).

The loop closes on the session's servo axis (its pid_axis): the stage model
is reordered so that axis is channel 0, and each case plays its column.

(The rig gains score 1.0 on tracking; the GP models log10(score), linear in
the log ratios.) Before 2026-12-15 terms were arithmetic means of plain
ratios: once nothing tripped, the tripping term (~0.03) barely moved the sum.

A trip (|error| past the limit in any simulated case) scores
TRIP_SCORE * (2 - fraction of the run survived) + the rest, above any score
without one, and still ranked by how far it got.
"""

from __future__ import annotations

import json
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

import numpy as np

from janus_motus.following import following_error
from janus_motus.nn_compare import metrics as drive_metrics
from janus_motus.pid_sim import simulate_pid
from janus_motus.session import (
    DEFAULT_GUARD,
    Case,
    Item,
    SessionConfig,
    item_cases,
)
from janus_motus.stage_sim import StageModel
from janus_motus.tune.loop import (
    DEFAULT_PERTURBATIONS,
    NOMINAL,
    Perturbation,
    closed_loop_growth,
    peak_db,
)
from janus_motus.tune.space import GainSpace, space_from

TRIP_SCORE = 1e3
PRESETS: dict[str, dict[str, float]] = {
    "tracking": {"tracking": 1.0, "tripping": 0.0, "sensitivity": 0.1},
    "tripping": {"tracking": 0.0, "tripping": 1.0, "sensitivity": 1.0},
    "blend": {"tracking": 0.5, "tripping": 0.5, "sensitivity": 0.5},
}
ROLES = ("tracking", "tripping")


@dataclass(frozen=True)
class Objective:
    preset: str
    weights: dict[str, float]
    ceiling_db: float = 6.0
    floor_nm: float = 5.0

    @classmethod
    def from_spec(cls, spec: str | dict[str, Any]) -> Objective:
        if isinstance(spec, str):
            spec = {"preset": spec}
        preset = str(spec.get("preset", "blend"))
        if preset not in PRESETS and preset != "custom":
            raise ValueError(f"objective preset {preset!r} not in {list(PRESETS)}")
        weights = dict(PRESETS.get(preset, dict.fromkeys(PRESETS["blend"], 0.0)))
        extra: dict[str, Any] = dict(spec.get("weights", {}))
        unknown = set(extra) - set(weights)
        if unknown:
            raise ValueError(f"objective weights {sorted(unknown)} unknown")
        weights.update({k: float(v) for k, v in extra.items()})
        return cls(
            preset,
            weights,
            float(spec.get("ceiling_db", 6.0)),
            float(spec.get("floor_nm", 5.0)),
        )

    def roles(self) -> tuple[str, ...]:
        return tuple(r for r in ROLES if self.weights[r] > 0)


@dataclass(frozen=True)
class TuneConfig:
    name: str
    path: Path
    session: SessionConfig
    roles: dict[str, tuple[str, ...]]  # role -> item names
    objective: Objective
    plant: Path
    rest_counts: int
    space_spec: dict[str, Any]
    sim: dict[str, Any]
    hardware: dict[str, Any]
    perturbations: tuple[Perturbation, ...] = DEFAULT_PERTURBATIONS
    agnostic: bool = False
    reference_nm: float = 100.0
    # Measured modes in place of the fit's (tune.modes, StageModel.with_modes).
    plant_modes: tuple[dict[str, Any], ...] = ()

    @classmethod
    def from_json(cls, path: str | Path, objective: str | None = None) -> TuneConfig:
        path = Path(path)
        raw: dict[str, Any] = json.loads(path.read_text())

        def rel(p: str) -> Path:
            q = Path(p)
            return q if q.is_absolute() else path.parent / q

        known = {
            "name", "session", "references", "objective", "plant", "rest_counts",
            "space", "sim", "hardware", "perturbations", "agnostic",
            "reference_nm", "plant_modes",
        }  # fmt: skip
        unknown = sorted(set(raw) - known)
        if unknown:
            raise ValueError(f"{path}: unknown fields {unknown}")
        session = SessionConfig.from_json(rel(raw["session"]))
        refs: dict[str, Any] = dict(raw["references"])
        names = {i.name for i in session.items}
        roles: dict[str, tuple[str, ...]] = {}
        for role in ROLES:
            items = tuple(str(n) for n in refs.get(role, ()))
            missing = sorted(set(items) - names)
            if missing:
                raise ValueError(f"references.{role}: {missing} not in the session")
            roles[role] = items
        pert = tuple(
            Perturbation(float(p.get("gain", 1.0)), float(p.get("delay_us", 0)) * 1e-6)
            for p in raw.get("perturbations", [])
        )
        return cls(
            name=str(raw["name"]),
            path=path,
            session=session,
            roles=roles,
            objective=Objective.from_spec(objective or raw.get("objective", "blend")),
            plant=rel(raw.get("plant", "../nn/plants/modal-20261210/model.npz")),
            rest_counts=int(raw.get("rest_counts", 0)),
            space_spec=dict(raw.get("space", {})),
            sim=dict(raw.get("sim", {})),
            hardware=dict(raw.get("hardware", {})),
            perturbations=pert or DEFAULT_PERTURBATIONS,
            agnostic=bool(raw.get("agnostic", False)),
            reference_nm=float(raw.get("reference_nm", 100.0)),
            plant_modes=tuple(dict(m) for m in raw.get("plant_modes", [])),
        )

    @property
    def axis(self) -> str:
        """The axis the PID closes (the session's pid_axis)."""

        return self.session.servo_axis

    @property
    def axis_index(self) -> int:
        names = [a.name for a in self.session.rig.axes][:3]
        return names.index(self.axis)

    @property
    def rig_gains(self) -> dict[str, float]:
        pid = self.session.rig.require_pid()
        return {k: float(v) for k, v in pid.all_gains().items()}

    def space(self) -> GainSpace:
        spec = dict(self.space_spec)
        if self.agnostic:
            spec.setdefault("range", "device")
        return space_from(self.rig_gains, spec)

    def item(self, name: str) -> Item:
        return next(i for i in self.session.items if i.name == name)

    def limit_nm(self, item: Item) -> float:
        g = {**DEFAULT_GUARD["servo"], **item.guard}
        return float(g["max_error_um"]) * 1000.0


@dataclass
class CaseScore:
    item: str
    case: str
    role: str
    metrics: dict[str, float]
    tripped_at: float | None  # fraction of the table reached, None = no trip


@dataclass
class Score:
    total: float
    terms: dict[str, float]
    cases: list[CaseScore] = field(default_factory=lambda: [])
    sensitivity: dict[str, tuple[float, float]] = field(default_factory=lambda: {})
    trips: list[str] = field(default_factory=lambda: [])

    def as_dict(self) -> dict[str, Any]:
        return {
            "total": self.total,
            "terms": self.terms,
            "trips": self.trips,
            "sensitivity": {k: list(v) for k, v in self.sensitivity.items()},
            "cases": [c.__dict__ for c in self.cases],
        }


STEP_TICKS = 6000  # the stability check: a 50 um move
SATURATED = 0.01  # fraction of the step's ticks on the output clamp
# Tick-to-tick output change (std, DAC counts) at the step's end: a stable
# loop at the rig gains shows ~1-5, a limit cycle hundreds to thousands.
CHATTER = 100.0


def _step_reference(start_nm: float) -> np.ndarray:
    n = STEP_TICKS
    t = np.clip((np.arange(n) - 1000) / 800.0, 0.0, 1.0)
    return np.round(start_nm + 50_000.0 * (10 * t**3 - 15 * t**4 + 6 * t**5))


class Evaluator:
    """
    Scores gain sets for one TuneConfig. Picklable (the cases are rebuilt
    in each process). The rig gains' metrics are the baseline: simulated,
    or measured on the stage where use_baseline() gave them.
    """

    def __init__(self, cfg: TuneConfig):
        self.cfg = cfg
        names = [a.name for a in cfg.session.rig.axes][:3]
        self.model = (
            StageModel.load(cfg.plant)
            .with_modes(cfg.plant_modes, names)
            .for_axis(cfg.axis_index)
        )
        # Perturbations that change this model (a measured-mode one is
        # nothing without measured modes).
        measured = bool(self.model.info.get("measured_modes"))
        self.perturbations = tuple(
            p for p in cfg.perturbations if p.measured_residue == 1.0 or measured
        )
        self.cases: list[tuple[str, Item, Case]] = []
        for role in cfg.objective.roles():
            for name in cfg.roles[role]:
                item = cfg.item(name)
                for case in item_cases(cfg.session, item):
                    self.cases.append((role, item, case))
        if not self.cases:
            raise ValueError(
                f"objective {cfg.objective.preset!r} needs references in "
                f"{list(cfg.objective.roles())}"
            )
        self.baseline: dict[str, float] = {}
        if not cfg.agnostic:
            base = self.metrics(cfg.rig_gains)
            for c in base.cases:
                for k, v in c.metrics.items():
                    self.baseline[f"{c.item}/{c.case}/{k}"] = max(abs(v), 1e-9)
        self.sim_baseline = dict(self.baseline)
        self.measured: dict[str, float] = {}

    def use_baseline(self, measured: dict[str, float]) -> None:
        """
        Replace simulated baseline metrics with the rig gains' measured ones
        ('item/case/metric' keys, as tune hw's baseline.json). The sim has no
        disturbance, so its noise-floor metrics (a drive's window std, a
        hold's RMS) are far below the stage's: dividing stage metrics by them
        overweights exactly the terms no gain set can fix.
        """

        unknown = sorted(set(measured) - set(self.baseline))
        if unknown:
            raise ValueError(f"baseline: metrics this objective lacks: {unknown}")
        for k, v in measured.items():
            self.baseline[k] = max(abs(float(v)), 1e-9)
        self.measured = {k: float(v) for k, v in measured.items()}

    def table_nm(self, case: Case) -> np.ndarray:
        start = self.cfg.rest_counts * 0.256
        return np.round(start + case.motion_um[:, self.cfg.axis_index] * 1000.0)

    def _case(self, gains: dict[str, float], role: str, item: Item, case: Case):
        sp = self.table_nm(case)
        sim = simulate_pid(self.model, gains, sp, self.cfg.rest_counts)
        e = sim.error_nm
        limit = self.cfg.limit_nm(item)
        over = np.flatnonzero(np.abs(e) > limit)
        tripped = float(over[0]) / len(e) if len(over) else None
        rows = np.arange(case.scored.start, min(case.scored.stop, len(e)))
        es = e[rows]
        m: dict[str, float] = {
            "rms": float(np.sqrt(np.mean(es**2))),
            "p99": float(np.percentile(np.abs(es), 99)),
            "max": float(np.abs(e).max()),
        }
        if item.kind == "drive" and item.drive is not None:
            err = following_error(
                sim.setpoint_nm, sim.position_counts, 10_000.0, self.cfg.axis,
                nm_per_setpoint=1.0, nm_per_count=0.256,
            )  # fmt: skip
            d = drive_metrics(err, item.drive.window)
            m["window_std"] = float(d["window std"])
            m["run_rms"] = float(d["run RMS"])
            leads = [abs(v) for k, v in d.items() if k.startswith("lead moving")]
            m["lead"] = float(np.mean(leads)) if leads else 0.0
        return CaseScore(item.name, case.name, role, m, tripped)

    def unstable(self, gains: dict[str, float], p: Perturbation) -> str | None:
        # The linear loop's poles first: exact for a mode that grows too
        # slowly for the step to see (y's 122 Hz at +0.09/s, 2026-12-15).
        rate, hz = closed_loop_growth(self.model, gains, p)
        if rate >= 0.0:
            return f"growing {hz:.0f} Hz mode (+{rate:.2g}/s)"
        sp = _step_reference(self.cfg.rest_counts * 0.256)
        sim = simulate_pid(p.model(self.model), gains, sp, self.cfg.rest_counts)
        e, u = sim.error_nm, sim.output
        limit = float(gains.get("MAX_OUTPUT_I", 3932))
        if np.abs(e).max() > 20_000:
            return "runaway"
        if np.mean(np.abs(u) >= limit) > SATURATED:
            return "output saturated"
        if np.diff(u)[-1000:].std() > CHATTER:
            return "output chatter"
        return None

    def metrics(self, gains: dict[str, float]) -> Score:
        cases = [self._case(gains, r, i, c) for r, i, c in self.cases]
        return Score(0.0, {}, cases)

    def __call__(self, gains: dict[str, float]) -> Score:
        return self.combine(gains, self.metrics(gains).cases)

    def combine(self, gains: dict[str, float], cases: list[CaseScore]) -> Score:
        """
        The score of 'gains' given its per-case metrics: simulated (here) or
        measured on the stage (tune.hardware), always relative to the rig
        gains' simulated metrics so the two compare directly. Sensitivity and
        stability come from the model either way.
        """

        cfg = self.cfg
        w = cfg.objective.weights
        floor = cfg.objective.floor_nm
        score = Score(0.0, {}, list(cases))
        b = self.baseline

        def log_ratio(
            c: CaseScore, parts: dict[str, float], ref: float | None
        ) -> float:
            """Weighted mean of ln((m + floor) / (ref + floor)) over parts."""

            total = 0.0
            for k, wk in parts.items():
                if ref is not None:
                    r = ref
                else:
                    r = b.get(f"{c.item}/{c.case}/{k}", cfg.reference_nm)
                total += wk * np.log((abs(c.metrics[k]) + floor) / (r + floor))
            return total / sum(parts.values())

        track: list[float] = []
        trip: list[float] = []
        for c in score.cases:
            if c.role == "tracking":
                if "window_std" in c.metrics:
                    parts = {"window_std": 1.0, "run_rms": 1.0, "lead": 0.5}
                else:
                    parts = {"rms": 1.0, "p99": 1.0}
                track.append(log_ratio(c, parts, None))
            else:
                limit = cfg.limit_nm(cfg.item(c.item))
                trip.append(log_ratio(c, {"max": 1.0, "rms": 1.0}, limit))
            if c.tripped_at is not None:
                score.trips.append(f"{c.item}/{c.case} at {c.tripped_at:.0%}")
        excess = 0.0
        for p in (NOMINAL, *self.perturbations):
            db, hz = peak_db(self.model, gains, p)
            score.sensitivity[p.label] = (db, hz)
            excess = max(excess, db - cfg.objective.ceiling_db)
        lt = float(np.mean(track)) if track else 0.0
        lp = float(np.mean(trip)) if trip else 0.0
        terms = {
            "tracking": float(np.exp(lt)),  # x the rig gains
            "tripping": float(np.exp(lp)),  # x the trip limit
            "sensitivity_excess_db": max(excess, 0.0),
        }
        wt = w["tracking"] if track else 0.0
        wp = w["tripping"] if trip else 0.0
        total = float(np.exp((wt * lt + wp * lp) / (wt + wp))) if wt + wp else 1.0
        total *= 2.0 ** (w["sensitivity"] * terms["sensitivity_excess_db"] / 3.0)
        # Stability, on the nominal and every perturbed plant (whatever the
        # weights: a safety check, not a preference): a short move must stay
        # bounded, and the output must neither sit on its clamp nor chatter
        # (a limit cycle there never reaches the error limit).
        for p in (NOMINAL, *self.perturbations):
            why = self.unstable(gains, p)
            if why:
                score.trips.append(f"{why} on {p.label}")
        if score.trips:
            reached = [c.tripped_at for c in score.cases if c.tripped_at is not None]
            survived = float(
                np.mean([*reached, *([1.0] * (len(score.cases) - len(reached)))])
            )
            total += TRIP_SCORE * (2.0 - survived)
        score.total = float(total)
        score.terms = terms
        return score


__all__ = [
    "PRESETS",
    "TRIP_SCORE",
    "CaseScore",
    "Evaluator",
    "Objective",
    "Score",
    "TuneConfig",
]
