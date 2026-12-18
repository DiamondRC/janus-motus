"""
TuRBO-1 Bayesian optimisation over the unit cube.

Ported from bayesian_pid (optimiser.py, utils.py, validation.py; Apache-2.0,
commit b07337f), which janus replaces. Kept from it: the trust region and its
success/failure rules, LogEI inside the region, the log10-and-standardise
objective transform, the Matern-5/2 ARD GP with an Adam fallback, the warm
start that never draws from the full space, the restart policies, and one
torch thread per process so a seeded run replays exactly. Changed: the
objective is any 'f(x_unit) -> float' (the caller maps to gains and scores);
the GP's observation noise can be learned (hardware is not deterministic);
prior evaluations can seed the first region (resume); every evaluation is
reported to 'on_eval' as it happens.

torch, botorch and gpytorch are the 'tune' extra: imported here only.
"""

from __future__ import annotations

import math
import random
from collections.abc import Callable, Generator, Sequence
from contextlib import contextmanager
from dataclasses import dataclass, field
from typing import Any

import numpy as np
import torch

# Threads torch may use in a BO loop: 1, for reproducibility. BLAS sums a
# reduction's partials in a thread-dependent order, the GP fit moves a few
# ULPs, and because every candidate comes from a GP fitted to all earlier
# ones the difference compounds (bayesian_pid traced 1e-13 -> 1e-2 in 13
# iterations). Parallelise over processes (seeds) instead.
DEFAULT_THREADS = 1


@contextmanager
def thread_limit(n: int | None) -> Generator[None]:
    if n is None:
        yield
        return
    previous = torch.get_num_threads()
    torch.set_num_threads(n)
    try:
        yield
    finally:
        torch.set_num_threads(previous)


def set_seed(seed: int) -> None:
    random.seed(seed)
    np.random.seed(seed)
    torch.manual_seed(seed)  # pyright: ignore[reportUnknownMemberType]


@dataclass
class TurboState:
    dim: int
    length: float = 0.8
    length_min: float = 0.5**7
    length_max: float = 1.6
    failure_counter: int = 0
    failure_tolerance: int = -1
    success_counter: int = 0
    success_tolerance: int = 5
    best_value: float = float("inf")
    restart_triggered: bool = False

    def __post_init__(self) -> None:
        self.failure_tolerance = math.ceil(max(4.0, float(self.dim)))

    def update(self, y: float) -> None:
        """Grow, shrink or flag a restart after one evaluation."""

        tol = 1e-3 * max(1.0, abs(self.best_value))
        if y < self.best_value - tol:
            self.success_counter += 1
            self.failure_counter = 0
        else:
            self.success_counter = 0
            self.failure_counter += 1
        if self.success_counter == self.success_tolerance:
            self.length = min(2.0 * self.length, self.length_max)
            self.success_counter = 0
        elif self.failure_counter == self.failure_tolerance:
            self.length /= 2.0
            self.failure_counter = 0
        self.best_value = min(self.best_value, y)
        if self.length < self.length_min:
            self.restart_triggered = True


def fit_gp(
    x: torch.Tensor, y: torch.Tensor, noise: str = "fixed", floor: float = 1e-12
) -> tuple[Any, torch.Tensor]:
    """
    The GP on log10(y), standardised. 'noise': "fixed" keeps observation
    noise for conditioning only (a deterministic simulator); "learned" lets
    the fit find it (hardware).
    """

    import gpytorch
    from botorch.fit import fit_gpytorch_mll  # pyright: ignore
    from botorch.models import SingleTaskGP
    from gpytorch.constraints import Interval
    from gpytorch.kernels import MaternKernel, ScaleKernel
    from gpytorch.likelihoods import GaussianLikelihood
    from gpytorch.mlls import ExactMarginalLogLikelihood

    ylog = torch.log10(y.clamp_min(floor))
    ys = (ylog - ylog.mean()) / ylog.std(correction=0).clamp_min(1e-8)
    if noise == "fixed":
        likelihood = GaussianLikelihood(noise_constraint=Interval(1e-8, 1e-4))
    elif noise == "learned":
        likelihood = GaussianLikelihood(noise_constraint=Interval(1e-6, 1.0))
    else:
        raise ValueError(f"noise must be 'fixed' or 'learned', not {noise!r}")
    gp = SingleTaskGP(
        train_X=x,
        train_Y=ys,
        covar_module=ScaleKernel(
            MaternKernel(
                nu=2.5,
                ard_num_dims=x.shape[1],
                lengthscale_constraint=Interval(0.005, 4.0),
            )
        ),
        likelihood=likelihood,
        outcome_transform=None,  # standardised above, once
    )
    mll = ExactMarginalLogLikelihood(gp.likelihood, gp)
    try:
        fit_gpytorch_mll(mll)
    except Exception:  # L-BFGS-B failed: Adam, as bayesian_pid did
        mll.train()
        opt = torch.optim.Adam(gp.parameters(), lr=0.05)
        for _ in range(100):
            opt.zero_grad()
            with (
                gpytorch.settings.cholesky_max_tries(15),
                gpytorch.settings.cholesky_jitter(1e-3),
            ):
                loss = -mll(gp(*gp.train_inputs), gp.train_targets).sum()
                loss.backward()
            opt.step()  # pyright: ignore[reportUnknownMemberType]
        mll.eval()
    return gp, ys


def select_warm_start(
    x_unit: Sequence[np.ndarray], y: Sequence[float], k: int = 1, sep: float = 0.05
) -> np.ndarray:
    """
    k good, well-separated evaluated points (best first, skipping any within
    'sep' of one chosen; topped up best-first if too few). [k, dim].
    """

    order = np.argsort(np.asarray(y))
    chosen: list[int] = []
    for i in order:
        if all(np.linalg.norm(x_unit[i] - x_unit[c]) >= sep for c in chosen):
            chosen.append(int(i))
        if len(chosen) == k:
            break
    for i in order:
        if len(chosen) == k:
            break
        if int(i) not in chosen:
            chosen.append(int(i))
    return np.stack([np.asarray(x_unit[i]) for i in chosen])


def warm_design(
    warm: np.ndarray, n: int, radius: float, rng: np.random.Generator
) -> np.ndarray:
    """
    n points from the warm-start region only: the points themselves, then
    uniform perturbations within 'radius', clipped to the cube. Never a draw
    over the full space (on hardware that would be unvetted gains).
    """

    if n <= len(warm):
        return warm[:n]
    extra = n - len(warm)
    base = warm[np.arange(extra) % len(warm)]
    noise = rng.uniform(-radius, radius, base.shape)
    return np.concatenate([warm, np.clip(base + noise, 0.0, 1.0)])


@dataclass
class Evaluation:
    index: int
    x_unit: np.ndarray
    y: float
    restart: int
    phase: str  # "prior", "init" or "bo"
    tr_length: float | None = None


@dataclass
class Result:
    evaluations: list[Evaluation] = field(default_factory=lambda: [])

    @property
    def best(self) -> Evaluation:
        return min(self.evaluations, key=lambda e: e.y)

    def best_curve(self) -> np.ndarray:
        return np.minimum.accumulate([e.y for e in self.evaluations])


def optimise(
    f: Callable[[np.ndarray], float],
    dim: int,
    budget: int,
    seed: int = 1,
    n_init: int = 10,
    warm_start: np.ndarray | None = None,
    restart_policy: str = "warm_region",
    warm_radius: float = 0.2,
    noise: str = "fixed",
    prior: Sequence[tuple[np.ndarray, float]] = (),
    on_eval: Callable[[Evaluation], None] | None = None,
    threads: int | None = DEFAULT_THREADS,
    length: float = 0.8,
    length_max: float = 1.6,
    pool: np.ndarray | None = None,
) -> Result:
    """
    Minimise f over [0, 1]^dim with TuRBO-1 (q = 1) for 'budget' evaluations
    (prior ones included).

    Without 'warm_start' each restart opens with a scrambled Sobol design of
    n_init over the whole cube: simulation only. With it, designs come from
    the warm-start region only, and a trust-region collapse either re-seeds
    there ("warm_region") or ends the run ("stop"). 'prior' (x_unit, y)
    pairs join the first region's data without being evaluated again.
    'length' / 'length_max': the trust region's starting and largest edge in
    the cube (TuRBO's 0.8 / 1.6); small on hardware, so each step from the
    incumbent stays small.

    'pool' [m, dim]: candidate starting points (a map's feasible ones,
    tune.screen). Each restart's design is drawn from it, in a seeded random
    order without repeats, before any Sobol point: the GP starts where the
    objective is informative instead of on a plateau of trips.
    """

    if restart_policy not in ("warm_region", "stop"):
        raise ValueError(f"unknown restart_policy {restart_policy!r}")
    with thread_limit(threads):
        return _optimise(
            f, dim, budget, seed, n_init, warm_start, restart_policy,
            warm_radius, noise, prior, on_eval, length, length_max, pool,
        )  # fmt: skip


def _optimise(
    f: Callable[[np.ndarray], float],
    dim: int,
    budget: int,
    seed: int,
    n_init: int,
    warm_start: np.ndarray | None,
    restart_policy: str,
    warm_radius: float,
    noise: str,
    prior: Sequence[tuple[np.ndarray, float]],
    on_eval: Callable[[Evaluation], None] | None,
    length: float,
    length_max: float,
    pool: np.ndarray | None = None,
) -> Result:
    from botorch.acquisition import LogExpectedImprovement  # pyright: ignore
    from botorch.optim import optimize_acqf  # pyright: ignore
    from torch.quasirandom import SobolEngine

    set_seed(seed)
    rng = np.random.default_rng(seed)
    result = Result()
    restart = 0

    def record(x: np.ndarray, y: float, phase: str, length: float | None) -> None:
        e = Evaluation(len(result.evaluations), x.copy(), y, restart, phase, length)
        result.evaluations.append(e)
        if on_eval is not None:
            on_eval(e)

    pending_prior = list(prior)
    queue: list[np.ndarray] = []
    if pool is not None and len(pool):
        pool = np.asarray(pool, float)
        if pool.ndim != 2 or pool.shape[1] != dim:
            raise ValueError(f"pool must be [m, {dim}], not {list(pool.shape)}")
        queue = [pool[i] for i in rng.permutation(len(pool))]
    while len(result.evaluations) < budget:
        restart += 1
        if warm_start is not None and restart > 1 and restart_policy == "stop":
            break
        xs: list[np.ndarray] = []
        ys: list[float] = []
        for x, y in pending_prior:
            record(np.asarray(x, float), float(y), "prior", None)
            xs.append(np.asarray(x, float))
            ys.append(float(y))
        pending_prior = []
        left = budget - len(result.evaluations)
        n = max(0, min(n_init - len(xs), left))
        if warm_start is not None:
            n = min(max(n, len(warm_start)), left)
            design = warm_design(np.asarray(warm_start, float), n, warm_radius, rng)
        else:
            take, queue = queue[:n], queue[n:]
            design = np.reshape(take, (-1, dim))
            if n > len(take):  # SobolEngine.draw(0) raises
                sobol = SobolEngine(dimension=dim, scramble=True, seed=seed + restart)
                rest = sobol.draw(n - len(take)).to(torch.double).numpy()
                design = np.concatenate([design, rest])
        for x in design:
            y = float(f(x))
            record(x, y, "init", None)
            xs.append(x)
            ys.append(y)
        if not xs:
            break
        state = TurboState(
            dim=dim, length=length, length_max=length_max, best_value=min(ys)
        )
        while not state.restart_triggered and len(result.evaluations) < budget:
            tx = torch.tensor(np.stack(xs), dtype=torch.double)
            ty = torch.tensor(ys, dtype=torch.double).unsqueeze(-1)
            gp, ystd = fit_gp(tx, ty, noise)
            centre = tx[ystd.argmin()]
            w = gp.covar_module.base_kernel.lengthscale.squeeze().detach()
            w = w.reshape(-1)
            w = w / w.mean()
            w = w / torch.prod(w.pow(1.0 / len(w)))
            lo = torch.clamp(centre - w * state.length / 2, 0.0, 1.0)
            hi = torch.clamp(centre + w * state.length / 2, 0.0, 1.0)
            acq = LogExpectedImprovement(model=gp, best_f=ystd.min(), maximize=False)
            cand, _ = optimize_acqf(
                acq_function=acq,
                bounds=torch.stack([lo, hi]),
                q=1,
                num_restarts=20,
                raw_samples=512,
            )
            x = cand.detach().numpy().reshape(-1)
            y = float(f(x))
            state.update(y)
            record(x, y, "bo", state.length)
            xs.append(x)
            ys.append(y)
    return result


__all__ = [
    "DEFAULT_THREADS",
    "Evaluation",
    "Result",
    "TurboState",
    "fit_gp",
    "optimise",
    "select_warm_start",
    "warm_design",
]
