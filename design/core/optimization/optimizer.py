"""The interface a multi-objective optimizer plugs into a study with.

An optimizer gets a :class:`~core.optimization.study.MechanismProblem` (integer
grid steps, objectives ``F`` and constraints ``G <= 0``) and its starting
population, and returns its final non-dominated designs; the study keeps the
feasible ones and re-evaluates them. The settings every optimizer reads
(population, generations, seed) are :class:`OptimizerSettings`; anything
particular to one algorithm goes in ``options``.

To add one (e.g. an MO-CMA-ES): subclass :class:`Optimizer` and list it in
:data:`OPTIMIZERS`.
"""

from __future__ import annotations

import importlib
import math
from abc import ABC, abstractmethod
from collections.abc import Mapping
from dataclasses import dataclass, field, fields, replace
from types import MappingProxyType
from typing import Any

import numpy as np


@dataclass(frozen=True)
class OptimizerSettings:
    algorithm: str = "nsga2"
    """Name of the optimizer (:data:`OPTIMIZERS`)."""
    population_size: int = 200
    generations: int = 200
    seed: int = 0
    options: Mapping[str, Any] = field(default_factory=dict)
    """Settings of this algorithm only, as its optimizer documents them."""

    def __post_init__(self) -> None:
        if self.algorithm not in OPTIMIZERS:
            raise ValueError(f"unknown optimizer {self.algorithm!r}; known: {sorted(OPTIMIZERS)}")
        for name in ("population_size", "generations"):
            if int(getattr(self, name)) < 1:
                raise ValueError(f"{name} must be at least 1")
        object.__setattr__(self, "options", MappingProxyType(dict(self.options)))

    def to_json(self) -> dict[str, Any]:
        return {f.name: getattr(self, f.name) for f in fields(self)} | {"options": dict(self.options)}


SETTING_NAMES = tuple(f.name for f in fields(OptimizerSettings))


def split_settings(values: Mapping[str, Any]) -> tuple[dict[str, Any], OptimizerSettings]:
    """Separate the optimizer settings from a config file's values.

    They are read from its ``optimizer`` table (or the top level); everything
    else is left for the mechanism's config.
    """

    values = dict(values)
    table = dict(values.pop("optimizer", None) or {})
    settings = {name: table.pop(name) for name in SETTING_NAMES if name in table}
    for name in SETTING_NAMES:
        if name in values:
            if name in settings:
                raise ValueError(f"optimizer setting {name!r} given twice")
            settings[name] = values.pop(name)
    if table:  # the rest of the table belongs to the mechanism (e.g. its objectives)
        values["optimizer"] = table
    return values, OptimizerSettings(**settings)


@dataclass(frozen=True)
class OptimizerResult:
    x: np.ndarray
    """Final non-dominated designs, in grid steps (one per row)."""
    evaluation_count: int


class Optimizer(ABC):
    name: str

    @abstractmethod
    def minimize(self, problem, initial: np.ndarray, settings: OptimizerSettings) -> OptimizerResult:
        """Minimize ``problem`` from the ``initial`` population (grid steps)."""


def initial_population(problem, warm_start: np.ndarray, settings: OptimizerSettings) -> np.ndarray:
    """The warm-start designs (at most half the population, so the rest still
    explores: more are thinned evenly over the whole list, so a start listed
    last is not dropped for the ones before it), then a Latin hypercube, all on
    the grid."""

    from pymoo.operators.sampling.lhs import LHS

    seeds = np.clip(np.asarray(warm_start).reshape(-1, problem.n_var), problem.xl, problem.xu)
    if len(seeds) > settings.population_size // 2:
        seeds = seeds[np.linspace(0, len(seeds) - 1, settings.population_size // 2).round().astype(int)]
    lhs = LHS().do(problem, settings.population_size - len(seeds),
                   random_state=np.random.default_rng(settings.seed)).get("X")
    return np.vstack((seeds, np.round(lhs)))


def reference_directions(n_obj: int, population_size: int) -> np.ndarray:
    """Das-Dennis directions with the most partitions whose count fits in the population."""

    from math import comb

    from pymoo.util.ref_dirs import get_reference_directions

    partitions = 1
    while comb(partitions + 1 + n_obj - 1, n_obj - 1) <= population_size:
        partitions += 1
    return get_reference_directions("das-dennis", n_obj, n_partitions=partitions)


def stalled_termination(generations: int, patience: int):
    """Stop at ``generations``, or sooner once the best feasible objective has
    not improved for ``patience`` generations (single objective). A run that
    has found no feasible design yet is never stopped for it. Up to the stop,
    the run is the one ``generations`` alone would give."""

    from pymoo.core.termination import Termination

    class Stalled(Termination):
        def __init__(self) -> None:
            super().__init__()
            self.best, self.since = math.inf, None

        def _update(self, algorithm) -> float:
            generation = int(algorithm.n_gen)
            value = math.inf
            optimum = algorithm.opt
            if optimum is not None and len(optimum):
                violation = np.asarray(optimum.get("CV"), dtype=float).reshape(-1)
                objectives = np.atleast_2d(optimum.get("F"))
                if violation.size and violation[0] <= 0.0:
                    value = float(objectives[0, 0])
            if value < self.best - 1e-12:
                self.best, self.since = value, generation
            waited = 0.0 if self.since is None else (generation - self.since) / patience
            return max(generation / generations, waited)

    return Stalled()


class PymooOptimizer(Optimizer):
    """A pymoo multi-objective algorithm with grid-rounding SBX and PM.

    ``options``: ``crossover_prob`` (0.9), ``crossover_eta`` (15),
    ``mutation_eta`` (20) and ``stall_generations`` (none: a single-objective
    run stops once its best has not improved for that many generations,
    :func:`stalled_termination`).
    """

    def __init__(self, name: str, algorithm: str, reference_directions: bool = False) -> None:
        self.name, self.algorithm = name, algorithm
        """``module:Class`` of the pymoo algorithm."""
        self.reference_directions = reference_directions
        """The algorithm takes reference directions (NSGA-III): Das-Dennis, as
        many as fit in the population."""

    def _algorithm(self, settings: OptimizerSettings, sampling: np.ndarray, n_obj: int = 2, **operators):
        module, kind = self.algorithm.split(":")
        kind = getattr(importlib.import_module(module), kind)
        if self.reference_directions:
            operators["ref_dirs"] = reference_directions(n_obj, settings.population_size)
        return kind(pop_size=settings.population_size, sampling=sampling, **operators)

    def minimize(self, problem, initial: np.ndarray, settings: OptimizerSettings) -> OptimizerResult:
        from pymoo.operators.crossover.sbx import SBX
        from pymoo.operators.mutation.pm import PM
        from pymoo.operators.repair.rounding import RoundingRepair
        from pymoo.optimize import minimize

        options = dict(settings.options)
        crossover = SBX(prob=options.pop("crossover_prob", 0.9), eta=options.pop("crossover_eta", 15),
                        vtype=float, repair=RoundingRepair())
        mutation = PM(eta=options.pop("mutation_eta", 20), vtype=float, repair=RoundingRepair())
        patience = options.pop("stall_generations", None)
        if options:
            raise ValueError(f"unknown {self.name} options {sorted(options)}")
        if patience is not None and (problem.n_obj != 1 or int(patience) < 1):
            raise ValueError("stall_generations needs one objective and a positive count")
        termination = (("n_gen", settings.generations) if patience is None
                       else stalled_termination(settings.generations, int(patience)))
        result = minimize(
            problem,
            self._algorithm(settings, initial, problem.n_obj, crossover=crossover, mutation=mutation),
            termination=termination,
            seed=settings.seed,
            verbose=False,
        )
        x = np.empty((0, problem.n_var)) if result.opt is None else np.atleast_2d(result.opt.get("X"))
        return OptimizerResult(x, int(result.algorithm.evaluator.n_eval))


OPTIMIZERS: dict[str, Optimizer] = {
    "ga": PymooOptimizer("ga", "pymoo.algorithms.soo.nonconvex.ga:GA"),  # single objective
    "nsga2": PymooOptimizer("nsga2", "pymoo.algorithms.moo.nsga2:NSGA2"),
    "smsemoa": PymooOptimizer("smsemoa", "pymoo.algorithms.moo.sms:SMSEMOA"),
    "agemoea": PymooOptimizer("agemoea", "pymoo.algorithms.moo.age:AGEMOEA"),  # needs numba
    "agemoea2": PymooOptimizer("agemoea2", "pymoo.algorithms.moo.age2:AGEMOEA2"),  # needs numba
    "spea2": PymooOptimizer("spea2", "pymoo.algorithms.moo.spea2:SPEA2"),
    "nsga3": PymooOptimizer("nsga3", "pymoo.algorithms.moo.nsga3:NSGA3", reference_directions=True),
}
"""Every optimizer, by the name configs use. ``ga`` is single-objective; the rest are multi-objective."""


def portfolio(settings: OptimizerSettings, algorithms, runs_per_algorithm: int = 1) -> list[OptimizerSettings]:
    """Complementary runs: each optimizer, ``runs_per_algorithm`` rounds, each
    run from its own seed (``settings.seed``, then the next ones). The seed sets
    the starting population, and runs from one population fill the same part
    of the front, whatever the optimizer."""

    if runs_per_algorithm < 1:
        raise ValueError("runs_per_algorithm must be at least 1")
    plan: list[OptimizerSettings] = []
    for _ in range(runs_per_algorithm):
        for algorithm in algorithms:
            plan.append(replace(settings, algorithm=algorithm, seed=settings.seed + len(plan)))
    return plan


def optimizer(name: str) -> Optimizer:
    if name not in OPTIMIZERS:
        raise ValueError(f"unknown optimizer {name!r}; known: {sorted(OPTIMIZERS)}")
    return OPTIMIZERS[name]


__all__ = [
    "OPTIMIZERS",
    "Optimizer",
    "OptimizerResult",
    "OptimizerSettings",
    "PymooOptimizer",
    "initial_population",
    "optimizer",
    "portfolio",
    "split_settings",
]
