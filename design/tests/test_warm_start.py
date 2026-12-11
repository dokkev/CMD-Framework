"""More warm starts than half a population are thinned over the whole list, not cut at its head."""

from __future__ import annotations

import numpy as np
from pymoo.core.problem import ElementwiseProblem

from core.optimization.optimizer import OptimizerSettings, initial_population


class Box(ElementwiseProblem):
    def __init__(self) -> None:
        super().__init__(n_var=1, n_obj=1, xl=np.zeros(1), xu=np.full(1, 1000.0))


def test_a_warm_start_listed_last_still_enters_the_first_population():
    settings = OptimizerSettings("ga", 20, 1, 0, {})
    warm = np.arange(100.0).reshape(-1, 1)
    first = initial_population(Box(), warm, settings)[:10, 0]
    assert len(first) == 10 and first[0] == 0.0 and first[-1] == 99.0
    assert len(set(first)) == 10


def test_a_few_warm_starts_all_enter_in_order():
    settings = OptimizerSettings("ga", 20, 1, 0, {})
    warm = np.array([[3.0], [1.0], [2.0]])
    assert list(initial_population(Box(), warm, settings)[:3, 0]) == [3.0, 1.0, 2.0]
