"""Entry points for planner-specific initializations and nested solves.

The worker supplies solve(data, initial) -> (values, info) for one model.
Model-specific computations live with the corresponding planners.
"""
from functools import lru_cache
from pathlib import Path
from runpy import run_path


@lru_cache(maxsize=None)
def _hooks(planner):
    source = Path(__file__).resolve().parents[2] / "planners" / planner / "stages.py"
    return run_path(str(source))


def seed_hyperplane(data, initial):
    return _hooks("HyperplaneOCP")["seed"](data, initial)


def seed_bomp(data, initial):
    return _hooks("BOMP")["seed"](data, initial)


def seed_obca(initial, dual_values):
    return _hooks("H_OBCA")["seed"](initial, dual_values)


def solve_obca(dual_data, dual_initial, data, initial, solve_dual, solve):
    return _hooks("H_OBCA")["run"](dual_data, dual_initial, data, initial, solve_dual, solve)
