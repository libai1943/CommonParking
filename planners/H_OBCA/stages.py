"""Fit dual multipliers at fixed poses before solving the joint NLP."""


def seed(initial, dual_values):
    return {**initial, "lambda": dual_values["lambda"], "mu": dual_values["mu"]}


def run(dual_data, dual_initial, data, initial, solve_dual, solve):
    dual, aux = solve_dual(dual_data, dual_initial)
    if not aux["success"]:
        return {}, dict(aux, dual_initialization=aux)
    values, info = solve(data, seed(initial, dual))
    return values, dict(info, dual_initialization=aux)
