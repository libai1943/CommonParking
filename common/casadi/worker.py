"""Numerical job interface for the MATLAB planners. One job, one process."""
import importlib.util
import itertools
import json
import math
import os
from pathlib import Path
import runpy
import sys
import time

START = time.monotonic()
ROOT = Path(__file__).resolve().parents[2]
DLL_HANDLES = []


def load_solver():
    """Load the selected interpreter's CasADi and HSL, without changing MATLAB."""
    global ca, np
    spec = importlib.util.find_spec("casadi")
    if spec is None:
        raise RuntimeError("The selected Python interpreter does not have CasADi")
    package = Path(spec.origin).resolve().parent
    hsl = Path(os.environ["COMMONPARKING_HSL"]).resolve(strict=True)
    deps = [s for s in os.getenv("COMMONPARKING_HSL_DEPS", "").split(os.pathsep) if s]
    directories = [package, *(Path(s).resolve(strict=True) for s in deps), hsl.parent]
    os.environ["PATH"] = os.pathsep.join(map(str, directories)) + os.pathsep + os.environ.get("PATH", "")
    if os.name == "nt":
        DLL_HANDLES.extend(os.add_dll_directory(str(d)) for d in directories)
        os.chdir(package)
    import casadi as ca
    import numpy as np
    ca.load_nlpsol("ipopt")
    return str(hsl)


def sequence(x):
    return x if isinstance(x, list) else [x]


def decode(field):
    """Expand a scalar, a labeled dense tensor, or a sparse index/value table."""
    if not isinstance(field, dict):
        if not math.isfinite(field):
            raise ValueError("Nonfinite scalar")
        return field
    if "keys" in field:
        rows = np.asarray(field["keys"], dtype=int).reshape(-1, int(field["rank"]))
        keys = list(map(tuple, rows.tolist()))
        if len(set(keys)) != len(keys):
            raise ValueError("Duplicate sparse index")
        if "values" not in field:
            return keys
    else:
        origin, shape = map(sequence, [field["origin"], field["shape"]])
        axes = [range(int(a), int(a) + int(n)) for a, n in zip(origin, shape)]
        keys = (key[::-1] for key in itertools.product(*axes[::-1]))
    values = sequence(field["values"])
    result = dict(zip(keys, values, strict=True))
    if not all(map(math.isfinite, result.values())):
        raise ValueError("Nonfinite tensor value")
    return result


def decode_fields(fields):
    return {key: decode(value) for key, value in fields.items()}


def solver_status(stats):
    """Keep the original IPOPT return string together with the numeric category."""
    status = stats["return_status"]
    success = bool(stats["success"]) and status in {"Solve_Succeeded", "Solved_To_Acceptable_Level"}
    codes = {"Maximum_Iterations_Exceeded": 400, "Maximum_CpuTime_Exceeded": 401,
             "Maximum_WallTime_Exceeded": 401, "Infeasible_Problem_Detected": 200,
             "Diverging_Iterates": 300, "Restoration_Failed": 500}
    code = 0 if success else codes.get(status, 599)
    return dict(success=success, code=code, status=status, iterations=int(stats["iter_count"]))


def write_status(path, info):
    if info["success"]:
        result = "solved"
        text = "Optimal solution" if info["status"] == "Solve_Succeeded" else "Acceptable solution"
    else:
        result, text = "failed", "Optimization stopped"
    path.write_text(f"{info['code']}\n{result}\n{text} ({info['status']})\n", encoding="ascii")


def output_table(spec, values):
    """Result columns use the model's ascending index order, last index fastest."""
    columns = []
    for key in spec.split():
        if key == "@t":
            columns.append(np.linspace(0, values["tf"], len(values["x"])))
        elif key == "@payoff":
            columns.extend(np.array(list(values["payoff"].values())).reshape(3, 3).T)
        elif key == "@labels":
            columns.extend(np.array(list(values["lambda"])).reshape(-1, 2).T)
        else:
            field = values[key.rstrip("'")]
            if isinstance(field, dict):
                if key.endswith("'"):
                    field = [field[k] for k in sorted(field, key=lambda a: a[::-1])]
                else:
                    field = list(field.values())
            columns.append(np.atleast_1d(field))
    return np.column_stack(columns)


def main(path):
    path = path.resolve(strict=True)
    folder = path.parent
    job = json.loads(path.read_text(encoding="utf-8-sig"))
    hsl = load_solver()
    planner, name, stage = job["planner"], job["model"], job["stage"]
    if not planner.isidentifier() or not name.isidentifier():
        raise ValueError("Invalid planner/model name")
    source = ROOT / "planners" / planner / (name + "_nlp.py")
    build = runpy.run_path(str(source))["build"]
    data, initial = map(decode_fields, (job["data"], job["initial"]))
    if stage.get("load"):
        previous = json.loads((folder / (stage["load"] + ".json")).read_text())
        initial.update(decode_fields(previous))
    import extra
    if planner == "BOMP":
        initial = extra.seed_bomp(data, initial)
    elif planner == "HyperplaneOCP":
        initial = extra.seed_hyperplane(data, initial)
    deadline = START + float(job["wall"])
    variables = []

    def solve(params, init):
        model = build(params, init)
        variables[:] = model.decisions.keys()
        opts = dict(job["options"], linear_solver="ma57", hsllib=hsl, option_file_name="")
        opts["max_wall_time"] = max(.001, deadline - time.monotonic() - .2)
        print(f"{planner}/{name} {params.get('_objective', '')} IPOPT settings: {opts}", flush=True)
        solver = ca.nlpsol("parking", "ipopt", model.nlp,
                           {"ipopt": opts, "print_time": False, "error_on_fail": False})
        solution = solver(**model.args)
        info = solver_status(solver.stats())
        print("Native status:", info, flush=True)
        return model.values(solution["x"]), info

    values, info = solve(data, initial)
    write_status(folder / (stage.get("status", "status") + ".txt"), info)
    if not values:
        return
    if stage.get("save"):
        saved = {}
        for key in variables:
            value = values[key]
            if isinstance(value, dict):
                rank = len(next(iter(value))) if value else 1
                value = dict(rank=rank, keys=list(value), values=list(value.values()))
            saved[key] = value
        (folder / (stage["save"] + ".json")).write_text(json.dumps(saved, allow_nan=False))
    for label, spec in job["outputs"].items():
        table = output_table(spec, values)
        if not np.all(np.isfinite(table)):
            raise ValueError(f"{label}: nonfinite solver output")
        np.savetxt(folder / (label + ".txt"), table, fmt="%.17g")


if __name__ == "__main__":
    main(Path(sys.argv[1]))
