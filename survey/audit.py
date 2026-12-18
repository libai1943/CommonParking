"""Reproduce the survey table and coverage counts using only the standard library."""
from argparse import ArgumentParser
from collections import defaultdict
import json
from math import isclose, isfinite
from pathlib import Path
from statistics import fmean, median

ROOT = Path(__file__).resolve().parent
CASES = range(1, 13)
METRICS = (
    "execution_s", "smoothness_cost", "loss_percent", "gear_changes",
    "closed_collision_penalty", "tracking_penalty",
    "terminal_position_penalty", "terminal_heading_penalty",
)
COMPARISONS = ("execution_s", "smoothness_cost", "loss_percent")


def read(path):
    return json.loads((ROOT / path).read_bytes())


def check(test, context):
    if not test:
        raise ValueError(context)


def equal(x, y, context):
    check(isfinite(x) and isfinite(y) and isclose(x, y, rel_tol=1e-9, abs_tol=1e-6),
          (context, x, y))


def eligible(r):
    return r["success"] and not r["closed_hit_count"] and not r["progress_stalled"]


def check_run(r, key):
    """Check the published components independently of the scoring engine."""
    for name in ("solver_stage_s", "seed_search_s", "guidance_s", "planning_s"):
        check(isfinite(r[name]) and r[name] >= 0, (key, name))
    equal(r["planning_s"], r["solver_stage_s"] + r["seed_search_s"] + r["guidance_s"], key)
    check((r["guidance_s"] > 0) == (r["planner"] == "HJBA"), (key, "guidance"))
    if not r["success"]:
        check("total_cost" not in r and "loss_percent" not in r, (key, "unaccepted score"))
        return
    check(type(r.get("progress_stalled")) is bool, (key, "missing progress_stalled"))
    check(r["solver_stage_s"] <= 100 and not r["open_hit_count"], (key, "admission"))
    check(max(abs(r[k]) for k in ("initial_steering_rad", "initial_speed_mps")) <= 1e-6,
          (key, "initial state"))
    check(abs(r["final_speed_mps"]) <= 1e-8, (key, "stop"))
    check(0 <= r["closed_hit_count"] <= r["closed_frame_count"] and
          r["closed_frame_count"] > 0, (key, "contact counts"))
    q = r["closed_hit_count"] / r["closed_frame_count"]
    contact = 10000 * int(q > 0) + 1000 * q
    effort = r["effort_integral"] + r["steering_integral"] + 5 * r["gear_changes"]
    fraction = r["projected_uncompleted_fraction"]
    check(0 <= fraction <= 1, (key, "remaining distance"))
    tracking = 1e4 * (r["tracking_absolute_area_m2"] + r["tracking_mean_squared_pose_gap"])
    tracking *= 1 + 1e4 * fraction**2
    terms = {
        "tf_cost": 100 * r["execution_s"],
        "smoothness_cost": effort,
        "closed_collision_penalty": contact,
        "tracking_penalty": tracking,
        "terminal_position_penalty": 1e4 * (abs(r["terminal_dx_m"]) + abs(r["terminal_dy_m"])),
        "terminal_heading_penalty": 1e4 * abs(r["terminal_heading_error_rad"]),
    }
    for name, value in terms.items():
        check(value >= 0, (key, name))
        equal(value, r[name], (key, name))
    equal(sum(terms.values()), r["total_cost"], (key, "cost"))


def compute(rows, methods, roster):
    published = {m["planner"]: m for m in methods}
    check(len(published) == len(methods) == 43 and len(roster) == 30, "method count")
    check(set(roster) == {p for p, m in published.items() if m["in_narrative"]}, "roster")
    for p, entry in roster.items():
        check(entry["family"] == published[p]["category"] and
              entry["repetitions"] == published[p]["trials"], (p, "metadata"))
    expected = {(p, i, t) for p, m in published.items() for i in CASES
                for t in range(1, m["trials"] + 1)}
    check(len(expected) == len(rows) == 5736, "trial count")
    groups = defaultdict(list)
    minima = {}
    for r in rows:
        p, i, t = key = r["planner"], r["case_id"], r["trial"]
        check(key in expected, (key, "extra or duplicate trial"))
        expected.remove(key)
        check_run(r, key)
        if eligible(r):
            minima[i] = min(minima.get(i, float("inf")), r["total_cost"])
        if p in roster:
            groups[p, i].append(r)
    check(not expected and set(minima) == set(CASES), "missing trial or baseline")
    for r in rows:
        if not r["success"]:
            continue
        base = minima[r["case_id"]]
        check(base > 0, "nonpositive baseline")
        charge = r["closed_collision_penalty"]
        loss = 100 * (max(r["total_cost"] - charge - base, 0) + charge) / base
        equal(loss, r["loss_percent"], (r["planner"], r["case_id"], r["trial"], "loss"))
        check(not r["progress_stalled"] or r["loss_percent"] > 1e-10,
              (r["planner"], r["case_id"], r["trial"], "early stop with zero loss"))

    cases, table = {}, {}
    for p in roster:
        task = cases[p] = {}
        calls = []
        for i in CASES:
            g = groups[p, i]
            calls.extend(g)
            admitted = [r for r in g if r["success"]]
            clear = [r for r in admitted if not r["closed_hit_count"]]
            finished = [r for r in clear if eligible(r)]
            a = dict(solved=len(admitted), clear=len(clear), completed_clear=len(finished),
                     stalled=sum(r["progress_stalled"] for r in admitted),
                     seconds=fmean(r["planning_s"] for r in g))
            if admitted:
                a.update({k: fmean(r[k] for r in admitted) for k in METRICS})
            if finished:
                a.update({"completed_clear_" + k: fmean(r[k] for r in finished)
                          for k in COMPARISONS})
            task[str(i)] = a
        solved = [a for a in task.values() if a["solved"]]
        table[p] = dict(
            calls=len(calls), valid=sum(a["solved"] for a in solved), tasks=len(solved),
            seconds=fmean(r["planning_s"] for r in calls),
            open_runs=sum(bool(r.get("open_hit_count")) for r in calls),
            closed_runs=sum(a["solved"] - a["clear"] for a in solved),
            stalled=sum(a["stalled"] for a in solved),
            completed_clear=sum(a["completed_clear"] for a in solved),
            **{k: fmean(a[k] for a in solved) if solved else None for k in METRICS})
    classes = {}
    for family in sorted({m["family"] for m in roster.values()}):
        names = [p for p in roster if roster[p]["family"] == family]
        complete = [p for p in names if table[p]["valid"] == table[p]["calls"]]
        clear = [p for p in complete if table[p]["completed_clear"] == table[p]["calls"]]
        classes[family] = dict(
            methods=names, complete=complete, all_clear=clear,
            all_clear_medians_s=[median(cases[p][str(i)]["execution_s"] for p in clear)
                                 for i in CASES] if clear else [])
    tally = lambda field: sum(a[field] for a in table.values())
    check(tally("calls") == 4188, "survey trial count")
    return dict(valid=tally("valid"), attempts=tally("calls"),
                with_contact=tally("closed_runs"), stalled=tally("stalled"),
                completed_clear=tally("completed_clear"),
                complete=sum(len(c["complete"]) for c in classes.values()),
                all_clear=sum(len(c["all_clear"]) for c in classes.values()),
                case_minima={str(i): minima[i] for i in CASES},
                table_II=table, case_means=cases, coverage=classes)


def compare(x, y, key="results"):
    if isinstance(x, dict):
        check(set(x) == set(y), (key, "fields"))
        for k in x:
            compare(x[k], y[k], f"{key}.{k}")
    elif isinstance(x, list):
        check(len(x) == len(y), (key, "length"))
        for i, (a, b) in enumerate(zip(x, y)):
            compare(a, b, f"{key}[{i}]")
    elif isinstance(x, float):
        equal(x, y, key)
    else:
        check(x == y, (key, x, y))


def audit():
    return compute(read("../results/trials400.json"), read("../results/methods.json"),
                   read("roster.json"))


if __name__ == "__main__":
    parser = ArgumentParser(description=__doc__)
    parser.add_argument("output", nargs="?", type=Path, help="Write a fresh summary to this file.")
    args = parser.parse_args()
    data = audit()
    if args.output:
        args.output.write_text(json.dumps(data, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    else:
        compare(data, read("results.json"))
        print("Verified trial keys, clock sums, costs, losses, coverage and table values.")
