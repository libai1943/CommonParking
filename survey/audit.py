"""Reproduce the survey table and coverage counts using only the standard library."""
from argparse import ArgumentParser
from collections import defaultdict
import json
from math import isclose, isfinite, pi
from pathlib import Path
from statistics import fmean, median

ROOT = Path(__file__).resolve().parent
CASES = range(1, 13)
TERMS = ("tf_cost", "smoothness_cost", "tracking_penalty",
         "terminal_position_penalty", "terminal_heading_penalty")
METRICS = ("execution_s", *TERMS, "total_cost", "loss_percent",
           "gear_changes", "effort_integral", "steering_integral")
BANNED_UNSCORED = {*METRICS, "terminal_dx_m", "terminal_dy_m", "terminal_heading_error_rad",
                   "tracking_absolute_area_m2", "tracking_mean_squared_pose_gap",
                   "tracking_completion_multiplier", "projected_uncompleted_fraction"}


def read(path):
    return json.loads((ROOT / path).read_bytes())


def check(test, context):
    if not test:
        raise ValueError(context)


def equal(x, y, context):
    check(isfinite(x) and isfinite(y) and isclose(x, y, rel_tol=1e-9, abs_tol=1e-6),
          (context, x, y))


def check_run(r, key):
    """Check both gates and recompute each published term for scored runs."""
    for name in ("solver_stage_s", "seed_search_s", "guidance_s", "planning_s"):
        check(isfinite(r[name]) and r[name] >= 0, (key, name))
    equal(r["planning_s"], r["solver_stage_s"] + r["seed_search_s"] + r["guidance_s"], key)
    check((r["guidance_s"] > 0) == (r["stage_kind"] == "guidance"), (key, "guidance"))
    check((r["seed_search_s"] > 0) == (r["stage_kind"] in ("hybrid_search","search")), (key, "search"))
    check(r["seed"] == 261210000 + 100 * r["case_id"] + r["trial"], (key, "seed"))
    check(type(r["success"]) is bool and type(r["scored"]) is bool, (key, "gates"))
    check(all(k in TERMS for k in r if k.endswith("_penalty")), (key, "unknown penalty"))
    if r["success"]:
        check(r["native_success"] is True, (key, "native status"))
        check(type(r["progress_stalled"]) is bool, (key, "progress"))
        check(max(r["solver_stage_s"], r["seed_search_s"], r["guidance_s"]) <= 100 and not r["open_hit_count"], (key, "admission"))
        check(type(r["closed_hit_count"]) is int and type(r["closed_frame_count"]) is int
              and 0 <= r["closed_hit_count"] <= r["closed_frame_count"]
              and r["closed_frame_count"] > 0, (key, "contact counts"))
        check(max(abs(r[k]) for k in ("initial_steering_rad", "initial_speed_mps")) <= 1e-6,
              (key, "departure"))
        check(abs(r["final_speed_mps"]) <= 1e-8, (key, "stop"))
    else:
        check(bool(r.get("failure_reason")), (key, "missing reason for rejection"))
    scored = r["success"] and r["closed_hit_count"] == 0
    check(scored == r["scored"], (key, "inconsistent scoring decision"))
    if not scored:
        check(BANNED_UNSCORED.isdisjoint(r), (key, "unscored result carries a score"))
        return
    check(r["execution_s"] > 0 and 0 <= r["terminal_heading_error_rad"] <= pi + 1e-9,
          (key, "execution or final heading"))
    check(type(r["gear_changes"]) is int and r["gear_changes"] >= 0, (key, "reversals"))
    for name in ("effort_integral", "steering_integral", "tracking_absolute_area_m2",
                 "tracking_mean_squared_pose_gap"):
        check(isfinite(r[name]) and r[name] >= 0, (key, name))
    effort = r["effort_integral"] + r["steering_integral"] + 5 * r["gear_changes"]
    fraction = r["projected_uncompleted_fraction"]
    check(0 <= fraction <= 1, (key, "remaining distance"))
    tracking = 1e4 * (r["tracking_absolute_area_m2"] + r["tracking_mean_squared_pose_gap"])
    tracking *= 1 + 1e4 * fraction**2
    terms = {
        "tf_cost": 100 * r["execution_s"],
        "smoothness_cost": effort,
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
    registry=read("../protocol/evaluated_methods.json")
    check(len(published)==len(methods)==len(registry)>0 and
          {p:m["trials"] for p,m in published.items()}=={m["planner"]:m["trials"] for m in registry}
          and all(m["trials"] in (1,30) for m in registry), "registry")
    check(set(roster) == {p for p, m in published.items() if m["in_narrative"]}, "roster")
    for p, entry in roster.items():
        check(entry["family"] == published[p]["category"] and
              entry["repetitions"] == published[p]["trials"], (p, "metadata"))
    expected = {(p, i, t) for p, m in published.items() for i in CASES
                for t in range(1, m["trials"] + 1)}
    check(len(expected) == len(rows), "trial count")
    groups = defaultdict(list)
    minima = {}
    for r in rows:
        p, i, t = key = r["planner"], r["case_id"], r["trial"]
        check(key in expected, (key, "extra or duplicate trial"))
        expected.remove(key)
        check_run(r, key)
        if r["scored"]:
            minima[i] = min(minima.get(i, float("inf")), r["total_cost"])
        if p in roster:
            groups[p, i].append(r)
    check(not expected and set(minima) == set(CASES), "missing trial or baseline")
    for r in rows:
        if r["scored"]:
            base = minima[r["case_id"]]
            check(base > 0, "nonpositive baseline")
            equal(100 * (r["total_cost"] - base) / base, r["loss_percent"],
                  (r["planner"], r["case_id"], r["trial"], "loss"))

    cases, table = {}, {}
    for p in roster:
        task = cases[p] = {}
        calls = []
        for i in CASES:
            g = groups[p, i]
            calls.extend(g)
            admitted = [r for r in g if r["success"]]
            scored = [r for r in g if r["scored"]]
            contacts = sum(r["closed_hit_count"] > 0 for r in admitted)
            stalls = sum(r["progress_stalled"] for r in admitted)
            both = sum(r["progress_stalled"] and r["closed_hit_count"] > 0 for r in admitted)
            check(len(admitted) - contacts == len(scored), (p, i, "overlap"))
            a = dict(calls=len(g), solved=len(admitted), clear=len(admitted) - contacts,
                     scored=len(scored), completed_clear=len(scored) - stalls + both, closed_runs=contacts,
                     stalled=stalls, contact_and_stall=both, seconds=fmean(r["planning_s"] for r in g))
            if scored:
                a.update({k: fmean(r[k] for r in scored) for k in METRICS})
                a["effort_without_reversals"] = a["effort_integral"] + a["steering_integral"]
            task[str(i)] = a
        quality = [a for a in task.values() if a["scored"]]
        table[p] = dict(
            calls=len(calls), valid=sum(r["success"] for r in calls),
            tasks=sum(bool(a["solved"]) for a in task.values()),
            scored_tasks=len(quality), seconds=fmean(r["planning_s"] for r in calls),
            open_runs=sum(bool(r.get("open_hit_count")) for r in calls),
            **{k: sum(a[k] for a in task.values()) for k in
               ("closed_runs", "stalled", "contact_and_stall", "scored", "completed_clear")},
            **{k: fmean(a[k] for a in quality) if quality else None
               for k in (*METRICS, "effort_without_reversals")})
    classes = {}
    for family in sorted({m["family"] for m in roster.values()}):
        names = [p for p in roster if roster[p]["family"] == family]
        complete = [p for p in names if table[p]["valid"] == table[p]["calls"]]
        clear = [p for p in complete if table[p]["completed_clear"] == table[p]["calls"]]
        classes[family] = dict(
            methods=names, complete=complete, all_clear=clear,
            all_cases=[p for p in names if table[p]["scored_tasks"] == len(CASES)],
            solved_pairs=sum(table[p]["tasks"] for p in names),
            scored_pairs=sum(table[p]["scored_tasks"] for p in names),
            available_counts=[sum(bool(cases[p][str(i)]["scored"]) for p in names) for i in CASES],
            all_clear_medians_s=[median(cases[p][str(i)]["execution_s"] for p in clear)
                                 for i in CASES] if clear else [])
    tally = lambda field: sum(a[field] for a in table.values())
    check(tally("calls") == len(CASES)*sum(e["repetitions"] for e in roster.values()), "survey trial count")
    return dict(valid=tally("valid"), attempts=tally("calls"),
                with_contact=tally("closed_runs"), stalled=tally("stalled"),
                contact_and_stall=tally("contact_and_stall"), scored=tally("scored"),
                completed_clear=tally("completed_clear"),
                complete=sum(len(c["complete"]) for c in classes.values()),
                all_clear=sum(len(c["all_clear"]) for c in classes.values()),
                case_minima={str(i): minima[i] for i in CASES},
                planner_means=table, case_means=cases, coverage=classes)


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
