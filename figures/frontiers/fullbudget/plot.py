"""Reconstruct retained improvements on the 0--100 s stage clock."""
import argparse
from collections import Counter, defaultdict
import csv
import gzip
import json
import math
from pathlib import Path

import numpy as np


LIMIT = 100.0
FIELDS = "planner case_id trial status candidate stage_s admitted contact_frames J".split()
STATES = {"complete", "pending", "running", "error"}


ROOT = Path(__file__).resolve().parents[3]


def paper_registry():
    """Use the same call design as the launcher and check its survey provenance."""
    scope = json.loads((ROOT / "experiments/anytime/roster.json").read_bytes())
    survey = json.loads((ROOT / "survey/roster.json").read_bytes())
    methods = {m["planner"]: m for m in json.loads((ROOT / "results/methods.json").read_bytes())}
    registered = {m["planner"]: m["trials"] for m in
                  json.loads((ROOT / "protocol/evaluated_methods.json").read_bytes())}
    if Counter(scope.values()) != {1: 5, 30: 7} or not set(scope) <= set(survey):
        raise ValueError("Figure 10 requires five deterministic and seven randomized survey methods")
    seen = set()
    with (ROOT / "protocol/literature_map.csv").open(encoding="utf-8-sig", newline="") as src:
        for row in csv.DictReader(src):
            paper, name = row["source_ids"], row["planner"]
            if name not in scope:
                continue
            method = methods[name]
            if (name in seen or paper != survey[name]["source_key"]
                    or method["in_narrative"] is not True
                    or not row["dois"] or row["dois"].casefold() != method["doi"].casefold()
                    or not (method["trials"] == registered[name] == scope[name]
                            == survey[name]["repetitions"])):
                raise ValueError(f"Inconsistent source or registration for {name} ({paper})")
            seen.add(name)
    if seen != set(scope):
        raise ValueError("Incomplete source coverage for Figure 10")
    return scope


def load_calls(src, final=False, scope=None):
    """Keep the original event sequence. Never pool candidates across calls."""
    calls = defaultdict(list)
    declared = {}
    reader = csv.DictReader(src)
    if not reader.fieldnames or set(FIELDS) - set(reader.fieldnames):
        raise ValueError(f"Required CSV columns: {', '.join(FIELDS)}")
    for row in reader:
        if None in row or None in row.values():
            raise ValueError(f"Malformed CSV row {reader.line_num}")
        row = {k: v.strip() for k, v in row.items()}
        name = row["planner"]
        if scope is not None and name not in scope:
            raise ValueError(f"Unregistered planner on row {reader.line_num}")
        case, trial = int(row["case_id"]), int(row["trial"])
        if not name or not 1 <= case <= 12 or trial < 1 or row["status"] not in STATES:
            raise ValueError(f"Invalid call identifier or status on row {reader.line_num}")
        if "seed" in row and row["seed"] != str(261210000 + 100 * case + trial):
            raise ValueError(f"Incorrect trial seed on row {reader.line_num}")
        if row.get("expected_trials"):
            n = int(row["expected_trials"])
            if n != declared.setdefault(name, n) or trial > n:
                raise ValueError(f"{name} has inconsistent trial counts")
        calls[name, case, trial].append(row)
    if not calls:
        raise ValueError("No experiment records")
    if scope is not None:
        expected = {(name, c, t) for name, n in scope.items()
                    for c in range(1, 13) for t in range(1, n + 1)}
        if set(calls) != expected or any(n != scope[p] for p, n in declared.items()):
            raise ValueError("Missing or unexpected survey trials. Include pending calls in previews.")
    for key, rows in calls.items():
        if len({r["status"] for r in rows}) != 1:
            raise ValueError(f"{key} has mixed statuses")
        if final and rows[0]["status"] != "complete":
            raise ValueError(f"{key} is incomplete")
    if final:
        registry = Path(__file__).resolve().parents[3] / "protocol" / "evaluated_methods.json"
        registered = ({item["planner"]: int(item["trials"])
                       for item in json.loads(registry.read_bytes())} if registry.exists() else {})
        for name in {k[0] for k in calls}:
            actual = {(c, r) for p, c, r in calls if p == name}
            n = declared.get(name, registered.get(name))
            if name in registered and registered[name] != n:
                raise ValueError(f"{name} trial count contradicts the registered design")
            if n not in (1, 30) or actual != {(c, r) for c in range(1, 13)
                                             for r in range(1, n + 1)}:
                raise ValueError(f"{name} requires 12 complete tasks with 1 or 30 trials each")
    return calls


def select(rows):
    """Return all undominated (time, J) pairs and the actual recorded baseline."""
    if len(rows) == 1 and not rows[0]["candidate"]:
        if any(rows[0][field] for field in FIELDS[5:]):
            raise ValueError("A call without a candidate cannot have an outcome")
        return [], None, 0, 0
    front, first = [], None
    prev_t, prev_id, late, scored = -1.0, 0, 0, 0
    for row in sorted(rows, key=lambda a: int(a["candidate"])):
        num = int(row["candidate"])
        t = float(row["stage_s"])
        if num <= prev_id or not math.isfinite(t) or t < max(0, prev_t):
            raise ValueError("Duplicate candidate or invalid stage clock")
        prev_t, prev_id = t, num
        if t > LIMIT:
            late += 1
            continue
        if row["admitted"] not in {"0", "1"}:
            raise ValueError("Missing or invalid admission decision")
        admitted = row["admitted"] == "1"
        hits = int(row["contact_frames"]) if row["contact_frames"] else None
        if (admitted and (hits is None or hits < 0)) or (not admitted and hits is not None):
            raise ValueError("Invalid contact data for this admission decision")
        if bool(row["J"]) != (admitted and hits == 0):
            raise ValueError("Scores require admission and zero contact frames")
        if not row["J"]:
            continue
        cost = float(row["J"])
        if not math.isfinite(cost) or cost <= 0:
            raise ValueError("The normalization requires finite positive costs")
        scored += 1
        if first is None:
            first = cost
        if not front or cost < front[-1][2]:
            # At equal recorded timestamps only the cheaper point is efficient.
            if front and t == front[-1][1]:
                front.pop()
            front.append((num, t, cost))
    return front, first, scored, late


def aggregate(group):
    """Use all scored calls. Give each case equal weight in every statistic."""
    events = defaultdict(list)
    by_case = defaultdict(dict)
    for case, trial, front, first in group:
        by_case[case][trial] = 1.0
        for i, (_, t, cost) in enumerate(front):
            events[t].append((case, trial, cost / first, i == 0))
    if not events:
        return []
    events.setdefault(LIMIT, [])  # Retain the best result up to the budget.
    seen = Counter()
    quantiles = {case: np.ones(3) for case in by_case}
    curve = []
    for t, updates in sorted(events.items()):
        changed = set()
        for case, trial, ratio, first_score in updates:
            by_case[case][trial] = ratio
            seen[case] += first_score
            changed.add(case)
        for case in changed:
            q = np.quantile(list(by_case[case].values()), [.25, .50, .75])
            # Do not infer stochastic spread from a single observed trial.
            if seen[case] < 2:
                q[:] = q[1]
            quantiles[case] = q
        lo, med, hi = np.exp(np.mean(np.log(list(quantiles.values())), axis=0))
        bounds = any(n >= 2 for n in seen.values())
        curve.append([t, sum(seen.values()), len(group), lo if bounds else None,
                      med, hi if bounds else None, sum(n >= 2 for n in seen.values())])
    return curve


def summarize(calls):
    statuses, tally = defaultdict(Counter), defaultdict(Counter)
    groups, points = defaultdict(list), []
    for (name, case, trial), rows in sorted(calls.items()):
        status = rows[0]["status"]
        statuses[name][status] += 1
        if status != "complete":
            continue
        try:
            front, first, count, late = select(rows)
        except ValueError as exc:
            raise ValueError(f"{name}/{case}/{trial}: {exc}") from exc
        info = tally[name]
        info["late"] += late
        if first is None:
            info["unscored"] += 1
            continue
        info["paired"] += count >= 2
        info["improved"] += front[-1][2] < first
        groups[name].append((case, trial, front, first))
        for number, t, cost in front:
            points.append([name, case, trial, number, t, cost, first, cost / first])
    summaries, curves = [], {}
    for name in sorted(statuses):
        state, info = statuses[name], tally[name]
        group = groups[name]
        line = aggregate(group)
        if line:
            curves[name] = line
        summaries.append([name, sum(state.values()), state["complete"], state["pending"],
                          state["running"], state["error"], info["unscored"], len(group),
                          info["paired"], info["improved"], info["late"],
                          len({r for _, r, _, _ in group}), line[0][0] if line else None,
                          line[-1][4] if line else None, len({c for c, _, _, _ in group}),
                          line[-1][6] if line else 0])
    return summaries, curves, points


def write_tables(folder, summaries, curves, points):
    def write(name, columns, rows):
        with (folder / name).open("w", encoding="utf-8", newline="") as out:
            writer = csv.writer(out)
            writer.writerow(columns.split())
            writer.writerows(rows)

    write("frontier.csv", "planner case_id trial candidate stage_s J J0 ratio", points)
    write("summary.csv", "planner listed complete pending running error no_score with_score "
          "with_two_scores improved after_budget_candidates repeats_with_score first_s median_at_100 "
          "cases_with_score repeated_cases",
          summaries)
    write("curves.csv", "planner stage_s already_scored eligible q25 median q75 repeated_cases",
          ([name, *row] for name, line in curves.items() for row in line))


def write_groups(folder, calls):
    """Compare the last scored candidate to the best *earlier* score in the same call."""
    registry = json.loads((ROOT / "survey/roster.json").read_bytes())
    groups = defaultdict(Counter)
    for (name, _, _), rows in calls.items():
        family = registry[name]["family"][0]
        if family not in ("G", "S"):
            raise ValueError(f"Unexpected family for {name}")
        scored = sorted((float(r["stage_s"]), int(r["candidate"]), float(r["J"]))
                        for r in rows if r["J"] and float(r["stage_s"]) <= LIMIT)
        costs = [r[2] for r in scored]
        for group in ("all", family, name):
            counts = groups[group]
            counts["runs"] += 1
            if not costs:
                continue
            counts["scores"] += len(costs)
            counts["with_score"] += 1
            counts["improved"] += min(costs) < costs[0]
            if len(costs) > 1:
                counts["multiple"] += 1
                ratio = costs[-1] / min(costs[:-1])
                counts["last_worse"] += ratio > 1
                counts["last_over_1pct"] += ratio > 1.01
    fields = "runs scores with_score multiple improved last_worse last_over_1pct".split()
    with (folder / "frontier_groups.csv").open("w", encoding="utf-8-sig", newline="") as dst:
        table = csv.writer(dst)
        table.writerow(["group", *fields])
        for key in ["all", "G", "S"] + sorted(set(groups) - {"all", "G", "S"}):
            table.writerow([key] + [groups[key][f] for f in fields])
    return groups


def draw(folder, curves):
    if curves:
        from draw import draw as render
        render(curves, folder)


def run(source, output, final, plot=True):
    opener = gzip.open if source.suffix == ".gz" else open
    with opener(source, "rt", encoding="utf-8-sig", newline="") as src:
        calls = load_calls(src, final, paper_registry())
    summaries, curves, points = summarize(calls)
    output.mkdir(parents=True, exist_ok=True)
    write_tables(output, summaries, curves, points)
    groups = write_groups(output, calls) if final else None
    if plot:
        draw(output, curves)
    print(f"{len(calls)} survey calls, {sum(s[2] for s in summaries)} complete, "
          f"{sum(s[7] for s in summaries)} scored, {len(curves)} curves.")
    return groups


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("input", type=Path, help="candidate CSV or CSV.gz")
    parser.add_argument("output", type=Path, help="directory for tables and figures")
    parser.add_argument("--final", action="store_true", help="require all 2,580 calls to be complete")
    args = parser.parse_args()
    run(args.input, args.output, args.final)


if __name__ == "__main__":
    main()
