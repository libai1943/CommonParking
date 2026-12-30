"""Reproduce task-level family medians and leave-one-planner-out comparisons."""
from argparse import ArgumentParser
from itertools import combinations
import json
from math import isclose
from statistics import median, fmean
if __package__:
    from .audit import audit, compare, read, CASES
else:
    from audit import audit, compare, read, CASES

FAMILIES = {
    "geometry": "Geometric and Analytical Construction Methods",
    "search": "State-Space Sampling and Search",
    "optimization": "Numerical Optimization-Based Motion Planning",
}
QUALITY = ("execution_s", "smoothness_cost", "gear_changes", "effort_integral",
           "steering_integral", "effort_without_reversals", "loss_percent")
GROUPS = ("planning", "available", "all_cases", "all_clear")


def members(data, family, group, task):
    if family not in data["coverage"]:
        return []
    coverage = data["coverage"][family]
    if group == "planning":
        return coverage["methods"]
    if group == "available":
        return [p for p in coverage["methods"] if data["case_means"][p][str(task)]["scored"]]
    return coverage[group]


def panel(data, group, omitted=None):
    """The unit of a family median is a planner, even for randomized planners."""
    metrics = ("seconds",) if group == "planning" else QUALITY
    rows = {}
    for i in CASES:
        case = rows[str(i)] = {}
        for label, family in FAMILIES.items():
            names = [p for p in members(data, family, group, i) if p != omitted]
            if not names:
                raise ValueError(("Empty comparison group", group, family, i, omitted))
            stats = [data["case_means"][p][str(i)] for p in names]
            case[label] = {"methods": names,
                           **{key: median(r[key] for r in stats) for key in metrics}}
    return rows


def lower(a, b):
    return a < b and not isclose(a, b, rel_tol=1e-12, abs_tol=1e-12)


def counts(rows, metric):
    wins = {label: 0 for label in FAMILIES}
    pairs = {a + "_vs_" + b: [0, 0, 0] for a, b in combinations(FAMILIES, 2)}
    for case in rows.values():
        for label in FAMILIES:
            if all(lower(case[label][metric], case[other][metric])
                   for other in FAMILIES if other != label):
                wins[label] += 1
        for a, b in combinations(FAMILIES, 2):
            x, y = case[a][metric], case[b][metric]
            index = 0 if lower(x, y) else 2 if lower(y, x) else 1
            pairs[a + "_vs_" + b][index] += 1
    return dict(strict_minimum=wins, tied_minimum=len(rows) - sum(wins.values()),
                pairwise_lower_equal_higher=pairs)


def contrasts(data):
    reports = {}
    for group in GROUPS:
        missing = [(i, f) for i in CASES for f in FAMILIES.values() if not members(data, f, group, i)]
        if missing:
            reports[group] = dict(unavailable=missing)
            continue
        rows = panel(data, group)
        names = sorted({p for case in rows.values() for g in case.values() for p in g["methods"]})
        # Keep the original groups and reference costs fixed in each omission.
        excluded = [p for p in names if any(members(data, f, group, i) == [p]
                    for i in CASES for f in FAMILIES.values())]
        reduced = {p: panel(data, group, p) for p in names if p not in excluded}
        records = {}
        for key in (("seconds",) if group == "planning" else QUALITY):
            after = {p: counts(subset, key)["strict_minimum"] for p, subset in reduced.items()}
            ranges = {}
            for label in FAMILIES:
                series = [win[label] for win in after.values()]
                ranges[label] = [min(series), max(series)] if series else [None,None]
            records[key] = dict(
                mean_of_case_medians={label: fmean(case[label][key] for case in rows.values())
                                      for label in FAMILIES},
                **counts(rows, key), omission_range=ranges, minimum_counts_by_omission=after)
        reports[group] = dict(tasks=rows, comparisons=records, unavailable_omissions=excluded)
    return reports


def display(data, reports):
    print("Survey calls", data["attempts"], "| admitted", data["valid"], "| scored", data["scored"],
          "| contact", data["with_contact"], "| stalled", data["stalled"],
          "| contact and stall", data["contact_and_stall"])
    print("Family | methods | admitted planner-task pairs | scored pairs | available per task")
    for family, entry in data["coverage"].items():
        n = len(entry["methods"])
        m = n * len(CASES)
        sizes = entry["available_counts"]
        print(f"{family} | {n} | {entry['solved_pairs']}/{m} | {entry['scored_pairs']}/{m}"
              f" | {min(sizes)}-{max(sizes)}")
    labels = " / ".join(FAMILIES)
    for group, report in reports.items():
        if "unavailable" in report:
            print(group, "unavailable due to missing task-family observations", report["unavailable"])
            continue
        if report["unavailable_omissions"]:
            print(group, "omissions leaving an empty group", report["unavailable_omissions"])
        fields = report["comparisons"]
        print("\n" + group, "| each triple follows", labels)
        if group in ("all_cases", "all_clear"):
            for label, member in report["tasks"]["1"].items():
                print(label, ", ".join(member["methods"]))
        print("case | planners | " + " | ".join(fields))
        for i, row in report["tasks"].items():
            values = [" / ".join(str(len(v["methods"])) for v in row.values())]
            values += [" / ".join(f"{r[key]:.3f}" for r in row.values()) for key in fields]
            print(f"{i:>4} | " + " | ".join(values))
        print("metric | mean of 12 medians | strict minima | tied minima | omission ranges")
        for key, result in fields.items():
            means = " / ".join(f"{z:.3f}" for z in result["mean_of_case_medians"].values())
            wins = " / ".join(map(str, result["strict_minimum"].values()))
            limits = " / ".join(f"{lo}-{hi}" for lo, hi in result["omission_range"].values())
            print(f"{key} | {means} | {wins} | {result['tied_minimum']} | {limits}")


if __name__ == "__main__":
    parser = ArgumentParser(description=__doc__)
    parser.add_argument("--json", action="store_true", help="Print full precision and individual omissions.")
    args = parser.parse_args()
    data = audit()
    compare(data, read("results.json"))
    reports = contrasts(data)
    if args.json:
        print(json.dumps(reports, indent=2, allow_nan=False))
    else:
        display(data, reports)
