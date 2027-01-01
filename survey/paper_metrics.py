"""Reproduce the planner-weighted comparisons of Section IX-C from the trial ledger."""
from itertools import combinations
from statistics import fmean, median

if __package__:
    from .contrasts import audit, compare, read, CASES, FAMILIES, members
else:
    from contrasts import audit, compare, read, CASES, FAMILIES, members


def metrics(data, coverage, omitted=()):
    result = {}
    for family, label in FAMILIES.items():
        names = [p for p in data["coverage"][label]["methods"] if p not in omitted]
        if coverage != "available":
            names = [p for p in names if p in data["coverage"][label][coverage]]
        records = [data["planner_means"][p] for p in names]
        times = [r["seconds"] for r in records]
        tasks = [[data["case_means"][p][str(i)] for p in members(data, label, coverage, i)
                  if p not in omitted] for i in CASES]
        if not records or not all(tasks):
            raise ValueError(f"Insufficient coverage for {family} with {omitted} omitted")

        def average(key, statistic=median):
            return fmean(statistic(r[key] for r in task) for task in tasks)

        result[family] = dict(planners=len(names), planning_s=fmean(times),
                              min_s=min(times), max_s=max(times),
                              success_pct=100*fmean(r["valid"]/r["calls"] for r in records),
                              effort=average("smoothness_cost"),
                              effort_without_reversals=average("effort_without_reversals"),
                              loss_pct=average("loss_percent"),
                              duration_mean_s=average("execution_s", fmean),
                              duration_median_s=average("execution_s"))
    return result


def main():
    data = audit()
    compare(data, read("results.json"))
    for coverage in ("available", "all_cases", "all_clear"):
        panel = metrics(data, coverage)
        print(coverage, "planners", sum(v["planners"] for v in panel.values()))
        for family, values in panel.items():
            print(family, " ".join(f"{key}={value:.6g}" for key, value in values.items()))
    for n in (1, 2):
        designs = [metrics(data, "available", omit)
                   for omit in combinations(sorted(data["planner_means"]), n)]
        print(f"Omit {n} of {len(data['planner_means'])} planners, {len(designs)} comparisons")
        for key in ("planning_s", "effort", "success_pct"):
            sign = -1 if key == "success_pct" else 1
            wins = {f: sum(all(sign*d[f][key] < sign*d[g][key] for g in d if f != g)
                           for d in designs) for f in FAMILIES}
            print(key, "strict leads", wins)


if __name__ == "__main__":
    main()
