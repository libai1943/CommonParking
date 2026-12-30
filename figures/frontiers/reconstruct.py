"""Recompute the separate candidate experiment in Fig. 10 from recorded scores."""
import argparse
from collections import defaultdict
import csv
import gzip
from pathlib import Path

import numpy as np


DATA = Path(__file__).with_name("candidates.csv.gz")
SINGLE = {"DirectMap", "StateRoadmap", "GuoStrategy"}
# Key, display name, color, line style and end marker
LINES = [
    ("DirectMap", "DirectMap", "#144c9a", "-", "o"),
    ("StateRoadmap", "StateRoadmap", "#b03c35", "-", "v"),
    ("GuoStrategy", "GuoStrategy", "#138175", "-", "^"),
    ("LaumondRS", "Laumond RS", "#606b78", "--", "+"),
    ("WGRRT", "WGRRT", "#007240", "-", "D"),
    ("LamirauxSmooth", "Lamiraux", "#734a9d", "-", "s"),
    ("CPRM", "CPRM", "#bd7000", "-", "o"),
    ("TEB", "TEB", "#303942", ":", "X"),
    ("RRTStarConnect", "RRT*-Connect", "#17789b", "--", "p"),
    ("BiRRT_HC", "HC-BiRRT*", "#465abd", "--", "<"),
    ("CC_PRM", "CC-PRM", "#8c5238", "--", ">"),
    ("HJBA", "HJBA", "#ba377d", "-", "*"),
]


def read_calls():
    calls = defaultdict(list)
    with gzip.open(DATA, "rt", encoding="ascii", newline="") as src:
        for record in csv.DictReader(src):
            key = record["planner"], int(record["case_id"]), int(record["repeat"])
            calls[key].append(record)
    expected = {(p, c, r) for p, *_ in LINES for c in range(1, 13)
                for r in range(1, 2 if p in SINGLE else 31)}
    if set(calls) != expected:
        raise ValueError("Incomplete or unexpected call identifiers")
    return calls


def eligible(calls):
    """Retain the individual time of every in-budget scorable candidate."""
    selected = defaultdict(list)
    for (name, case, repeat), rows in calls.items():
        first = rows[0]["first_solution_s"]
        if not first:
            if len(rows) != 1 or rows[0]["candidate"] or rows[0]["J"]:
                raise ValueError(f"{name}/{case}/{repeat} invalid empty run")
            continue
        deadline = min(100.0, 2 * float(first))
        points = []
        last_time = -1.0
        for index, row in enumerate(rows, start=1):
            t = float(row["stage_s"])
            limit = float(row["deadline_s"])
            if (int(row["candidate"]) != index or row["first_solution_s"] != first
                    or not t > last_time or abs(limit - deadline) > 1e-6):
                raise ValueError(f"{name}/{case}/{repeat} invalid event {index}")
            last_time = t
            scored = row["admitted"] == "1" and row["contact_frames"] == "0"
            if bool(row["J"]) != scored:
                raise ValueError(f"{name}/{case}/{repeat} inconsistent score {index}")
            if t <= limit and scored:
                cost = float(row["J"])
                if not (np.isfinite(cost) and cost > 0):
                    raise ValueError(f"{name}/{case}/{repeat} invalid score {index}")
                metric = float(row["native_value"]) if row["native_value"] else None
                points.append((t, cost, metric))
        if len(points) >= 2:
            selected[name].append((case, repeat, points))
    return selected


def aggregate(group):
    steps = []
    worse = improved = lower_but_worse = 0
    for case, repeat, points in group:
        t = np.array([x[0] for x in points])
        cost = np.array([x[1] for x in points])
        best = np.minimum.accumulate(cost / cost[0])
        steps.append((repeat, t - t[0], best))
        improved += int(best[-1] < 1)
        if cost[-1] > cost[0]:
            worse += 1
            initial, final = points[0][2], points[-1][2]
            if initial is not None and final is not None and final < initial:
                lower_but_worse += 1
    grid = np.unique(np.concatenate([t for _, t, _ in steps]))
    rounds = defaultdict(list)
    for repeat, t, best in steps:
        v = best[np.searchsorted(t, grid, side="right") - 1]
        rounds[repeat].append(np.log(v))
    ratios = [np.exp(np.mean(rows, axis=0)) for rows in rounds.values()]
    low, med, high = np.quantile(ratios, [.25, .50, .75], axis=0)
    gain = 1 - med[-1]

    def elapsed(fraction):
        if gain <= 1e-12:
            return None
        return float(grid[np.flatnonzero(med <= 1 - fraction * gain + 1e-14)[0]])

    updates = np.flatnonzero(np.diff(med) < -1e-14)
    summary = [len(group), len({case for case, _, _ in group}), len(rounds),
               improved, worse, lower_but_worse if group[0][2][0][2] is not None else None,
               float(100 * gain), elapsed(.5), elapsed(.9),
               float(grid[updates[-1] + 1]) if updates.size else None]
    return summary, np.column_stack((grid, low, med, high))


def plot(curves, destination):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    matplotlib.rcParams["path.simplify"] = False
    fig, ax = plt.subplots(figsize=(7.1, 5.2))
    fig.subplots_adjust(left=.11, right=.985, bottom=.29, top=.97)
    scale = lambda t: np.log10(1 + np.asarray(t) / .0001)
    ticks = [0, .001, .01, .1, 1, 10, 50]
    ax.set_xticks(scale(ticks), [f"{t:g}" for t in ticks])
    ax.set_yticks(np.arange(.3, 1.01, .1))
    ax.set(xlim=(0, scale(65)), ylim=(.258, 1.037),
           xlabel="Additional search time (s)", ylabel="Best cost / first cost")
    ax.grid(color="#dfe3e8", lw=.65)
    ax.set_axisbelow(True)
    ax.tick_params(direction="in", top=True, right=True)
    for name, label, color, style, marker in LINES:
        summary, arr = curves[name]
        t, low, med, high = arr.T
        x = scale(t)
        if summary[2] > 1:
            ax.fill_between(x, low, high, color=color, alpha=.085, step="post", lw=0)
        ax.step(x, med, where="post", color=color, linestyle=style, lw=1.5,
                marker=marker, markevery=[-1], markersize=5, label=label)
    ax.legend(loc="upper center", bbox_to_anchor=(.5, -.18), ncol=3, fontsize=9,
              frameon=False, handlelength=2.6, columnspacing=1.6)
    fig.savefig(destination)
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path, help="directory for summary.csv and curves.csv")
    parser.add_argument("--plot", action="store_true", help="also draw a PDF with Matplotlib")
    args = parser.parse_args()
    calls = read_calls()
    selected = eligible(calls)
    curves = {name: aggregate(selected[name]) for name, *_ in LINES}
    args.output.mkdir(parents=True, exist_ok=True)
    with (args.output / "summary.csv").open("w", newline="", encoding="ascii") as sf, \
            (args.output / "curves.csv").open("w", newline="", encoding="ascii") as cf:
        summary, coordinates = csv.writer(sf), csv.writer(cf)
        summary.writerow(["planner", "paired_calls", "cases", "repeats", "ever_improved",
                          "last_worse", "last_worse_lower_native", "gain_pct", "t50_s",
                          "t90_s", "last_median_drop_s"])
        coordinates.writerow(["planner", "extra_s", "q25", "median", "q75"])
        for name, (stats, points) in curves.items():
            summary.writerow([name, *stats])
            coordinates.writerows([name, *point] for point in points)
    if args.plot:
        plot(curves, args.output / "frontiers.pdf")
    print(f"{len(calls)} calls, {sum(map(len, selected.values()))} eligible, {len(curves)} curves.")


if __name__ == "__main__":
    main()
