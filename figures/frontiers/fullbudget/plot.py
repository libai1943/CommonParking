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


# Source IDs checked against the representative-paper list, independent of scores.
PAPER_IDS = frozenset("A0007 A0064 A0188 A0073 A0036 A0140 A0145 A0028 A0016 A0130 A0279 A0254 A0298".split())


def paper_registry():
    root = Path(__file__).resolve().parents[3]
    methods = {m["planner"]: m for m in json.loads((root / "results/methods.json").read_bytes())}
    registered = {m["planner"]: m["trials"] for m in
                  json.loads((root / "protocol/evaluated_methods.json").read_bytes())}
    selected = {}
    seen = set()
    with (root / "protocol/literature_map.csv").open(encoding="utf-8-sig", newline="") as src:
        for row in csv.DictReader(src):
            paper, name = row["source_ids"], row["planner"]
            if paper not in PAPER_IDS:
                continue
            method = methods[name]
            if (paper in seen or name in selected or method["in_narrative"] is not True
                    or not row["dois"] or row["dois"].casefold() != method["doi"].casefold()
                    or method["trials"] != registered[name]):
                raise ValueError(f"Inconsistent source or registration for {name} ({paper})")
            selected[name] = registered[name]
            seen.add(paper)
    if seen != PAPER_IDS or Counter(selected.values()) != {1: 5, 30: 8}:
        raise ValueError("Expected five deterministic and eight randomized survey methods")
    return selected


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
            continue
        case, trial = int(row["case_id"]), int(row["trial"])
        if not name or not 1 <= case <= 12 or trial < 1 or row["status"] not in STATES:
            raise ValueError(f"Invalid call identifier or status on row {reader.line_num}")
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


def draw(folder, summaries, curves, final):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.ticker import MaxNLocator

    # Use unoutlined quartile bands and distinct markers for the medians.
    palette = ["#005A9C", "#BD4A00", "#00765E", "#8F4B91", "#996914",
               "#344358", "#497EB4", "#A33555", "#007F8A", "#604CAD",
               "#815136", "#47682F", "#277290", "#675047", "#892D66", "#56642C"]
    markers = "o^sDvXP<>hp*dH8."
    text = "#1A2C39"
    plt.rcParams.update({"font.family": "serif",
                         "font.serif": ["Times New Roman", "Liberation Serif", "DejaVu Serif"],
                         "font.size": 8, "pdf.fonttype": 42, "axes.linewidth": .52,
                         "axes.edgecolor": text, "axes.labelcolor": text,
                         "text.color": text, "xtick.color": text, "ytick.color": text,
                         "path.simplify": False, "axes.unicode_minus": False})
    names = [s[0] for s in summaries]
    cols = 2 if max(map(len, curves), default=0) > 14 else 3
    legend_height = .16 * math.ceil(len(curves) / cols)
    top = .10 if final else .28
    height = 2.38 + legend_height + top
    fig = plt.figure(figsize=(3.50, height), facecolor="white")
    ax = fig.add_axes([.137, (.59 + legend_height) / height, .822, 1.79 / height])
    if not final:
        completed = sum(s[2] for s in summaries)
        total = sum(s[1] for s in summaries)
        fig.text(.51, 1 - .115 / height,
                 f"PRELIMINARY     {completed:,} of {total:,} survey calls complete",
                 ha="center", va="center", fontsize=7.6, weight="bold", color="#933A11")
    # Plot input and tick labels are elapsed seconds. Only the display is nonlinear.
    ax.set_xscale("function", functions=(lambda t: np.log1p(np.maximum(t, 0) / .01),
                                          lambda x: .01 * np.expm1(x)))
    ticks = [0, .02, .1, .3, 1, 3, 10, 30, 100]
    ax.set_xticks(ticks, [f"{v:g}" for v in ticks])
    ax.set_xlim(0, LIMIT)
    floor = min((row[3] if row[3] is not None else row[4]
                 for line in curves.values() for row in line), default=1)
    span = max(.08, 1 - floor)
    ax.set_ylim(max(0, 1 - 1.065 * span), 1 + .055 * span)
    ax.yaxis.set_major_locator(MaxNLocator(nbins=6, steps=[1, 2, 2.5, 5, 10]))
    ax.set_xlabel("Elapsed search time (s)", labelpad=2)
    ax.set_ylabel("Best cost relative to first score", labelpad=3)
    ax.tick_params(direction="in", top=True, right=True, length=2.2, width=.48,
                   labelsize=7.35, pad=2.6)
    ax.grid(color="#DDE2E5", lw=.4, zorder=-1)
    ax.set_axisbelow(True)
    # Keep colors and markers stable across previews.
    styles = dict(zip(sorted(paper_registry()), (1, 3, 4, 5, 6, 8, 9, 10, 11, 12, 13, 14, 15)))
    for i, name in enumerate(names):
        i = styles.get(name, i)
        if name not in curves:
            continue
        t, covered, size, low, med, high, repeated = np.asarray(curves[name], dtype=float).T
        color = palette[i % len(palette)]
        observed = np.isfinite(low) & np.isfinite(high)
        if np.any((high > low) & observed):
            x = t[observed]
            ax.fill_between(x, low[observed], high[observed], facecolor=color,
                            edgecolor="none", linewidth=0, alpha=.13, step="post", zorder=1.1)
        idx = np.flatnonzero(np.diff(med) < 0)
        marker_idx = int(idx[-1] + 1) if len(idx) else 0
        ax.step(t, med, where="post", label=name.replace("_", "-"), lw=1.04,
                marker=markers[i % len(markers)], color=color, markersize=3.5,
                markevery=[marker_idx], markeredgewidth=.35, markeredgecolor="white",
                linestyle="-", zorder=2.5)
    if curves:
        legend = ax.legend(loc="upper center", bbox_to_anchor=(.50, (.21 + legend_height) / height),
                  bbox_transform=fig.transFigure, frameon=False, handlelength=2.0,
                  columnspacing=1.22, borderaxespad=0, borderpad=0, handletextpad=.42,
                  labelspacing=.56, ncol=min(cols, len(curves)), fontsize=7.2)
        if legend.get_window_extent().width > .97 * fig.bbox.width:
            legend.remove()
            ax.legend(loc="upper center", bbox_to_anchor=(.50, (.21 + legend_height) / height),
                      bbox_transform=fig.transFigure, frameon=False, handlelength=1.65,
                      columnspacing=.7, borderaxespad=0, borderpad=0, handletextpad=.30,
                      labelspacing=.56, ncol=min(cols, len(curves)), fontsize=6.9)
    else:
        ax.text(.5, .47, "No completed call with a score", transform=ax.transAxes,
                ha="center", va="center", color=text, fontsize=8)
    fig.text(.50, .083 / height, "1 = no improvement yet     ·     Shading = 25th–75th percentiles",
             ha="center", va="center", fontsize=7, color="#44545F")
    fig.savefig(folder / "fullbudget.pdf", metadata={"CreationDate": None})
    fig.savefig(folder / "fullbudget.png", dpi=360)
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("input", type=Path, help="candidate CSV or CSV.gz")
    parser.add_argument("output", type=Path, help="directory for tables and figures")
    parser.add_argument("--final", action="store_true", help="require complete coverage of all 13 survey methods")
    args = parser.parse_args()
    opener = gzip.open if args.input.suffix == ".gz" else open
    with opener(args.input, "rt", encoding="utf-8-sig", newline="") as src:
        calls = load_calls(src, args.final, paper_registry())
    summaries, curves, points = summarize(calls)
    args.output.mkdir(parents=True, exist_ok=True)
    write_tables(args.output, summaries, curves, points)
    draw(args.output, summaries, curves, args.final)
    print(f"{len(calls)} survey calls, {sum(s[2] for s in summaries)} complete, "
          f"{sum(s[7] for s in summaries)} scored, {len(curves)} curves.")


if __name__ == "__main__":
    main()
