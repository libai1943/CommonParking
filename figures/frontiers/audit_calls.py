"""Recompute the Figure 10 last-score comparison from the unfiltered candidate ledger."""
import argparse
from collections import Counter
import csv
import gzip
import io
from itertools import groupby
import json
import math
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
FIELDS = ("planner study_id case_id trial seed candidates scored earlier_best_id "
          "earlier_best_s earlier_best_J last_scored_id last_scored_s last_scored_J last_worse").split()


def call_key(row):
    return row["planner"], int(row["case_id"]), int(row["trial"])


def summarize(key, records, repetitions, study):
    """Preserve native candidate order, including candidates off the plotted frontier."""
    planner, task, trial = key
    seed = 261210000 + 100 * task + trial
    scores = []
    previous_time, previous_value = 0.0, math.inf
    count = 0
    for i, row in enumerate(records, 1):
        if (row["status"] != "complete" or int(row["seed"]) != seed
                or int(row["expected_trials"]) != repetitions):
            raise ValueError(f"Trial identity or completion status mismatch: {key}")
        if not row["candidate"]:
            if i != 1 or any(row[k] for k in ("stage_s", "native_value", "admitted", "contact_frames", "J")):
                raise ValueError(f"Invalid empty call: {key}")
            continue
        t, value = float(row["stage_s"]), float(row["native_value"])
        if (int(row["candidate"]) != i or count != i - 1 or not 0 <= t <= 100
                or t < previous_time or not math.isfinite(value) or value >= previous_value):
            raise ValueError(f"Invalid time or native improvement: {key}, candidate {i}")
        previous_time, previous_value, count = t, value, i
        admitted, frames = row["admitted"], row["contact_frames"]
        if not ((admitted == "0" and not frames) or (admitted == "1" and int(frames) >= 0)):
            raise ValueError(f"Inconsistent admission and contact data: {key}, candidate {i}")
        if bool(row["J"]) != (admitted == "1" and int(frames) == 0):
            raise ValueError(f"Inconsistent score eligibility: {key}, candidate {i}")
        if row["J"]:
            cost = float(row["J"])
            if not math.isfinite(cost) or cost <= 0:
                raise ValueError(f"Invalid execution cost: {key}, candidate {i}")
            scores.append((i, row["stage_s"], cost))

    blank = ("", "", "")
    last = scores[-1] if scores else blank
    earlier = min(scores[:-1], key=lambda s: s[2]) if len(scores) >= 2 else blank
    flag = int(last[2] > earlier[2]) if len(scores) >= 2 else ""
    return [planner, study, task, trial, seed, count, len(scores), *earlier, *last, flag]


def calculate(ledger):
    roster = json.loads((ROOT / "experiments/anytime/roster.json").read_bytes())
    survey = json.loads((ROOT / "survey/roster.json").read_bytes())
    expected = {(p, c, r) for p, n in roster.items() for c in range(1, 13) for r in range(1, n + 1)}
    calls = []
    with gzip.open(ledger, "rt", encoding="utf-8-sig", newline="") as src:
        for key, records in groupby(csv.DictReader(src), call_key):
            planner = key[0]
            if key not in expected or survey[planner]["repetitions"] != roster[planner]:
                raise ValueError(f"Unexpected or duplicate call: {key}")
            expected.remove(key)
            calls.append(summarize(key, records, roster[planner], survey[planner]["source_key"]))
    if expected:
        raise ValueError(f"Missing calls: {len(expected)}")
    return sorted(calls)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, help="write the derived call table to this file")
    args = parser.parse_args()
    calls = calculate(HERE / "candidates.csv.gz")
    flags = Counter(row[-1] for row in calls)
    denominator = flags[1] + flags[0]
    print(f"{len(calls):,} calls, {sum(row[5] for row in calls):,} candidates, "
          f"{sum(row[6] for row in calls):,} scored candidates.")
    print(f"Fewer than two scores: {flags['']:,}. Last score no higher: {flags[0]:,}.")
    if denominator:
        print(f"Last score higher than earlier minimum: {flags[1]:,} / {denominator:,} "
              f"= {flags[1] / denominator:.2%}.")
    buf = io.StringIO()
    writer = csv.writer(buf, lineterminator="\n")
    writer.writerow(FIELDS)
    writer.writerows(calls)
    data = buf.getvalue().encode("utf-8")
    if args.output:
        with args.output.open("xb") as target:
            target.write(data)
    elif data != (HERE / "calls.csv").read_bytes():
        raise ValueError("Published call table differs from the candidate ledger.")
    else:
        print("Every row matches calls.csv.")


if __name__ == "__main__":
    main()
