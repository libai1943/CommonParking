"""Check the published trial roster, repeat seeds and outcome eligibility.

Run python tests/audit_repeats.py [--trials FILE] [--raw DIRECTORY] [--summary CSV].
The optional raw directory must contain the complete RunRawPlanner JSON/MAT pairs.
Equal commands or costs are reported, never assumed to prove duplicate runs.
"""
import argparse
import collections
import csv
import json
import math
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]


# Independent schedule check against the implementations that draw random samples.
STOCHASTIC = frozenset("""
    BiRRT_HC BiRRT_HCR CC_PRM HJBA LamirauxSmooth LaumondRS RRTStarConnect
    RTR_TTS Sinusoid_RTR TEB WGRRT
""".split())


def load(path):
    return json.loads(path.read_text(encoding="utf-8-sig"))


def require(ok, message):
    if not ok:
        raise ValueError(message)


def keyed(items, key):
    index = {}
    for item in items:
        name = item[key]
        require(name not in index, f"Duplicate {key} {name}")
        index[name] = item
    return index


def registry():
    roster = keyed(load(ROOT / "protocol/evaluated_methods.json"), "planner")
    methods = keyed(load(ROOT / "results/methods.json"), "planner")
    survey = load(ROOT / "survey/roster.json")
    directories = {f.name for f in (ROOT / "planners").iterdir()
                   if f.is_dir() and not f.name.startswith((".", "_", "+"))}
    require(set(roster) == set(methods) == directories, "Planner lists differ")
    require(roster, "The trial registry must not be empty")
    require(set(survey) == {n for n, m in methods.items() if m["in_narrative"]},
            "Survey roster and benchmark methods differ")
    counts = {}
    for name, entry in roster.items():
        n = 30 if name in STOCHASTIC else 1
        require(type(entry["trials"]) is int and entry["trials"] == methods[name]["trials"] == n,
                f"{name} registry and expected repeat count differ")
        if name in survey:
            require(survey[name]["repetitions"] == n, f"{name} survey repeat count differs")
        counts[name] = n
    return counts


def check_raw(folder, row, tag):
    meta = load(folder / (tag + ".json"))
    require((folder / (tag + ".mat")).stat().st_size > 0, f"{tag} empty raw MAT")
    for key in ("planner", "case_id", "trial", "seed"):
        require(meta[key] == row[key], f"{tag} raw {key} differs")
    require(meta["planner_status"]["success"] == row["native_success"],
            f"{tag} raw solver status differs")
    require(meta["planner_status"]["code"] == row["native_code"], f"{tag} raw status code differs")
    require(not row["success"] or meta["has_output"], f"{tag} no native output")
    for k, v in (("planning_wall_s", "planning_s"), ("solver_stage_s", "solver_stage_s"),
                 ("guidance_s", "guidance_s"), ("seed_search_s", "seed_search_s")):
        require(math.isclose(meta[k], row[v], abs_tol=1e-8), f"{tag} raw {k} differs")


def audit(rows, counts, raw=None):
    expected = {(name, case, trial) for name, count in counts.items()
                for case in range(1, 13) for trial in range(1, count + 1)}
    groups = collections.defaultdict(list)
    problems = []
    for row in rows:
        name, case, trial = key = (row["planner"], row["case_id"], row["trial"])
        require(key in expected, f"Unexpected or duplicate trial {key}")
        expected.remove(key)
        tag = f"{name}_{case:02}_{trial:02}"
        require(row["seed"] == 261210000 + 100 * case + trial, f"{tag} wrong seed")
        if name == "HJBA":
            proof = row.get("first_stage_evidence", {})
            if row["native_success"] or "sample_seed" in proof:
                require(row["stage_kind"] == "guidance" and proof.get("sample_seed") == row["seed"],
                        f"{tag} guidance stage or sample seed differs")
                require(proof.get("sample_geometry_checked") is True
                        and proof.get("sample_count") == min(20, proof.get("eligible_count", -1)),
                        f"{tag} guidance sample evidence differs")
        if raw is not None:
            check_raw(raw, row, tag)
        if row["success"] and not row["native_success"]:
            problems.append(f"{tag} accepted despite native failure {row['native_code']}")
        if row["success"] and row["open_hit_count"] != 0:
            problems.append(f"{tag} accepted despite open-loop collision")
        if row["scored"] != (row["success"] and row["closed_hit_count"] == 0):
            problems.append(f"{tag} inconsistent contact-free scoring flag")
        cost = row.get("total_cost")
        if row["scored"] != (cost is not None) or (cost is not None and not math.isfinite(cost)):
            problems.append(f"{tag} inconsistent cost")
        groups[name, case].append(row)
    require(not expected, f"Missing {len(expected)} trials, e.g. {sorted(expected)[:3]}")
    summary = []
    for (name, case), runs in sorted(groups.items()):
        costs = [r["total_cost"] for r in runs if r["scored"]]
        hashes = [r["command_hash"] for r in runs if r["success"]]
        summary.append(dict(planner=name, case_id=case, trials=len(runs),
                            seeds=len({r["seed"] for r in runs}),
                            native=sum(r["native_success"] for r in runs),
                            success=sum(r["success"] for r in runs), scored=len(costs),
                            distinct_commands=len(set(hashes)), distinct_costs=len(set(costs))))
    return summary, problems


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--trials", type=Path, default=ROOT / "results/trials400.json")
    parser.add_argument("--raw", type=Path)
    parser.add_argument("--summary", type=Path)
    args = parser.parse_args()
    counts = registry()
    rows = load(args.trials)
    summary, problems = audit(rows, counts, args.raw)
    if args.summary:
        with args.summary.open("w", newline="", encoding="utf-8") as stream:
            writer = csv.DictWriter(stream, fieldnames=summary[0].keys())
            writer.writeheader()
            writer.writerows(summary)
    print(f"{len(counts)} planners, {len(summary)} planner/case pairs, {len(rows)} distinct trial IDs")
    print("Repeated trials with one distinct control sequence by planner/case:",
          sum(r["success"] > 1 and r["distinct_commands"] == 1 for r in summary))
    if problems:
        raise SystemExit("\n".join(problems))
    print("Repeat schedule, seeds and score eligibility agree.")


if __name__ == "__main__":
    main()
