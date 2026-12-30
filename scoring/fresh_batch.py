"""Assess one identified campaign. No prior result, replay command or minimum is an input."""
import argparse
from collections import Counter
import hashlib
import json
from pathlib import Path
import platform
import re
from time import perf_counter

from evaluate import digest, score_record
import numpy as np
import scipy
from aggregate import compare, loss_percent, QUALITY_FIELDS
from fast_mpc import library_path
from local_tracking import CONFIG, ENGINE

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
STAGES = ("seed_search_s", "guidance_s", "solver_stage_s")


def read(path):
    return json.loads(path.read_text(encoding="utf-8-sig"))


def encode(data):
    return json.dumps(data, sort_keys=True, allow_nan=False, ensure_ascii=False, separators=(",", ":")).encode()


def put(path, data):
    tmp = path.with_suffix(path.suffix + ".tmp")
    tmp.write_bytes(encode(data) + b"\n")
    tmp.replace(path)


def key(m, c, t):
    return f"{m}_{c:02d}_{t:02d}"


def registry():
    calls = {}
    for item in read(ROOT / "protocol" / "evaluated_methods.json"):
        planner, count = item["planner"], item["trials"]
        if count not in (1, 30) or key(planner, 1, 1) in calls:
            raise ValueError("Invalid or duplicate planner in the trial registry")
        for c in range(1, 13):
            for t in range(1, count + 1):
                calls[key(planner, c, t)] = (planner, c, t, 261210000 + 100 * c + t)
    return calls


def campaign(meta):
    cid, frozen = meta.get("configuration_id"), meta.get("frozen_manifest_sha256")
    if not isinstance(cid, str) or not cid.strip() or not re.fullmatch("[0-9a-fA-F]{64}", frozen or ""):
        raise ValueError("Missing campaign ID or frozen manifest SHA-256")
    return {"configuration_id": cid, "frozen_manifest_sha256": frozen}


def context(identity):
    # Include both source and the exact loaded binary: equal source alone does not
    # establish that two workers ran the same native library.
    files = [HERE / n for n in (
        "fresh_batch.py", "evaluate.py", "aggregate.py", "submission.py", "spatial.py",
        "fast_mpc.py", "gear_segments.py", "scene_geometry.py", "local_tracking.py",
        "tracker_settings.json", "mesh_methods.json", "segment_nmpc.c",
        "ExportSceneReferences.m", "ExportFreshReceipts.m", "FreshFileHash.m",
    )]
    files.extend(sorted((ROOT / "evaluation").rglob("*.m")))
    files.append(HERE / "AuditEvaluationClocks.m")
    files.extend(sorted((HERE / "evaluation_timing").rglob("*.m")))
    files.extend(sorted((ROOT / "cases").glob("Case*.mat")))
    files.extend([ROOT/"protocol"/"evaluated_methods.json", ROOT/"BenchmarkConfig.m", ROOT/"LoadCase.m"])
    library = library_path()
    if not library.is_file():
        raise FileNotFoundError("Build the NMPC solver using python scoring/build_nmpc.py")
    return dict(**identity, engine_sha256=ENGINE, nmpc_binary_sha256=digest(library),
                python=platform.python_version(), numpy=np.__version__, scipy=scipy.__version__,
                platform=platform.platform(), controller=CONFIG,
                files={f.relative_to(ROOT).as_posix(): digest(f) for f in files})


def prepare(native, receipts, partial):
    expected = registry()
    def collect(p, ext):
        return {file.stem for file in p.glob("*." + ext) if file.is_file()}
    raw = collect(native, "mat")
    metadata = collect(native, "json")
    records = collect(receipts, "json")
    if not raw or raw != metadata or raw != records:
        raise ValueError(f"Expect exactly matched raw MAT/JSON and receipts: {len(raw)}/{len(metadata)}/{len(records)}. "
                         f"Check {sorted((raw ^ metadata) | (raw ^ records))[:5]}")
    if not raw <= expected.keys():
        raise ValueError(f"Unregistered trial IDs: {sorted(raw - expected.keys())[:5]}")
    if not partial and raw != expected.keys():
        raise ValueError(f"Incomplete: {len(raw)}/{len(expected)}. Use --partial for checkpoints only.")
    ident, hashes = None, {}
    for name in sorted(raw):
        m = read(native / (name + ".json"))
        ident = ident or campaign(m)
        if campaign(m) != ident:
            raise ValueError(f"Different campaign or configuration at {name}")
        if tuple(m[k] for k in ("planner", "case_id", "trial", "seed")) != expected[name]:
            raise ValueError(f"{name}: wrong identity or seed")
        if not m.get("planner_source_sha256"):
            raise ValueError(f"{name}: missing per-planner source hash")
        if m["budget_ms"] != 100000:
            raise ValueError(f"{name}: inconsistent per-stage limit")
        for field in ("planner_sha256", "planner_source_sha256"):
            if field in m:
                h = m[field]
                if not re.fullmatch("[0-9a-fA-F]{64}", h) or hashes.setdefault((m["planner"], field), h) != h:
                    raise ValueError(f"{name}: inconsistent planner source hash")
    return {n: expected[n] for n in sorted(raw)}, ident, len(expected)


def bind(native, receipts, name, expected, ident):
    paths = dict(source=native/(name+".mat"), metadata=native/(name+".json"),
                 receipt=receipts/(name+".json"))
    hashes = {k+"_sha256": digest(f) for k, f in paths.items()}
    meta, item = read(paths["metadata"]), read(paths["receipt"])
    if 'serialized_mat_sha256' in meta and meta['serialized_mat_sha256'] != hashes['source_sha256']:
        raise ValueError('Native MAT differs from its original serialization')
    if campaign(meta) != ident:
        raise ValueError("Native campaign changed after preflight")
    for obj in (meta, item):
        if tuple(obj[k] for k in ("planner", "case_id", "trial", "seed")) != expected:
            raise ValueError("Inconsistent identity or seed")
    if item["native_status"] != meta["planner_status"]:
        raise ValueError("Native and exported status differ")
    if item.get("reference_conversion_error"):
        raise ValueError("Reference conversion failed: " + item["failure_reason"])
    if item["success"] and not meta["has_output"]:
        raise ValueError("Accepted trial has no output")
    phase = meta["stage_kind"]
    if (phase not in ("single", "hybrid_search", "search", "guidance")
            or (phase in ("hybrid_search", "search")) != (meta["seed_search_s"] > 0)
            or (phase == "guidance") != (meta["guidance_s"] > 0)):
        raise ValueError("Contradictory stage type or elapsed time")
    item["stage_kind"] = phase
    if not item["success"] and item.get("reference_file"):
        raise ValueError("Rejected receipt contains a reference")
    for k in (*STAGES, "planning_s"):
        v = meta[k if k in STAGES else "planning_wall_s"]
        if not np.isfinite(v) or v < 0 or abs(v - item[k]) > 1e-8:
            raise ValueError("Stage clocks disagree: " + k)
    if abs(sum(meta[k] for k in STAGES) - meta["planning_wall_s"]) > 1e-8:
        raise ValueError("Total planning time must include all stages exactly once")
    # Disregard absolute paths embedded on the original host.
    item["source_file"] = str(paths["source"])
    if item["success"]:
        ref = receipts / "references" / (name + ".mat")
        item["reference_file"] = str(ref)
        hashes["reference_sha256"] = digest(ref)
    for h in ("source_sha256", "metadata_sha256", "reference_sha256"):
        if hashes.get(h) != item.get(h):
            raise ValueError("Wrong input bytes: " + h)
    item["seed"] = int(item["seed"])
    return item, hashes, meta


def public_status(status):
    """Keep the original outcome and a reproducible fingerprint, not machine-local solver logs."""
    code = str(status["code"])
    msg = str(status.get("message", ""))
    out = dict(success=status["success"], code=code, message_sha256=hashlib.sha256(msg.encode("utf-8")).hexdigest())
    if not status["success"]:
        # A printed option such as max_cpu_time=95 is not a timeout.
        patterns = (
            ("cpu_time_limit", r"maximum[\s_-]*cpu[\s_-]*time[\s_-]*exceeded|cpu time limit (?:reached|exceeded)"),
            ("wall_time_limit", r"maximum[\s_-]*wall[\s_-]*time[\s_-]*exceeded|wall[- ](?:clock|time) limit[^\n]{0,40}exceeded|exceeded (?:its |the )?wall[- ]time limit"),
            ("planning_deadline", r"planning_(?:deadline_exceeded|budget_exhausted)|planning deadline was reached|timed out"),
            ("invalid_number", r"invalid[\s_-]*number[\s_-]*detected"),
            ("step_error", r"error[\s_-]*in[\s_-]*step[\s_-]*computation"),
            ("iteration_limit", r"maximum[\s_-]*iterations[\s_-]*exceeded"),
            ("infeasible", r"infeasible[\s_-]*problem[\s_-]*detected"),
            ("restoration_failed", r"restoration[\s_-]*failed"),
        )
        for cause, pattern in patterns:
            if re.search(pattern, code + "\n" + msg, re.I):
                out["termination"] = cause
                break
    return out


def describe_outcome(row, status):
    row["planner_status"] = public_status(status)
    if row["success"]:
        return
    reason = str(row.get("failure_reason") or row["native_code"])
    if reason == status.get("message") or len(reason) > 400 or re.search(r"[\n\r]|[a-zA-Z]:[\\/]|/(?:home|Users|tmp)/", reason):
        reason = row["native_code"]
    cause = row["planner_status"].get("termination")
    row["failure_reason"] = cause + ": " + reason if cause else reason


def check_row(row):
    if row["success"] and not row["native_success"]:
        raise ValueError("Native failure was admitted")
    if row["scored"] != (row["success"] and row["closed_hit_count"] == 0):
        raise ValueError("Eligibility mismatch")
    if not row["scored"] and QUALITY_FIELDS.intersection(row):
        raise ValueError("An unscored trial carries a cost or loss")
    if row["success"] and not row.get("command_hash"):
        raise ValueError("Missing controller evidence")


def one(native, receipts, dst, name, expected, ident, stamp):
    item, inputs, meta = bind(native, receipts, name, expected, ident)
    folder = dst/"assessed"
    result = folder/(name+".json")
    archive = folder/(name+".mat")
    saved = dst/"checks"/(name+".json")
    if saved.exists():
        snap = read(saved)
        if (snap["run_sha256"] != stamp or snap["inputs"] != inputs
                or snap["result_sha256"] != digest(result)
                or snap["archive_sha256"] != (digest(archive) if archive.is_file() else None)):
            raise ValueError("Changed input, configuration or checkpoint. Use a new output folder.")
        row = read(result)
        if ((row["planner"], row["case_id"], row["trial"], row["seed"]) != expected
                or row["success"] != archive.exists()):
            raise ValueError("Invalid checkpoint identity or archive")
        check_row(row)
        return row, True
    # The checkpoint is written last. A process interrupted before this point
    # must solve again; neither a saved command nor an earlier score is loaded.
    tmp = archive.with_suffix(".pending.mat")
    row = score_record(item, tmp)
    row.update(ident)
    row.update(inputs)
    row["run_sha256"] = stamp
    describe_outcome(row, meta["planner_status"])
    for field in ("planner_sha256", "planner_source_sha256", "budget_ms", "has_output",
                  "stage_kind", "stages", "stage_status", "stage_limits_s", "search_attempted"):
        if field in meta:
            row[field] = meta[field]
    if not row["success"]:
        row["disposition"] = "rejected"
    elif not row["scored"]:
        row["disposition"] = "contact"
    else:
        row["disposition"] = "scored"
    check_row(row)
    if row["success"]:
        tmp.replace(archive)
        row["archive_sha256"] = digest(archive)
    elif archive.exists():
        raise ValueError("Unexpected replay file for a rejected trial")
    put(result, row)
    put(saved, dict(run_sha256=stamp, inputs=inputs, result_sha256=digest(result),
                    archive_sha256=row.get("archive_sha256")))
    return row, False


def run(native, receipts, dst, partial=False):
    begin = perf_counter()
    native, receipts, dst = (Path(p).resolve() for p in (native, receipts, dst))
    if native == receipts or dst in (native, receipts) or dst.is_relative_to(ROOT / "results"):
        raise ValueError("Use separate directories outside the published results")
    jobs, ident, size = prepare(native, receipts, partial)
    manifest = context(ident)
    stamp = hashlib.sha256(encode(manifest)).hexdigest()
    for d in (dst, dst/"assessed", dst/"checks"):
        d.mkdir(exist_ok=True, parents=True)
    cfg = dst/"evaluation.json"
    if cfg.exists() and read(cfg) != manifest:
        raise ValueError("The campaign, code, library, configuration or runtime changed")
    if not cfg.is_file():
        with cfg.open("xb") as f:
            f.write(encode(manifest) + b"\n")
    if any(p.stem not in jobs for p in (dst/"checks").glob("*.json")):
        raise ValueError("Unrelated trial checkpoints in this output folder")
    rows, resumed = [], 0
    for i, (name, expected) in enumerate(jobs.items(), 1):
        try:
            row, cached = one(native, receipts, dst, name, expected, ident, stamp)
        except Exception as exc:
            raise RuntimeError(f"{name}: {exc}") from exc
        rows.append(row)
        resumed += int(cached)
        if i % 25 == 0 or i == len(jobs):
            print(f"{i}/{len(jobs)} attempts, {resumed} matched checkpoints, "
                  f"{perf_counter()-begin:.1f} s", flush=True)
    metrics = dict(attempts=len(rows), expected=size, run_sha256=stamp,
                   outcomes=dict(Counter(row["disposition"] for row in rows)),
                   planner_exceptions=[key(row["planner"], row["case_id"], row["trial"]) for row in rows
                                       if row["native_code"] == "planner_exception"])
    if partial:
        # No tentative global best or losses from an incomplete denominator.
        put(dst/"partial.json", metrics)
    else:
        if metrics["planner_exceptions"]:
            put(dst/"incomplete.json", metrics)
            raise ValueError("Investigate planner exceptions before publication")
        summary, best = compare(rows)
        if set(best) != set(range(1, 13)):
            raise ValueError("A task has no contact-free cost reference")
        for row in rows:
            if row["scored"]:
                row["loss_percent"] = loss_percent(row, best[row["case_id"]]["cost"])
        compare(rows, verify=True)
        put(dst/"trials400.json", rows)
        put(dst/"summary.json", dict(summary=summary, best=best))
        metrics["trials_sha256"] = digest(dst/"trials400.json")
        metrics["summary_sha256"] = digest(dst/"summary.json")
        put(dst/"complete.json", metrics)
    return metrics


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    for option in ("native", "receipts", "out"):
        parser.add_argument("--" + option, required=True, type=Path)
    parser.add_argument("--partial", action="store_true", help="Checkpoint a subset, without rankings or losses")
    args = parser.parse_args()
    print(json.dumps(run(args.native, args.receipts, args.out, args.partial), indent=2))
