"""Compare two independent measurements by their registered trial IDs.

python -B results/contrast_trials.py --candidate /release/results/trials400.json
    --baseline /saved/trials400.json --out /other/private-comparison

Inputs are joined by planner, case and trial, never by order. Missing, duplicate
and mis-seeded calls are reported separately and excluded from paired deltas.
"""
import argparse
from collections import Counter, defaultdict
from statistics import fmean
from pathlib import Path
import math
import sys
import re
import json

sys.path.insert(0,str(Path(__file__).resolve().parent))
from audit_fresh import ROOT, trial_key, check_scores, require
from fresh_batch import registry, digest, read, put, STAGES
from aggregate import compare

TIMES = (*STAGES,'planning_s')


def disposition(r):
    return 'scored' if r['scored'] else 'contact' if r['success'] else 'rejected'


def timeout(r):
    clocks = [k for k in STAGES if r.get(k,0) > 100]
    native = r.get('planner_status') or {}
    if clocks:
        return 'stage_overrun:' + ','.join(clocks)
    cause = native.get('termination')
    if cause in ('planning_deadline','cpu_time_limit','wall_time_limit'):
        return cause
    if not cause and not r.get('native_success', False):
        status = ' '.join(str(v) for v in (r.get('native_code'),r.get('failure_reason'),native.get('message')))
        if re.search(r'deadline|timed?[\s_-]*out|budget[\s_-]*(?:expired|exceeded)|maximum[\s_-]*(?:cpu|wall)[\s_-]*time[\s_-]*exceeded|wall[- ](?:clock|time) limit[^\n]{0,40}exceeded|exceeded (?:its |the )?wall[- ]time limit',status,re.I):
            return 'reported_timeout'
    return ''


def compact(r):
    return dict(seed=r['seed'],status=disposition(r),code=r.get('native_code'),native_success=r.get('native_success'),
        failure=r.get('failure_reason'),timeout=timeout(r) or None,stage_kind=r.get('stage_kind'),
        **{k:r.get(k) for k in (*TIMES,'total_cost','loss_percent','closed_hit_count','open_hit_count','command_hash')})


def align(rows, expected, label):
    index, issues = defaultdict(list), []
    for pos,r in enumerate(rows):
        try:
            t = trial_key(r)
        except (ValueError,TypeError,KeyError):
            issues.append(dict(dataset=label,row=pos,issue='invalid_identity'))
            continue
        index[t].append((pos,r))
    matched = {}
    for t in sorted(set(index)|set(expected)):
        records = index[t]
        if t not in expected:
            issue = 'unregistered'
        elif not records:
            issue = 'missing'
        elif len(records)>1:
            issue = 'duplicate'
        elif records[0][1].get('seed') != expected[t][3]:
            issue = 'wrong_seed'
        else:
            matched[t] = records[0][1]
            continue
        issues.append(dict(dataset=label,tag=t,issue=issue,rows=[pos for pos,r in records],
            seeds=[r.get('seed') for pos,r in records],expected_seed=expected[t][3] if t in expected else None))
    return matched,issues


def differences(before, after, expected):
    a, left = align(before,expected,'baseline')
    b, right = align(after,expected,'candidate')
    paired, timing, failures, deadlines = [], [], [], []
    for t in sorted(b.keys() & a.keys()):
        old, new = a[t], b[t]
        delta = {k:new[k]-old[k] for k in TIMES}
        changes = [k for k in ('success','native_success','native_code','scored','closed_hit_count',
                                'failure_reason','open_hit_count','command_hash') if old.get(k)!=new.get(k)]
        for label,r in (('baseline',old),('candidate',new)):
            if (not all(math.isfinite(r[k]) and r[k]>=0 for k in TIMES) or
                    abs(sum(r[k] for k in STAGES)-r['planning_s'])>1e-8):
                timing.append(dict(tag=t,dataset=label,issue='clock_mismatch',record=compact(r)))
            if timeout(r):
                deadlines.append(dict(tag=t,dataset=label,record=compact(r)))
        item = dict(tag=t,planner=new['planner'],case_id=new['case_id'],trial=new['trial'],delta_s=delta,
                    changes=changes,baseline=compact(old),candidate=compact(new))
        paired.append(item)
        if not old['success'] or not new['success'] or old['scored'] != new['scored']:
            failures.append(item)
    groups = defaultdict(list)
    for pair in paired:
        groups[pair['planner']].append(pair)
    def summarize(items):
        return dict(paired=len(items),
            changes=dict(Counter(k for row in items for k in row['changes'])),
            transitions=dict(Counter(row['baseline']['status']+' -> '+row['candidate']['status'] for row in items)),
            mean_delta_s={k:fmean(row['delta_s'][k] for row in items) for k in TIMES},
            **{name:dict(success=sum(row[name]['status']!='rejected' for row in items),
                         scored=sum(row[name]['status']=='scored' for row in items),
                         timeouts=sum(bool(row[name]['timeout']) for row in items),
                         native_codes=dict(Counter(row[name]['code'] for row in items)),
                         mean_s={k:fmean(row[name][k] for row in items) for k in TIMES})
               for name in ('baseline','candidate')})
    summary = dict(expected=len(expected),pairs=len(paired),misalignment=len(left+right),
                   mismatched_clocks=len(timing),timeout_records=len(deadlines),
                   planners={k:summarize(v) for k,v in groups.items()})
    duplicates = []
    random_case_evidence = []
    for label,index in [('baseline',a),('candidate',b)]:
        observed, repeats = defaultdict(list), defaultdict(list)
        for tag,r in index.items():
            for field in STAGES[:2]:
                if r[field] > 0:
                    observed[(r['case_id'],field,r[field])].append(tag)
            repeats[r['planner'],r['case_id']].append(r)
        for (i,k,t), tags in observed.items():
            if len(tags)>1:
                # Identical elapsed times can arise from timer resolution. Flag for inspection only.
                duplicates.append(dict(dataset=label,case_id=i,clock=k,seconds=t,tags=sorted(tags)))
        for (p,i), group in repeats.items():
            if len(group)<=1: continue
            commands={r['command_hash'] for r in group if r.get('command_hash')}
            samples={r['first_stage_evidence']['sample_indices_sha256'] for r in group
                     if r.get('first_stage_evidence',{}).get('sample_indices_sha256')}
            random_case_evidence.append(dict(dataset=label,planner=p,case_id=i,attempts=len(group),
                distinct_seeds=len({r['seed'] for r in group}),admitted=sum(r['success'] for r in group),
                distinct_command_hashes=len(commands),distinct_first_stage_samples=len(samples) if samples else None,
                distinct_scores=len({r.get('total_cost') for r in group if r['scored']})))
    return dict(summary=summary,misalignment=left+right,clock_mismatches=timing,
                timeouts=deadlines,failures_and_admissions=failures,paired_trials=paired,
                same_first_stage_seconds=duplicates,repeat_evidence=random_case_evidence)


def audit(candidate, baseline, out):
    out, candidate, baseline = out.resolve(), candidate.resolve(), baseline.resolve()
    require(candidate!=baseline and not out.is_relative_to(ROOT) and not out.is_relative_to(candidate.parent.parent)
            and not out.is_relative_to(baseline.parent) and (not out.exists() or not any(out.iterdir())),
            'Use distinct inputs and an empty, independent audit directory')
    rows = read(candidate)
    info = differences(read(baseline),rows,registry())
    out.mkdir(parents=True,exist_ok=True)
    for name,obj in info.items():
        put(out/(name+'.json'),obj)
    put(out/'inputs.json',dict(candidate_sha256=digest(candidate),baseline_sha256=digest(baseline)))
    print(json.dumps({k:v for k,v in info['summary'].items() if k != 'planners'}))
    require(not info['misalignment'] and not info['clock_mismatches'], 'See private comparison issues')
    for r in rows:
        try:
            check_scores(r)
        except Exception as exc:
            raise ValueError(f'{trial_key(r)}: {exc}') from exc
    compare(rows,verify=True)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ('candidate','baseline','out'):
        parser.add_argument('--'+name,type=Path,required=True)
    args = parser.parse_args()
    audit(args.candidate,args.baseline,args.out)
