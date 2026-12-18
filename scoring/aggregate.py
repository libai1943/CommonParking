"""Compute case minima, success, latency and equal-case mean percentage loss."""
from collections import defaultdict
from statistics import fmean
from pathlib import Path
import math, json, argparse

QUALITY_FIELDS=frozenset("""
    execution_s gear_changes tf_cost smoothness_cost effort_integral steering_integral
    tracking_absolute_area_m2 tracking_mean_squared_pose_gap projected_uncompleted_fraction
    tracking_completion_multiplier tracking_penalty terminal_dx_m terminal_dy_m
    terminal_heading_error_rad terminal_position_penalty terminal_heading_penalty
    total_cost loss_percent
""".split())

def eligible(row):
    """Admission is independent of execution quality."""
    return bool(row['success'] and row['closed_hit_count']==0)

def loss_percent(row, reference):
    """Compare a scored run to the best eligible individual run on its task."""
    if not eligible(row) or not row['scored']:
        raise ValueError('Unscored trials have no Loss')
    if not 0 < reference <= row['total_cost'] or not math.isfinite(row['total_cost']):
        raise ValueError('Invalid reference or execution cost')
    return 100*(row['total_cost']-reference)/reference

def leaderboard_key(planner,loss,success,seconds):
    """Use full precision. Put methods without a quality score last."""
    return (loss is None, loss if loss is not None else math.inf, -success, seconds, planner)

def compare(rows,verify=False):
    best={};cases=defaultdict(list);times=defaultdict(list);counts=defaultdict(int)
    execution=defaultdict(list);costs=defaultdict(list)
    for r in rows:
        i=r['case_id'];p=r['planner'];times[p].append(r['planning_s'])
        counts[p]+=int(r['success'])
        if r['scored'] is not eligible(r):
            raise ValueError((p,i,r['trial'],'incorrect scoring status'))
        if not r['scored']:
            if QUALITY_FIELDS.intersection(r):
                raise ValueError((p,i,r['trial'],'quality fields on unscored trial'))
            continue
        if i not in best or r['total_cost']<best[i]['cost']:
            best[i]=dict(cost=r['total_cost'],planner=p,trial=r['trial'])
    for r in rows:
        if not r['scored']:continue
        i=r['case_id'];p=r['planner']
        if i not in best: raise ValueError(f'No contact-free comparison baseline for case {i}')
        loss=loss_percent(r,best[i]['cost'])
        if verify and not math.isclose(loss,r['loss_percent'],abs_tol=1e-8,rel_tol=1e-10):
            raise ValueError((p,i,r['trial'],'incorrect loss'))
        cases[p,i].append(loss)
        execution[p,i].append(r['execution_s'])
        costs[p,i].append(r['total_cost'])
    summary=[]
    for p in sorted(times):
        means=[fmean(g) for (method,i),g in cases.items() if method==p]
        summary.append(dict(planner=p,valid=counts[p],attempts=len(times[p]),
            scored=sum(len(v) for (method,i),v in cases.items() if method==p),
            success_fraction=counts[p]/len(times[p]),mean_planning_s=fmean(times[p]),
            mean_execution_s=fmean(fmean(v) for (method,i),v in execution.items() if method==p) if means else None,
            mean_cost=fmean(fmean(v) for (method,i),v in costs.items() if method==p) if means else None,
            mean_loss_percent=fmean(means) if means else None,cases_with_loss=len(means)))
    summary.sort(key=lambda q:leaderboard_key(q['planner'],q['mean_loss_percent'],
                                              q['success_fraction'],q['mean_planning_s']))
    return summary,dict(sorted(best.items()))

if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('trials',nargs='?',type=Path,default=Path(__file__).resolve().parents[1]/'results/trials400.json')
    summary,best=compare(json.loads(parser.parse_args().trials.read_text(encoding='utf-8')))
    print(json.dumps(dict(summary=summary,best=best),indent=2,allow_nan=False))
