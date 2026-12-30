"""Descriptive cross-checks of the trial ledger. These never feed the score or rank."""
import json
import math
from pathlib import Path


def summarize(rows):
    admitted = [r for r in rows if r['success']]
    scored = [r for r in admitted if r['scored']]
    def outside(r):
        return (max(abs(r['terminal_dx_m']), abs(r['terminal_dy_m'])) > 0.05
                or abs(r['terminal_heading_error_rad']) > math.radians(1))
    def tag(r):
        return f"{r['planner']}_{r['case_id']:02d}_{r['trial']:02d}"
    by_method = {}
    for p in sorted({r['planner'] for r in rows}):
        calls = [r for r in rows if r['planner'] == p]
        quality = [r for r in calls if r['scored']]
        by_method[p] = dict(calls=len(calls), admitted=sum(r['success'] for r in calls),
            scored=len(quality), scored_tasks=len({r['case_id'] for r in quality}),
            scored_outside_pose_window=sum(map(outside, quality)),
            deadline_incumbents=sum(r['native_code']=='native_incumbent' for r in calls),
            calls_with_shortening_counters=sum('shortening' in r['solver_evidence'] for r in calls))
    missing = [tag(r) for r in rows if not r['solver_evidence']]
    return dict(calls=len(rows), admitted=len(admitted), contact=len(admitted)-len(scored),
        scored=len(scored), diagnostic_pose_window=dict(axis_m=0.05, heading_degrees=1),
        scored_outside_pose_window=sum(map(outside, scored)),
        planners_with_scores_on_all_tasks=sum(v['scored_tasks']==12 for v in by_method.values()),
        executed_reversals_all=sum(r['executed_reversals'] for r in admitted),
        executed_reversals_scored=sum(r['executed_reversals'] for r in scored),
        charged_reversals_scored=sum(r['gear_changes'] for r in scored),
        scored_with_different_counts=sum(r['executed_reversals']!=r['gear_changes'] for r in scored),
        by_planner=by_method, missing_flags=missing,
        scored_outside_pose_window_ids=[tag(r) for r in scored if outside(r)])


if __name__ == '__main__':
    folder = Path(__file__).parent
    derived = summarize(json.loads((folder/'trials400.json').read_bytes()))
    if derived != json.loads((folder/'interpretation.json').read_bytes()):
        raise SystemExit('Coverage and endpoint diagnostics differ from the ledger')
    print(json.dumps({k:v for k,v in derived.items() if isinstance(v,int)},indent=2))
    print(len(derived['missing_flags']), 'calls without a separate solver flag')
