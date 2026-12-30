"""Summarize signed reference runs and physical stops from the published trial ledger."""
from pathlib import Path
from collections import defaultdict
import json

ROOT=Path(__file__).resolve().parents[1]

def summarize(rows):
    groups=defaultdict(list)
    for r in rows:
        if r['success']:
            groups[r['planner']].append(r)
    def audit(group):
        stops=[s for r in group for s in r['segment_stops']]
        return dict(
            references=len(group),
            reference_runs=sum(r['segment_count'] for r in group),
            terminal_solutions=sum(len(r['terminal_solves']) for r in group),
            recorded_stops=len(stops),
            completed_all_runs=sum(not r['progress_stalled'] and
                                   len(r['terminal_solves'])==r['segment_count'] for r in group),
            largest_abs_stop_speed_mps=max(abs(s[4]) for s in stops),
            largest_opposite_speed_mps=max(r['direction_violation_mps'] for r in group),
            executed_reversals=sum(r['executed_reversals'] for r in group),
            scored=sum(r['scored'] for r in group),
            executed_reversals_scored=sum(r['executed_reversals'] for r in group if r['scored']),
            scored_with_different_counts=sum(r['executed_reversals'] != r['gear_changes']
                                             for r in group if r['scored']),
            charged_reversals=sum(r['gear_changes'] for r in group if r['scored']),
            trials_with_clock_release=sum(bool(r['fixed_point_releases']) for r in group),
            clock_releases=sum(len(r['fixed_point_releases']) for r in group),
            reference_types=sorted({r['schedule_source'] for r in group}))
    ok=[r for r in rows if r['success']]
    return dict(engine_sha256=ok[0]['engine_sha256'],all_simulated=audit(ok),
                by_source={k:audit([r for r in ok if r['schedule_source']==k])
                           for k in sorted({r['schedule_source'] for r in ok})},
                by_planner={k:audit(v) for k,v in sorted(groups.items())})

if __name__=='__main__':
    source=ROOT/'results'/'trials400.json'
    summary=summarize(json.loads(source.read_bytes()))
    (source.parent/'direction_audit.json').write_bytes((json.dumps(summary,indent=2)+'\n').encode())
