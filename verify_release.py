"""Verify the comparison and optionally replay an input from each implementation."""
from pathlib import Path
from statistics import fmean
from collections import Counter
import json, math, sys, argparse, hashlib
root=Path(__file__).resolve().parent
sys.path.insert(0,str(root/'scoring'))
from evaluate import replay, OPT
from local_tracking import CONFIG as cfg, ENGINE
from aggregate import compare

def read(name):return json.loads((root/name).read_text(encoding='utf-8-sig'))
def near(a,b):
    if not math.isclose(a,b,abs_tol=1e-8,rel_tol=1e-10):raise ValueError((a,b))

def check(r):
    assert math.isfinite(r['planning_s']) and r['planning_s']>=0
    assert r['seed']==261210000+100*r['case_id']+r['trial']
    if not r['success']:
        assert 'total_cost' not in r and 'loss_percent' not in r
        return
    assert r['planning_s']<=100 and r['tf_s']>0
    if r['planner'] in OPT:assert r['open_pose_count']==400
    for field in ('open','closed'):
        n=r[field+'_hit_count'];d=r['open_pose_count' if field=='open' else 'closed_frame_count']
        assert isinstance(n,int) and 0<=n<=d and d>1
        near(n/d,r[field+'_collision_fraction'])
        near(n/d*cfg[field+'_collision_weight'],r[field+'_collision_penalty'])
    near(cfg['time_weight']*r['tf_s'],r['tf_cost'])
    near(cfg['effort_weight']*r['effort_integral']+cfg['steering_weight']*r['steering_integral']+cfg['switch_weight']*r['gear_changes'],r['smoothness_cost'])
    for field,(x,y,angle) in zip(('open_start_penalty','open_goal_penalty'),r['open_boundary_errors'],strict=True):
        assert max(abs(x),abs(y))<=cfg['native_xy_validity_m']+1e-8 and abs(angle)<=cfg['native_heading_validity_rad']+1e-8
        near(cfg['boundary_weight']*((x*x+y*y)/cfg['boundary_xy_scale_m']**2+(angle/cfg['boundary_heading_scale_rad'])**2),r[field])
    factor=1+cfg['incomplete_progress_multiplier']*r['projected_uncompleted_fraction']**2
    near(factor,r['tracking_completion_multiplier'])
    near(cfg['tracking_weight']*(r['tracking_absolute_area_m2']+r['tracking_mean_squared_pose_gap'])*factor,r['tracking_penalty'])
    parts=('tf_cost','smoothness_cost','open_collision_penalty','closed_collision_penalty','open_start_penalty','open_goal_penalty','tracking_penalty')
    assert all(r[k]>=0 for k in parts)
    near(sum(r[k] for k in parts),r['total_cost'])

def verify(examples):
    methods=read('results/methods.json');status=read('results/completeness.json')
    registry=read('protocol/evaluated_methods.json')
    expected={m['planner']:m['trials'] for m in registry}
    assert status['engine_sha256']==ENGINE, 'Check out scoring sources with original line endings'
    assert len(methods)==len(registry)==len(expected)==43 and len(OPT)==21 and OPT<=set(expected)
    assert Counter(expected.values())=={1:28,30:15}
    assert {d.name for d in (root/'planners').iterdir() if d.is_dir()}==set(expected)
    assert {m['planner']:m['trials'] for m in methods}==expected
    assert all(m['in_corpus'] and m['citation'] and m['description'] for m in methods)
    assert sum(m['in_narrative'] for m in methods)==30
    rows=read('results/trials400.json')
    keys={(r['planner'],r['case_id'],r['trial']):r for r in rows}
    assert len(rows)==len(keys)==status['trial_rows']==5736
    assert set(keys)=={(p,i,j) for p,n in expected.items() for i in range(1,13) for j in range(1,n+1)}
    assert Counter(r['planner'] for r in rows if r['success'])==status['valid_by_method']
    for r in rows:check(r)
    totals,best=compare(rows,verify=True)
    assert len(totals)==43 and len(best)==12
    if (root/'SHA256SUMS').exists():
        for line in (root/'SHA256SUMS').read_text(encoding='utf8').splitlines():
            sha,name=line.split('  ',1)
            assert hashlib.sha256((root/name).read_bytes()).hexdigest()==sha,name
    print(len(rows),'trials,',sum(r['success'] for r in rows),'valid,',len(totals),'planners,',len(best),'case minima verified.')
    if examples:
        covered=set()
        for p in sorted((root/'results/examples').glob('*.mat')):
            r=replay(p);orig=keys[r['planner'],r['case_id'],r['trial']]
            assert r['success'] and orig['success']
            for k,v in r.items():
                if isinstance(v,(float,int)):near(v,orig[k])
            covered.add(r['planner'])
        assert covered==set(expected)
        print(len(covered),'independent command replays matched the published scores.')

if __name__=='__main__':
    if not __debug__:raise SystemExit('Run without -O')
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--replay',action='store_true')
    verify(parser.parse_args().replay)
