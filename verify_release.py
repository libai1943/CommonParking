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
    assert r['solver_stage_s']<=100 and r['execution_s']>0 and 0<=r['terminal_hold_s']<r['execution_s']
    assert abs(r['final_speed_mps'])<=cfg['rest_speed_mps']+1e-10
    if r['planner'] in OPT:assert r['open_pose_count']==400
    for field in ('open','closed'):
        n=r[field+'_hit_count'];d=r['open_pose_count' if field=='open' else 'closed_frame_count']
        assert isinstance(n,int) and 0<=n<=d and d>1
        near(n/d,r[field+'_collision_fraction'])
        near(n/d*cfg[field+'_collision_weight'],r[field+'_collision_penalty'])
    near(cfg['time_weight']*r['execution_s'],r['tf_cost'])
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
    visits=read('results/goal_visits.json')
    visits_by_id={(r['planner'],r['case_id'],r['trial']):r for r in visits}
    assert len(visits)==len(visits_by_id)==5304
    assert set(visits_by_id)=={k for k,r in keys.items() if r['success']}
    for r in visits:
        assert r['entered_pose']==(r['first_pose_s'] is not None)
        assert not r['entered_pose'] or r['entered_position']
        assert not r['final_pose'] or r['entered_pose']
        assert r['final_pose']==(max(abs(r['final_dx_m']),abs(r['final_dy_m']))<=.05+1e-10 and r['final_heading_error_deg']<=1+1e-10)
    assert sum(r['entered_position'] for r in visits)==5304
    assert sum(r['entered_pose'] for r in visits)==5299
    shared=read('protocol/shared_search.json')
    assert len(set(shared['planners']))==22
    assert sum(m['in_narrative'] and m['planner'] in shared['planners'] for m in methods)==17
    assert all(m['adaptation'].strip() for m in methods)
    assert (root/'figures/survey-fig9.pdf').is_file()
    for r in rows:
        check(r)
        assert r['solver_stage_s']>=0
        near(r['seed_search_s'],shared['generation_wall_s'][str(r['case_id'])] if r['planner'] in shared['planners'] else 0)
        near(r['planning_s'],r['seed_search_s']+r['solver_stage_s'])
    totals,best=compare(rows,verify=True)
    assert len(totals)==43 and len(best)==12
    import numpy as np
    from scipy.io import loadmat
    from scene_geometry import footprint_collision
    for i in range(1,13):
        seed=loadmat(root/'data/shared_seeds_1cm/f080'/f'Case{i}.mat',simplify_cells=True)
        near(seed['generation_wall_s'],shared['generation_wall_s'][str(i)])
        trial=keys['HA_CG',i,1]
        case=loadmat(root/'cases'/f'Case{i:02}.mat',simplify_cells=True)['caseData']
        with np.load(root/'figures/data'/f'HA_CG_{i:02}_01.npz') as data:
            path,profile=data['path'],data['profiles']
            assert np.isfinite(path).all() and np.isfinite(profile).all()
            task=case['task']
            for idx,fields in ((0,('x0','y0','theta0')),(-1,('xf','yf','thetaf'))):
                err=path[idx]-[task[k] for k in fields]
                assert max(abs(err[:2]))<.05 and abs(np.arctan2(np.sin(err[2]),np.cos(err[2])))<np.pi/180
            assert profile.shape==(1501,5) and np.all(np.diff(profile[:,0])>0)
            near(profile[-1,0],trial['execution_s'])
            mesh=data['mesh']
            assert mesh.shape==(400,3) and np.allclose(data['mesh_t'],np.linspace(0,data['mesh_t'][-1],400),rtol=0,atol=1e-10)
            assert int(footprint_collision(mesh,case).sum())==trial['open_hit_count']
            assert (root/'figures'/f'case-{i:02}.png').is_file()
    import subprocess
    subprocess.run([sys.executable,'-B',str(root/'results/build_readme.py'),'--check'],check=True)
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
            goal=visits_by_id[r['planner'],r['case_id'],r['trial']]
            for k,v in r['goal_visit'].items():
                if isinstance(v,float):near(v,goal[k])
                else:assert v==goal[k]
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
