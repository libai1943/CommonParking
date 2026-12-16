"""Verify the comparison and optionally replay an input from each implementation."""
from pathlib import Path
from statistics import fmean
from collections import Counter
import json, math, sys, argparse, hashlib
root=Path(__file__).resolve().parent
sys.path.insert(0,str(root/'scoring'))
from evaluate import replay, OPT
from local_tracking import CONFIG as cfg, ENGINE
from aggregate import compare,loss_percent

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
    assert r['open_hit_count']==0 and abs(r['initial_steering_rad'])<=1e-6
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

def challenge_gates(path):
    """Make sure a changed start or a colliding submission cannot earn a score."""
    import numpy as np
    from scipy.io import loadmat
    from local_tracking import evaluate, validity, boundary_penalty
    a=loadmat(path,simplify_cells=True)
    ref=a['reference']
    c=a['caseData']
    assert validity(ref,c)[0]
    for field in ('x','y','theta','v','phi'):
        bad=ref.copy()
        bad[field]=ref[field].copy()
        bad[field][0]+=.001
        assert not validity(bad,c)[0],field
    changed=a['submitted'].copy()
    changed[0,2]+=.001
    out=evaluate(ref,c,changed,a['control_updates'])
    assert not out['valid'] and 'First submitted' in out['failure_reason']
    touched=a['submitted'].copy()
    obs=c['obstacle']['obs']
    ob=obs if isinstance(obs,dict) else obs[0]
    touched[len(touched)//2,:2]=[np.mean(ob['x']),np.mean(ob['y'])]
    out=evaluate(ref,c,touched,a['control_updates'])
    assert not out['valid'] and out['open_hit_count']>0 and 'total_cost' not in out
    near(boundary_penalty(np.array([.001,0,0])),1.)
    near(cfg['closed_collision_weight']*.01,10.)
    near(loss_percent({'total_cost':900., 'closed_collision_penalty':10.},1000.),1.)
    near(loss_percent({'total_cost':1100., 'closed_collision_penalty':10.},1000.),10.)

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
    assert len(visits)==len(visits_by_id)==sum(r["success"] for r in rows)
    assert set(visits_by_id)=={k for k,r in keys.items() if r['success']}
    for r in visits:
        assert r['entered_pose']==(r['first_pose_s'] is not None)
        assert not r['entered_pose'] or r['entered_position']
        assert not r['final_pose'] or r['entered_pose']
        assert r['final_pose']==(max(abs(r['final_dx_m']),abs(r['final_dy_m']))<=.05+1e-10 and r['final_heading_error_deg']<=1+1e-10)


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
    for r in rows:
        if not r['success']:continue
        ref=best[r['case_id']]['cost']
        charge=1000*r['closed_collision_fraction']
        near(r['loss_percent'],100*(max(0,r['total_cost']-charge-ref)+charge)/ref)
        assert not r['closed_hit_count'] or r['loss_percent']>0
    audit=read('results/initial_states.json')
    assert set(audit)==set(expected)
    for name in expected:
        subset=[r for r in rows if r['planner']==name and r['success']]
        assert audit[name]['scored']==len(subset)
        if subset:
            near(audit[name]['max_abs_steer_rad'],max(abs(r['initial_steering_rad'])for r in subset))
            near(audit[name]['max_abs_speed_mps'],max(abs(r['initial_speed_mps'])for r in subset))
            assert max(audit[name][k]for k in ['max_abs_speed_mps','max_abs_steer_rad','max_abs_xy_m','max_abs_heading_rad','max_abs_submitted_xy_m','max_abs_submitted_heading_rad','max_abs_first_check_component'])<=1e-6
    for i,b in best.items():
        win=keys[b['planner'],i,b['trial']]
        assert not win['closed_hit_count'] and win['success']
        near(b['cost'],min(r['total_cost']for r in rows if r['case_id']==i and r['success'] and not r['closed_hit_count']))
    import numpy as np
    from scipy.io import loadmat
    from scene_geometry import footprint_collision
    for i in range(1,13):
        seed=loadmat(root/'data/shared_seeds_1cm/f080'/f'Case{i}.mat',simplify_cells=True)
        warm=seed['initial_trajectory']
        assert len(warm['t'])==400 and np.max(np.abs(np.diff(warm['t'],2)))<1e-8
        assert abs(warm['phi'][0])<1e-8 and max(abs(warm['v'][[0,-1]]))<1e-8
        step=np.diff(warm['t'])
        assert min(step)>0
        assert np.max(abs(np.diff(warm['phi']))/step)<=.5+1e-6
        assert np.max(abs(np.diff(warm['v']))/step)<=1+1e-6
        assert np.max(abs(warm['phi']))<=.7+1e-6 and np.max(abs(warm['v']))<=2.5+1e-6
        signs=np.sign(warm['v'][abs(warm['v'])>1e-7])
        ds=seed['raw']['primitives'][:,0]
        assert np.array_equal(signs[np.r_[True,np.diff(signs)!=0]],np.sign(ds[abs(ds)>1e-10])[np.r_[True,np.diff(np.sign(ds[abs(ds)>1e-10]))!=0]])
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
            challenge_gates(p)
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
