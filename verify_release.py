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
from direction_audit import summarize

def read(name):return json.loads((root/name).read_text(encoding='utf-8-sig'))
def near(a,b):
    if not math.isclose(a,b,abs_tol=1e-8,rel_tol=1e-10):raise ValueError((a,b))

def check(r):
    assert math.isfinite(r['planning_s']) and r['planning_s']>=0
    assert r['seed']==261210000+100*r['case_id']+r['trial']
    if not r['success']:
        assert str(r['failure_reason']).strip() and str(r['native_code']).strip()
        assert 'total_cost' not in r and 'loss_percent' not in r
        assert 'control_count' not in r and 'execution_s' not in r
        return
    assert r['solver_stage_s']<=100 and r['execution_s']>0 and r['reference_s']>0
    assert r['engine_sha256']==ENGINE
    assert 0<r['minimum_command_s']<=.10000001 and r['control_count']>0
    assert 0<=r['match_end_s']<=r['reference_s']+1e-8
    assert abs(r['final_steering_rad'])<=.700001
    stops=r['segment_stops']
    assert 1<=len(stops)<=r['segment_count'] and isinstance(r['progress_stalled'],bool)
    if not r['progress_stalled']:assert len(stops)==r['segment_count']
    for j,(idx,sign,clock,phase,speed,steer,gap,angular) in enumerate(stops):
        assert j==idx and abs(sign)==1 and clock>0 and abs(speed)<=1e-8 and abs(steer)<=.700001
        assert gap>=0 and 0<=angular<=math.pi+1e-9 and 0<=phase<=r['reference_s']+1e-8
        if j:assert sign==-stops[j-1][1] and clock>stops[j-1][2] and phase>=stops[j-1][3]-1e-8
    near(r['direction_violation_mps'],0)
    assert r['schedule_source']==('native_path' if r['kind']=='path' else 'signed_trajectory')
    assert 0<=r['gear_changes']<=r['executed_reversals']<r['segment_count']
    earlier=0.
    for begin,end,v in r['fixed_point_releases']:
        assert earlier<=begin and 0<end-begin<=cfg['control_dt_s']+1e-9
        assert end<=r['reference_s']+1e-9 and abs(v)<=1e-4
        earlier=end
    assert len(r['terminal_solves'])==len(stops)-int(r['progress_stalled'])
    for j,(idx,clock,phase,left,brake,tf) in enumerate(r['terminal_solves']):
        assert idx==j and 0<=left<=2.+1e-9 and tf>=max(.001,brake)-1e-9 and tf<=2.+1e-9
        near(clock+tf,stops[j][2])
        assert phase<=stops[j][3]+1e-9
    near(stops[-1][2],r['execution_s'])
    near(stops[-1][5],r['final_steering_rad'])
    assert r['closed_frame_count']>=r['execution_s']/.001-1e-6
    assert r['open_hit_count']==0 and abs(r['initial_steering_rad'])<=1e-6
    assert abs(r['initial_speed_mps'])<=1e-6
    assert max(map(abs,r['open_boundary_errors'][0]))<=1e-6
    assert abs(r['final_speed_mps'])<=cfg['rest_speed_mps']+1e-10
    if r['planner'] in OPT:assert r['open_pose_count']==400
    for field in ('open','closed'):
        n=r[field+'_hit_count'];d=r['open_pose_count' if field=='open' else 'closed_frame_count']
        assert isinstance(n,int) and 0<=n<=d and d>1
        near(n/d,r[field+'_collision_fraction'])
    near(10000*int(r['closed_hit_count']>0)+1000*r['closed_hit_count']/r['closed_frame_count'],r['closed_collision_penalty'])
    assert 0<=r['terminal_heading_error_rad']<=math.pi
    near(10000*(abs(r['terminal_dx_m'])+abs(r['terminal_dy_m'])),r['terminal_position_penalty'])
    near(10000*r['terminal_heading_error_rad'],r['terminal_heading_penalty'])
    assert not any(k in r for k in ('open_goal_penalty','open_start_penalty','open_collision_penalty','goal_visit'))
    near(cfg['time_weight']*r['execution_s'],r['tf_cost'])
    near(cfg['effort_weight']*r['effort_integral']+cfg['steering_weight']*r['steering_integral']+cfg['switch_weight']*r['gear_changes'],r['smoothness_cost'])
    for x,y,angle in r['open_boundary_errors']:
        assert max(abs(x),abs(y))<=.05+1e-8 and abs(angle)<=math.pi/180+1e-8
    factor=1+cfg['incomplete_progress_multiplier']*r['projected_uncompleted_fraction']**2
    near(factor,r['tracking_completion_multiplier'])
    near(cfg['tracking_weight']*(r['tracking_absolute_area_m2']+r['tracking_mean_squared_pose_gap'])*factor,r['tracking_penalty'])
    parts=('tf_cost','smoothness_cost','closed_collision_penalty','terminal_position_penalty','terminal_heading_penalty','tracking_penalty')
    assert all(r[k]>=0 for k in parts)
    near(sum(r[k] for k in parts),r['total_cost'])

def challenge_gates(path):
    """Make sure a changed start or a colliding submission cannot earn a score."""
    import numpy as np
    from scipy.io import loadmat
    from local_tracking import evaluate, validity, executed_penalties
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
    # Move a copy of the scene obstacle over an actual submitted node.
    import copy
    case=copy.deepcopy(c)
    x,y=a['submitted'][len(a['submitted'])//2,:2]
    case['obstacle']['obs']={'x':x+np.array([-1.,1.,1.,-1.]),'y':y+np.array([-1.,-1.,1.,1.])}
    out=evaluate(ref,case,a['submitted'],a['control_updates'])
    assert not out['valid'] and out['open_hit_count']>0 and 'total_cost' not in out
    for field,amount in [('x',.06),('y',-.06),('theta',math.radians(1.1))]:
        for idx in [-1,len(ref['t'])//2]:
            bad=copy.deepcopy(ref)
            bad[field][idx]+=amount if idx==-1 else 2
            assert not validity(bad,c)[0]
    bad=a['submitted'].copy()
    bad[-1,0]+=.15
    assert not evaluate(ref,c,bad,a['control_updates'])['valid']
    assert not evaluate(ref,c,a['submitted'][[0,-1]],a['control_updates'])['valid']
    # A smooth but different collision path must not conceal a submission.
    bad=a['submitted'].copy()
    bad[:,0]+=.20*np.sin(np.linspace(0,np.pi,len(bad)))
    assert not evaluate(ref,c,bad,a['control_updates'],mesh_t=a['mesh_t'])['valid']
    for field in ('phi','v'):
        changed=copy.deepcopy(ref)
        j=np.argmin(np.diff(ref['t']))+1
        changed[field][j]=.8 if field=='phi' else 2.7
        assert not validity(changed,c)[0]
    bad=copy.deepcopy(ref)
    for k in ('v','a','omega','phi'):bad[k]=np.zeros_like(bad[k])
    assert not validity(bad,c)[0]
    z=executed_penalties(-.001,.002,2*math.pi-.001,1,100)
    near(z['terminal_position_penalty'],30)
    near(z['terminal_heading_penalty'],10)
    near(z['closed_collision_penalty'],10010)
    near(executed_penalties(0,0,0,0,5)['closed_collision_penalty'],0)
    near(executed_penalties(0,0,0,1,100000)['closed_collision_penalty'],10000.01)
    near(loss_percent({'total_cost':10100.,'closed_collision_penalty':10010.},1000.),1001.)
    near(loss_percent({'total_cost':11200.,'closed_collision_penalty':10010.},1000.),1020.)

def verify_arcs(seed):
    import numpy as np
    # A point on a circle has a common instantaneous turning centre with its primitive.
    q=seed['initial_trajectory']
    t=seed['task']
    x,y,h=t['x0'],t['y0'],t['theta0']
    valid=np.zeros(len(q['v']),dtype=bool)
    for length,k in seed['raw']['primitives']:
        if abs(length)<=1e-10:continue
        phi=np.arctan(2.8*k)
        dx=q['x']-x
        dy=q['y']-y
        u=dx*np.cos(h)+dy*np.sin(h)
        v=dy*np.cos(h)-dx*np.sin(h)
        da=np.arctan2(np.sin(q['theta']-h),np.cos(q['theta']-h))
        if abs(k)<1e-12:
            segment=u
            close=(abs(v)<1e-7)&(abs(da)<1e-7)
            f=length
            g=0
        else:
            segment=da/k
            close=(abs(u-np.sin(da)/k)<1e-7)&(abs(v-(1-np.cos(da))/k)<1e-7)
            f=np.sin(length*k)/k
            g=(1-np.cos(length*k))/k
        valid|=close&(abs(q['phi']-phi)<1e-7)&(q['v']*length>0)&(segment*length>=-1e-7)&(abs(segment)<=abs(length)+1e-7)
        x+=np.cos(h)*f-np.sin(h)*g
        y+=np.sin(h)*f+np.cos(h)*g
        h+=length*k
    assert np.all(valid | (np.abs(q['v'])<1e-8))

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
    assert summarize(rows)==read('results/direction_audit.json')
    coverage=read('results/input_checks.json')
    assert coverage['engine_sha256']==ENGINE and coverage['checked']==sum(r['success'] for r in rows)
    assert set(coverage['by_planner'])==set(expected)
    for name,item in coverage['by_planner'].items():
        assert item['checked']==status['valid_by_method'][name]
        assert item['max_registration_m']<=.05 and item['max_registration_rad']<=math.pi/180
        assert item['min_poses']>=3
        if name in OPT:assert item['min_poses']==item['max_poses']==400
    keys={(r['planner'],r['case_id'],r['trial']):r for r in rows}
    assert len(rows)==len(keys)==status['trial_rows']==5736
    exceptions=read('results/solver_flags.json')
    overrides={(r['planner'],r['case_id'],r['trial']) for r in rows if r['success'] and not r['native_success']}
    assert len(exceptions)==len(overrides)
    for item in exceptions:
        key=(item['planner'],item['case_id'],item['trial'])
        overrides.remove(key)
        trial=keys[key]
        assert item['solver_success'] and item['solver_flag']==1 and item['open_eligible']
        assert item['wrapper_code']==trial['native_code']
        detail=item['dense_check']
        assert not detail['passed'] and detail['samples']==3193
        assert detail['max_point_potential']>item['constraint_tolerance']
        assert detail['max_ode_defect']<=item['mesh_tolerance']
        assert detail['max_bound_violation']<=item['constraint_tolerance']
        assert item['submitted_count']==trial['open_pose_count']==400
        assert item['submitted_contact_count']==trial['open_hit_count']==0
        assert item['closed_contact_frames']==trial['closed_hit_count']
    assert set(keys)=={(p,i,j) for p,n in expected.items() for i in range(1,13) for j in range(1,n+1)}
    assert Counter(r['planner'] for r in rows if r['success'])==status['valid_by_method']
    inventory=read('protocol/timing.json')
    assert set(inventory)==set(expected)
    assert sum(1 for r in rows if any(m['planner']==r['planner'] and m['in_narrative'] for m in methods))==4188
    shared=read('protocol/shared_search.json')
    assert len(set(shared['planners']))==22
    assert sum(m['in_narrative'] and m['planner'] in shared['planners'] for m in methods)==17
    assert all(m['adaptation'].strip() for m in methods)
    assert (root/'figures/survey-fig9.pdf').is_file()
    for r in rows:
        check(r)
        assert r['solver_stage_s']>=0
        near(r['seed_search_s'],shared['generation_wall_s'][str(r['case_id'])] if r['planner'] in shared['planners'] else 0)
        near(r['guidance_s'],shared['guidance_s'][str(r['case_id'])] if r['planner']=='HJBA' else 0)
        assert [f for f in ('seed_search_s','guidance_s')if r[f]>0]==inventory[r['planner']]['charged_inputs']
        near(r['planning_s'],r['seed_search_s']+r['solver_stage_s']+r['guidance_s'])
    totals,best=compare(rows,verify=True)
    for i,rec in best.items():
        contacts=[r for r in rows if r['case_id']==i and r['success'] and r['closed_hit_count']]
        assert all(r['total_cost']>rec['cost'] and r['loss_percent']>=100*10000/rec['cost']-1e-8 for r in contacts),i
    assert len(totals)==43 and len(best)==12
    for r in rows:
        if not r['success']:continue
        ref=best[r['case_id']]['cost']
        charge=10000*int(r['closed_hit_count']>0)+1000*r['closed_collision_fraction']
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
        assert not win['closed_hit_count'] and win['success'] and not win['progress_stalled']
        near(b['cost'],min(r['total_cost']for r in rows if r['case_id']==i and r['success'] and not r['closed_hit_count'] and not r['progress_stalled']))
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
        # Raw circular search steering may jump. Each moving sample must
        # correspond to its original tangent and the arc's signed curvature.
        verify_arcs(seed)
        near(seed['generation_wall_s'],seed['search_wall_s']+seed['certificate_wall_s'])
        h=loadmat(root/'data/hjba_guidance_1cm'/f'Case{i}.mat',simplify_cells=True)
        near(h['offline_wall_s'],shared['guidance_s'][str(i)])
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
            assert h['task']==task and h['base_report']['eligible_count']==len(h['candidate_poses'])
            assert not footprint_collision(h['candidate_poses'],h).any()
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
    subprocess.run([sys.executable,'-B',str(root/'protocol/build_guide.py'),'--check'],check=True)
    subprocess.run([sys.executable,'-B',str(root/'survey/audit.py')],check=True)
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
            for k,v in r.items():
                if isinstance(v,(float,int)):near(v,orig[k])
            np.testing.assert_allclose(r['segment_stops'],orig['segment_stops'],rtol=1e-9,atol=1e-8)
            for field in ('fixed_point_releases','terminal_solves'):
                np.testing.assert_allclose(r[field],orig[field],rtol=1e-9,atol=1e-8)
            covered.add(r['planner'])
        assert covered==set(expected)
        print(len(covered),'independent command replays matched the published scores.')

if __name__=='__main__':
    if not __debug__:raise SystemExit('Run without -O')
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--replay',action='store_true')
    verify(parser.parse_args().replay)
