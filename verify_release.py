"""Verify the comparison and optionally replay an input from each implementation."""
from pathlib import Path
from collections import Counter
import json, math, sys, argparse, hashlib, re, subprocess
root=Path(__file__).resolve().parent
sys.path[:0]=[str(root/'scoring'),str(root/'results'),str(root/'protocol')]
from evaluate import replay, OPT
from local_tracking import CONFIG as cfg, ENGINE
from aggregate import compare,eligible,QUALITY_FIELDS
from audit_fresh import check_registry, check_scores, trial_key
from fresh_batch import registry, encode, digest
from source_manifest import source_manifest
from release_fresh import audits
from workbook import verify as verify_book
from workbook_data import sheet_data

def read(name):return json.loads((root/name).read_text(encoding='utf-8-sig'))
def near(a,b):
    if not math.isclose(a,b,abs_tol=1e-8,rel_tol=1e-10):raise ValueError((a,b))

def check(r):
    assert r['scored'] is eligible(r)
    if not r['scored']:assert not QUALITY_FIELDS.intersection(r)
    assert math.isfinite(r['planning_s']) and r['planning_s']>=0
    assert r['seed']==261210000+100*r['case_id']+r['trial']
    if not r['success']:
        assert str(r['failure_reason']).strip() and str(r['native_code']).strip()
        assert 'total_cost' not in r and 'loss_percent' not in r
        assert 'control_count' not in r and 'execution_s' not in r
        return
    assert r['solver_stage_s']<=100 and r['reference_s']>0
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
    assert 0<=r['executed_reversals']<r['segment_count']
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
    near(stops[-1][5],r['final_steering_rad'])
    assert r['closed_frame_count']>=stops[-1][2]/.001-1e-6
    assert r['open_hit_count']==0 and abs(r['initial_steering_rad'])<=1e-6
    assert abs(r['initial_speed_mps'])<=1e-6
    assert max(map(abs,r['open_boundary_errors'][0]))<=1e-6
    assert abs(r['final_speed_mps'])<=cfg['rest_speed_mps']+1e-10
    if r['planner'] in OPT:assert r['open_pose_count']==400
    for field in ('open','closed'):
        n=r[field+'_hit_count'];d=r['open_pose_count' if field=='open' else 'closed_frame_count']
        assert isinstance(n,int) and 0<=n<=d and d>1
        near(n/d,r[field+'_collision_fraction'])
    for x,y,angle in r['open_boundary_errors']:
        assert max(abs(x),abs(y))<=.05+1e-8 and abs(angle)<=math.pi/180+1e-8
    if not r['scored']:return
    assert QUALITY_FIELDS.issubset(r) and 0<=r['gear_changes']<=r['executed_reversals']
    near(stops[-1][2],r['execution_s'])
    assert 0<=r['terminal_heading_error_rad']<=math.pi
    near(10000*(abs(r['terminal_dx_m'])+abs(r['terminal_dy_m'])),r['terminal_position_penalty'])
    near(10000*r['terminal_heading_error_rad'],r['terminal_heading_penalty'])
    assert not any(k in r for k in ('open_goal_penalty','open_start_penalty','open_collision_penalty','goal_visit'))
    near(cfg['time_weight']*r['execution_s'],r['tf_cost'])
    near(cfg['effort_weight']*r['effort_integral']+cfg['steering_weight']*r['steering_integral']+cfg['switch_weight']*r['gear_changes'],r['smoothness_cost'])
    factor=1+cfg['incomplete_progress_multiplier']*r['projected_uncompleted_fraction']**2
    near(factor,r['tracking_completion_multiplier'])
    near(cfg['tracking_weight']*(r['tracking_absolute_area_m2']+r['tracking_mean_squared_pose_gap'])*factor,r['tracking_penalty'])
    parts=('tf_cost','smoothness_cost','terminal_position_penalty','terminal_heading_penalty','tracking_penalty')
    assert all(r[k]>=0 for k in parts)
    near(sum(r[k] for k in parts),r['total_cost'])

def challenge_gates(path):
    """Make sure a changed start or a colliding submission cannot earn a score."""
    import numpy as np
    from scipy.io import loadmat
    from local_tracking import evaluate, validity, terminal_terms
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
            if idx==-1:
                target={'x':'xf','y':'yf','theta':'thetaf'}[field]
                bad[field][idx]=c['task'][target]+amount
            else:
                bad[field][idx]+=2
            assert not validity(bad,c)[0]
    bad=a['submitted'].copy()
    bad[-1,0]=c['task']['xf']+.15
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
    z=terminal_terms(-.001,.002,2*math.pi-.001)
    near(z['terminal_position_penalty'],30)
    near(z['terminal_heading_penalty'],10)


def is_sha(value):
    return bool(re.fullmatch('[a-f0-9]{64}', value or ''))


def measurement_id(measured, policy, sources):
    """Bind the unmodified measurement records to their run and to this selection."""
    manifest=measured['manifest']
    # Preserve the frozen file's field order even if release JSON sorts nested keys.
    fields=('protocol','stage_limit_s','initializer','timing','random_seed','nodes',
            'planning_margin_m','scoring','solver','registry_sha256','settings_sha256')
    assert set(manifest)==set(fields)
    raw=(json.dumps({k:manifest[k] for k in fields},ensure_ascii=False,indent=2)+'\n').encode()
    run_id=hashlib.sha256(raw).hexdigest()
    assert run_id==policy['frozen_manifest_sha256']
    assert measured['files']==policy['files'] and all(is_sha(v) for v in measured['files'].values())
    assert measured['files']['protocol/evaluated_methods.json']==manifest['registry_sha256']
    assert is_sha(manifest['settings_sha256']) and is_sha(measured['shared'])
    assert measured['planners']==sources['planners'], 'Planner implementation differs from measurement'
    assert measured['settings']==read('protocol/selected_settings.json')
    assert measured['registry']==read('protocol/evaluated_methods.json')
    assert set(measured['settings'])==set(measured['planners'])
    current=read('protocol/live_run.json')
    for k in fields[:-2]:
        assert manifest[k]==current[k], ('Changed benchmark rule', k)
    return run_id


def verify_manifest(rows):
    path=root/'results/release_manifest.json'
    if not path.is_file():
        raise ValueError('A complete live release manifest is required before publication.')
    m=read(path)
    from measurement_sources import reference_sources
    sources,_=reference_sources(m)
    assert m['sources']==sources, 'Planner sources, cases or live protocol differ from the run'
    assert m['methods_sha256']==digest(root/'results/methods.json')
    complete=m['complete']
    # Check the shipped source files. A verification host need not have the
    # same binary or Python build as the computer that produced the ledger.
    names={'scoring/'+s for s in (
        'fresh_batch.py','evaluate.py','aggregate.py','submission.py','spatial.py',
        'fast_mpc.py','gear_segments.py','scene_geometry.py','local_tracking.py',
        'tracker_settings.json','mesh_methods.json','segment_nmpc.c',
        'ExportSceneReferences.m','ExportFreshReceipts.m','FreshFileHash.m')}
    names.update(p.relative_to(root).as_posix() for p in (root/'evaluation').rglob('*.m'))
    names.update({'scoring/AuditEvaluationClocks.m','BenchmarkConfig.m','LoadCase.m','protocol/evaluated_methods.json'})
    names.update(p.relative_to(root).as_posix() for p in (root/'scoring/evaluation_timing').rglob('*.m'))
    names.update(p.relative_to(root).as_posix() for p in (root/'cases').glob('Case*.mat'))
    shipped={n:digest(root/n) for n in names}
    if 'batches' in m:
        from measurement_sources import validate_batches
        identities = validate_batches(m, sources, shipped, rows)
        assert 'run_sha256' not in complete
        policies = [g['evaluator'] for g in m['batches'].values()]
    else:
        policy = m['evaluator']
        measured = m.get('measurement')
        if measured is None:
            measured_id = sources['manifest']
            assert policy['files']==shipped, 'Evaluator provenance differs'
        else:
            measured_id = measurement_id(measured, policy, sources)
            assert m['published_evaluator_files']==shipped, 'Current evaluation files differ'
        assert policy['frozen_manifest_sha256']==measured_id
        stamp=hashlib.sha256(encode(policy)).hexdigest()
        assert stamp==complete['run_sha256']
        identities={p:(policy,stamp,value) for p,value in sources['planners'].items()}
        policies=[policy]
    for policy in policies:
        assert policy['controller']==cfg and policy['engine_sha256']==ENGINE
        assert policy['configuration_id'].strip() and is_sha(policy['nmpc_binary_sha256'])
        for k in ('python','numpy','scipy','platform'):assert policy[k].strip()
        assert set(policy['files'])==names
        for n in names:
            if n.startswith('cases/') or n in ('BenchmarkConfig.m','LoadCase.m','scoring/tracker_settings.json'):
                assert policy['files'][n]==shipped[n], ('Changed evaluation input',n)
    assert not complete['planner_exceptions']
    assert complete['attempts']==complete['expected']==len(rows)==len(registry())
    assert complete['trials_sha256']==digest(root/'results/trials400.json')
    assert complete['summary_sha256']==digest(root/'results/summary.json')
    assert Counter(r['disposition'] for r in rows)==complete['outcomes']
    for r in rows:
        policy, stamp, implementation = identities[r['planner']]
        assert r['configuration_id']==policy['configuration_id']
        assert r['frozen_manifest_sha256']==policy['frozen_manifest_sha256'] and r['run_sha256']==stamp
        assert r['planner_source_sha256']==implementation
        for field in ('source_sha256','metadata_sha256','receipt_sha256'):
            assert is_sha(r[field]),(trial_key(r),field)
        if 'reference_sha256' in r:assert is_sha(r['reference_sha256'])
        if r['success']:
            assert is_sha(r['reference_sha256']) and is_sha(r['archive_sha256'])
        else:
            assert 'archive_sha256' not in r
    return m


def verify_timing(rows,expected):
    inventory=read('protocol/timing.json')
    search=read('protocol/shared_search.json')['planners']
    assert len(search)==len(set(search)) and set(search)<=set(expected)
    assert set(inventory)==set(expected)
    indexed=set(search)
    for p,item in inventory.items():
        fields=item['charged_inputs']
        assert fields in ([],['seed_search_s'],['guidance_s']),p
        if p in indexed:assert fields==['seed_search_s'],p
    for r in rows:
        p=r['planner']
        charged=[k for k in ('seed_search_s','guidance_s') if r[k]>0]
        declared=inventory[p]['charged_inputs']
        # A failed prerequisite can stop before entering a declared stage.
        # A successful output must show the entire declared sequence.
        if r['native_success'] or charged:
            assert charged==declared,trial_key(r)
        if r['stage_kind']=='hybrid_search':
            assert p in indexed,trial_key(r)
        if p in indexed and r['native_success']:
            assert r['stage_kind']=='hybrid_search',trial_key(r)
        near(sum(r[k] for k in ('solver_stage_s','seed_search_s','guidance_s')),r['planning_s'])


def verify_plots(records):
    import numpy as np
    from scipy.io import loadmat
    from scene_geometry import footprint_collision
    for i in range(1,13):
        trial=records['HA_CG',i,1]
        assert trial['success']
        case=loadmat(root/'cases'/f'Case{i:02}.mat',simplify_cells=True)['caseData']
        with np.load(root/'figures/data'/f'HA_CG_{i:02}_01.npz',allow_pickle=False) as data:
            assert set(data)=={'path','mesh','mesh_t','profiles','reference'}
            assert all(np.isfinite(data[k]).all() for k in data)
            path,profile,ref=data['path'],data['profiles'],data['reference']
            assert path.ndim==2 and path.shape[1]==3 and len(path)>=3
            assert ref.ndim==2 and ref.shape[1]==6 and len(ref)>=3
            assert np.all(np.diff(ref[:,0])>0)
            near(ref[0,0],0.);near(ref[-1,0],trial['reference_s'])
            near(ref[0,4],trial['initial_speed_mps']);near(ref[0,5],trial['initial_steering_rad'])
            near(ref[-1,5],trial['nominal_end_steering_rad'])
            for idx,fields in ((0,('x0','y0','theta0')),(-1,('xf','yf','thetaf'))):
                for pose in (path[idx],ref[idx,1:4]):
                    err=pose-[case['task'][k] for k in fields]
                    assert max(abs(err[:2]))<=.05+1e-8 and abs(np.arctan2(np.sin(err[2]),np.cos(err[2])))<=np.pi/180+1e-8
            assert profile.shape==(1501,5) and np.all(np.diff(profile[:,0])>0)
            near(profile[0,0],0.)
            near(profile[-1,0],trial['segment_stops'][-1][2])
            near(profile[-1,2],trial['final_speed_mps'])
            if trial['scored']:
                near(profile[-1,0],trial['execution_s'])
                near(profile[-1,3]-case['task']['xf'],trial['terminal_dx_m'])
                near(profile[-1,4]-case['task']['yf'],trial['terminal_dy_m'])
            mesh,mt=data['mesh'],data['mesh_t']
            assert mesh.shape==(400,3) and mt.shape==(400,) and mt[-1]>0
            assert np.allclose(mt,np.linspace(0,mt[-1],400),rtol=0,atol=1e-10)
            assert int(footprint_collision(mesh,case).sum())==trial['open_hit_count']
            assert (root/'figures'/f'case-{i:02}.png').is_file()
    assert (root/'figures/survey-fig9.pdf').is_file()


def verify_examples(rows,manifest,do_replay):
    import numpy as np
    by_tag={trial_key(r):r for r in rows}
    submitted={r['planner'] for r in rows}
    admitted={r['planner'] for r in rows if r['success']}
    scored={r['planner'] for r in rows if r['scored']}
    assert manifest['no_admitted_example']==sorted(submitted-admitted)
    covered=set()
    for path in sorted((root/'results/examples').glob('*.mat')):
        orig=by_tag[path.stem]
        p=orig['planner']
        assert p not in covered and orig['success'] and digest(path)==orig['archive_sha256'],path
        if p in scored:assert orig['scored'],path
        covered.add(p)
        if not do_replay:continue
        challenge_gates(path)
        r=replay(path)
        assert r['success'] and r['planner']==p and trial_key(r)==path.stem
        assert r['command_hash']==orig['command_hash']
        for k,v in r.items():
            if isinstance(v,(float,int)):near(v,orig[k])
        for field in ('segment_stops','fixed_point_releases','terminal_solves','open_boundary_errors'):
            np.testing.assert_allclose(r[field],orig[field],rtol=1e-9,atol=1e-8)
    assert scored<=covered<=admitted,sorted(scored-covered)
    if do_replay:print(len(covered),'command replays matched the published calls.')


def verify(examples):
    methods=read('results/methods.json')
    expected=check_registry(methods)
    assert len(OPT)==len(read('scoring/mesh_methods.json')) and set(OPT)<=set(expected)
    assert {d.name for d in (root/'planners').iterdir() if d.is_dir()}==set(expected)
    rows=read('results/trials400.json')
    manifest=verify_manifest(rows)
    schedule=registry()
    assert len(rows)==len(schedule)==12*sum(expected.values())
    assert [trial_key(r) for r in rows]==sorted(schedule)
    records={(r['planner'],r['case_id'],r['trial']):r for r in rows}
    assert len(records)==len(rows)
    for r in rows:
        assert tuple(r[k] for k in ('planner','case_id','trial','seed'))==schedule[trial_key(r)]
        check_scores(r)
        check(r)
    verify_timing(rows,expected)
    totals,best=compare(rows,verify=True)
    assert len(totals)==len(expected) and set(best)==set(range(1,13))
    assert read('results/summary.json')==dict(summary=totals,best={str(i):v for i,v in best.items()})
    for i,rec in best.items():
        win=records[rec['planner'],i,rec['trial']]
        assert win['scored'] and not win['closed_hit_count'] and win['success']
        near(rec['cost'],min(r['total_cost'] for r in rows if r['case_id']==i and r['scored']))
    for name,obj in audits(rows,totals).items():
        assert read('results/'+name+'.json')==obj,name
    flags=read('results/solver_flags.json')
    assert all(not row['admitted'] or (row['native_success'] and
           row.get('mesh',{}).get('passed',1)==1) for row in flags.values())
    verify_plots(records)
    verify_examples(rows,manifest,examples)
    verify_book(root/'results/CommonParking.xlsx',sheet_data(rows,methods,totals,best))
    for script,opts in [('results/build_readme.py',['--check']),('protocol/build_guide.py',['--check']),('survey/audit.py',[])]:
        subprocess.run([sys.executable,'-B',str(root/script),*opts],cwd=root,check=True)
    if (root/'SHA256SUMS').exists():
        for line in (root/'SHA256SUMS').read_text(encoding='utf8').splitlines():
            sha,name=line.split('  ',1)
            assert (root/name).resolve().is_relative_to(root) and digest(root/name)==sha,name
    print(len(rows),'trials,',sum(r['success'] for r in rows),'admitted,',sum(r['scored'] for r in rows),
          'scored,',len(totals),'planners,',len(best),'case minima verified.')


if __name__=='__main__':
    if not __debug__:raise SystemExit('Run without -O')
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--replay',action='store_true')
    verify(parser.parse_args().replay)
