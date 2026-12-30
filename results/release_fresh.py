"""Verify a complete live campaign and stage a new publication in an empty directory.

python -B results/release_fresh.py --run /path/to/campaign --out /path/to/publication
Requires the same evaluation environment as scoring/fresh_batch.py. Incomplete
or mixed campaigns cannot produce a release. No archived results are inputs.
"""
import argparse
from collections import Counter, defaultdict
from pathlib import Path
from statistics import fmean
from hashlib import sha256
import shutil
import sys
import json

sys.path.insert(0,str(Path(__file__).resolve().parent))
from audit_fresh import ROOT, trial_key, verify_inputs, near, require, check_registry
from fresh_batch import read, put, digest, key, STAGES
from local_tracking import evaluate, reference_matrix, ENGINE
from evaluate import verify_case, replay, OPT
from submission import submitted
from direction_audit import summarize
from interpretation import summarize as coverage_diagnostics
from render_tables import render_tables
from workbook_data import sheet_data
import numpy as np
from scipy.io import loadmat


def geometry(path, case_data, raw_path, r):
    """Replay only the new trial's retained commands for plotting, without solving again."""
    p = case_data['submitted']
    mt = case_data['mesh_t']
    require(p.shape == (400,3) and mt.shape == (400,) and mt[-1] > 0 and
            np.allclose(mt, np.linspace(0,mt[-1],400), rtol=0, atol=1e-10), 'Wrong HA*+CG mesh')
    ref = case_data['reference']
    case = case_data['caseData']
    verify_case(case)
    require(case_data['planner']=='HA_CG' and case_data['case_id']==case['id']==r['case_id']
            and r['planner']=='HA_CG' and case_data['trial']==r['trial']==1, 'Wrong plot source')
    controls = np.atleast_2d(case_data['control_updates'])
    require(sha256(controls.tobytes()).hexdigest() == r['command_hash'], 'Wrong controller commands')
    result = evaluate(ref,case,p,controls,keep_trace=True,mesh_t=mt)
    require(result['valid'] and r['success'], 'Cannot plot an unadmitted reference')
    for k in ('open_hit_count','closed_frame_count','closed_hit_count','scored','progress_stalled'):
        require(result[k]==r[k], 'Controller replay differs at '+k)
    tr, prog = result['trace'], result['match_times']
    if r['scored']:
        near(result['total_cost'], r['total_cost'])
        near(tr[-1,0], r['execution_s'])
    t,z = reference_matrix(ref)
    require(np.all(np.diff(tr[:,0])>0) and np.all(np.diff(prog)>=-1e-8), 'Nonmonotone trace')
    s = np.linspace(0.,tr[-1,0],1501)
    progress = np.interp(s,tr[:,0],prog)
    profiles = np.column_stack([s,np.interp(progress,t,z[:,3]),
        *[np.interp(s,tr[:,0],tr[:,i]) for i in (4,1,2)]])
    data = dict(path=raw_path,mesh=p,mesh_t=mt,profiles=profiles,reference=np.c_[t,z[:,:5]])
    require(all(np.isfinite(a).all() for a in data.values()), 'Invalid figure data')
    require(raw_path.ndim==2 and raw_path.shape[1]==3 and len(raw_path)>=3, 'Invalid planner path')
    for index, cols in [(0,('x0','y0','theta0')),(-1,('xf','yf','thetaf'))]:
        dx,dy,dh = raw_path[index]-np.array([case['task'][k] for k in cols])
        require(max(abs(dx),abs(dy)) <= .05+1e-8 and
                abs(np.arctan2(np.sin(dh),np.cos(dh))) <= np.pi/180+1e-8, 'Invalid plot endpoints')
    np.savez_compressed(path, **data)


def plot_sources(run, out, rows):
    out.mkdir(parents=True)
    by_tag = {trial_key(r): r for r in rows}
    for i in range(1,13):
        tag = key('HA_CG',i,1)
        r = by_tag[tag]
        require(r['success'], tag+': no accepted trace to plot')
        native = run/'native'/(tag+'.mat')
        archive = run/'evaluated'/'assessed'/(tag+'.mat')
        require(digest(native)==r['source_sha256'] and digest(archive)==r['archive_sha256'],
                tag+': changed source')
        raw = loadmat(native,simplify_cells=True,variable_names='result')['result']
        a = loadmat(archive,simplify_cells=True)
        poses,mt = submitted(raw)
        require(np.array_equal(poses,a['submitted']) and np.array_equal(mt,a['mesh_t']),
                tag+': plot mesh disagrees with submission')
        xyz = np.column_stack([raw['path'][k] for k in ('x','y','theta')])
        geometry(out/(tag+'.npz'),a,xyz,r)


def audits(rows, totals):
    counts = check_registry(read(ROOT/'results/methods.json'))
    expected = {key(p, c, t) for p, n in counts.items() for c in range(1,13) for t in range(1,n+1)}
    require(len(rows) == len(expected) and {trial_key(r) for r in rows} == expected,
            'Audit requires every registered trial exactly once')
    require(len(totals) == len(counts) and {q['planner'] for q in totals} == counts.keys(),
            'Summary does not match registered methods')
    by_name = defaultdict(list)
    for r in rows:
        by_name[r['planner']].append(r)
    coverage, starts, clock = {}, {}, {}
    admitted = {q['planner']:q['valid'] for q in totals}
    scored = {q['planner']:q['scored'] for q in totals}
    for name, calls in by_name.items():
        valid = [r for r in calls if r['success']]
        def maximum(k):
            return max((abs(r[k]) for r in valid),default=None)
        coverage[name] = dict(checked=len(valid),max_registration_m=maximum('registration_xy_m'),
            max_registration_rad=maximum('registration_yaw_rad'),
            min_poses=min((r['open_pose_count'] for r in valid),default=None),
            max_poses=maximum('open_pose_count'))
        first = [r['open_boundary_errors'][0] for r in valid]
        starts[name] = dict(admitted=len(valid),attempts=len(calls),
            max_abs_speed_mps=maximum('initial_speed_mps'),max_abs_steer_rad=maximum('initial_steering_rad'),
            max_abs_xy_m=max((max(abs(x),abs(y)) for x,y,_ in first),default=None),
            max_abs_heading_rad=max((abs(a) for _,_,a in first),default=None),
            max_abs_submitted_xy_m=maximum('submitted_start_max_xy_m'),
            max_abs_submitted_heading_rad=maximum('submitted_start_yaw_rad'),
            max_abs_first_check_component=max((max(map(abs,state)) for state in first),default=None),
            output=next((r['kind'] for r in valid),None))
        clock[name] = dict(attempts=len(calls), valid=len(valid), scored=scored[name],
            native_codes=dict(Counter(r['native_code'] for r in calls)),
            dispositions=dict(Counter(r['disposition'] for r in calls)),
            stages=dict(Counter(r['stage_kind'] for r in calls)),
            above_100s_total=sum(r['planning_s']>100 for r in calls),
            above_100s_stage=sum(max(r[k] for k in STAGES)>100 for r in calls),
            mean_s={k:fmean(r[k] for r in calls) for k in (*STAGES,'planning_s')},
            max_s={k:max(r[k] for r in calls) for k in (*STAGES,'planning_s')})
    status = dict(passed=True,trial_rows=len(rows),missing_rows=0,valid_by_method=admitted,
        methods=len(totals),optimization_methods=len(OPT),engine_sha256=ENGINE,
        scored_by_method=scored,quality_rows=sum(scored.values()))
    inputs = dict(engine_sha256=ENGINE,checked=sum(admitted.values()),by_planner=coverage)
    flags = {trial_key(row):dict(native_success=row['native_success'],native_code=row['native_code'],
             admitted=row['success'],**row['solver_evidence']) for row in rows if row['solver_evidence']}
    return dict(completeness=status,input_checks=inputs,initial_states=starts,
                direction_audit=summarize(rows),stage_audit=clock,solver_flags=flags,
                interpretation=coverage_diagnostics(rows))


def examples(run, output, rows):
    output.mkdir()
    choices = defaultdict(list)
    for r in rows:
        if r['success']:
            choices[r['planner']].append(r)
    for p, options in choices.items():
        choice = min(options,key=lambda r:(not r['scored'], r['case_id'], r['trial']))
        filename = trial_key(choice)+'.mat'
        src = run/'evaluated'/'assessed'/filename
        dest = output/filename
        shutil.copyfile(src,dest)
        require(digest(dest)==choice['archive_sha256'], filename+': archive mismatch')
        check = replay(dest)
        for k in ('planner','case_id','trial','success','scored','open_hit_count',
                  'closed_hit_count','closed_frame_count','command_hash','progress_stalled'):
            require(check[k]==choice[k], filename+': replay mismatch for '+k)
        if choice['scored']:
            near(check['total_cost'],choice['total_cost'])
    return sorted({r['planner'] for r in rows}-choices.keys())


def release(run, out):
    run, out = run.resolve(), out.resolve()
    require(not out.is_relative_to(ROOT) and not out.is_relative_to(run) and not run.is_relative_to(out),
            'Use a separate staging directory outside the checkout and campaign')
    require(not out.exists() or not any(out.iterdir()), 'Staging directory must be empty')
    methods = read(ROOT/'results/methods.json')
    print('Checking raw inputs, settings, evaluator and all trial checkpoints...',flush=True)
    rows, totals, best, sources, policy, final = verify_inputs(run,methods)
    tables = render_tables(rows,methods)
    sheet = sheet_data(rows,methods,totals,best)
    require(tables.count('### Case ')==12 and tables.count('|Planner|Family|')==13,
            'Invalid result table count')
    report = audits(rows,totals)
    results = out/'results'
    results.mkdir(parents=True)
    print('Replaying one admitted example per available planner and twelve plot sources...',flush=True)
    missing = examples(run,results/'examples',rows)
    plot_sources(run,out/'figures'/'data',rows)
    for name, data in report.items():
        put(results/(name+'.json'),data)
    for filename in ('summary.json','trials400.json'):
        shutil.copyfile(run/'evaluated'/filename,results/filename)
    require(digest(results/'trials400.json')==final['trials_sha256'] and
            digest(results/'summary.json')==final['summary_sha256'],'Ledger changed while staging')
    put(results/'release_manifest.json',dict(complete=final,sources=sources,evaluator=policy,
        methods_sha256=digest(ROOT/'results/methods.json'),no_admitted_example=missing))
    (out/'result_tables.md').write_bytes(tables.encode('utf-8'))
    put(out/'sheetdata.json',sheet)
    files = {f.relative_to(out).as_posix():digest(f) for f in sorted(out.rglob('*')) if f.is_file()}
    put(out/'RELEASE.json',dict(run_sha256=final['run_sha256'],files=files))
    print(json.dumps(dict(output=str(out),calls=len(rows),admitted=sum(r['success'] for r in rows),
                 scored=sum(r['scored'] for r in rows),no_admitted_example=missing,
                 stage_overruns=sum(x['above_100s_stage'] for x in report['stage_audit'].values()))))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--run',type=Path,required=True)
    parser.add_argument('--out',type=Path,required=True)
    args = parser.parse_args()
    release(args.run,args.out)
