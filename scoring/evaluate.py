"""Evaluate MATLAB receipts or replay a saved trial using the recorded NMPC commands."""
import argparse, hashlib, json, os
from pathlib import Path
for name in ('OPENBLAS_NUM_THREADS','OMP_NUM_THREADS','MKL_NUM_THREADS'):
    os.environ[name]='1'
import numpy as np
from scipy.io import loadmat, savemat
from local_tracking import evaluate, FIELDS, registration, wrap
from submission import submitted, OPT
from gear_segments import attach_path_schedule, saved_reference


def assess(q,case,poses,commands=None,retain=False,mesh_t=None):
    info=evaluate(q,case,poses,commands,keep_trace=True,mesh_t=mesh_t)
    if info['valid']:
        trace = info.pop('trace')
        progress = info.pop('match_times')
        controls = info['control_updates']
        task = case['task']
        delta = poses[0] - np.array([task[k] for k in ('x0', 'y0', 'theta0')])
        ds, dh = registration(q, poses, mesh_t)
        info.update(registration_xy_m=ds, registration_yaw_rad=dh,
                    submitted_start_max_xy_m=float(np.max(abs(delta[:2]))),
                    submitted_start_yaw_rad=abs(float(wrap(delta[2]))),
                    control_count=len(controls), minimum_command_s=float(min(controls[:, 3])),
                    final_steering_rad=float(trace[-1, 5]),
                    nominal_end_steering_rad=float(q['phi'][-1]),
                    match_end_s=float(progress[-1]),
                    command_hash=hashlib.sha256(controls.tobytes()).hexdigest())
        if not retain:
            info.pop('control_updates')
    return info

def replay(path, retrack=False):
    data=loadmat(path,simplify_cells=True)
    if data['planner'] in OPT:
        t=data['mesh_t']
        if t.shape!=(400,) or len(data['submitted'])!=400 or t[-1]<=0 or not np.allclose(t,np.linspace(0,t[-1],400),rtol=0,atol=1e-10):
            raise ValueError('Invalid replay mesh')
    row={k:data[k] for k in ('planner','case_id','trial')}
    if data['reference'].get('geometric_steering',False) and data.get('kind')!='path':
        raise ValueError('Geometric steering is reserved for paths')
    if data.get('kind')=='path' and 'leg_signs' not in data['reference']:raise ValueError('Missing signed path schedule')
    row.update(assess(data['reference'],data['caseData'],data['submitted'],
                        None if retrack else data['control_updates'],mesh_t=data.get('mesh_t')))
    row['success']=row.pop('valid')
    return row

def score(receipt,archive):
    source=json.loads(receipt.read_text(encoding='utf-8-sig'))
    if source.get('reference_conversion_error'):
        raise ValueError(source['failure_reason'])
    row={k:source[k] for k in ('planner','case_id','trial','seed','planning_s','solver_stage_s','seed_search_s','guidance_s','success')}
    clocks=[row[k] for k in ('solver_stage_s','seed_search_s','guidance_s','planning_s')]
    if not np.all(np.isfinite(clocks)) or min(clocks)<0 or abs(sum(clocks[:3])-clocks[3])>1e-8:
        raise ValueError('Planning time must include measured initialization exactly once')
    row['native_code']=source['native_status']['code']
    row['native_success']=source['native_status']['success']
    if not row['success']:
        row['scored']=False
        row['failure_reason']=source.get('failure_reason') or row['native_code']
        return row
    if row['solver_stage_s']>100:
        raise ValueError('Inconsistent time limit in receipt')
    r=loadmat(source['source_file'],simplify_cells=True,variable_names='result')['result']
    f=loadmat(source['reference_file'],simplify_cells=True)
    if r['planner']!=row['planner'] or r['case_id']!=row['case_id'] or f['caseData']['id']!=row['case_id']:
        raise ValueError('Receipt, output and case must agree')
    p,t=submitted(r)
    q=attach_path_schedule(f['q'],r);c=f['caseData']
    if q.get('geometric_steering',False) and r['kind']!='path':raise ValueError('Only geometric paths can carry curvature jumps')
    info=assess(q,c,p,retain=bool(archive),mesh_t=t)
    row['success']=info.pop('valid')
    if archive and row['success']:
        data={k:row[k] for k in ('planner','case_id','trial')}
        data.update(kind=r['kind'],reference=saved_reference(q,FIELDS),caseData={k:c[k] for k in ('id','vehicle','obstacle','task')},
                    submitted=p,mesh_t=t,control_updates=info.pop('control_updates'))
        savemat(archive,data,do_compression=True)
    return dict(row,kind=r['kind'],**info)

def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('input',type=Path,help='RunAndExport receipt (.json) or archived example (.mat)')
    parser.add_argument('--retrack',action='store_true',help='Solve NMPC afresh for a replay example')
    parser.add_argument('--archive',type=Path,help='Write a compact MAT replay file for a new receipt')
    parser.add_argument('--out',type=Path)
    args=parser.parse_args()
    if args.input.suffix.lower()=='.mat':
        row=replay(args.input,args.retrack)
    else:
        row=score(args.input,args.archive)
    data=json.dumps(row,indent=2,allow_nan=False)
    if args.out:args.out.write_text(data+'\n',encoding='utf-8')
    print(data)

if __name__=='__main__':main()
