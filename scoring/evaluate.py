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


def digest(path):
    h = hashlib.sha256()
    with Path(path).open("rb") as f:
        for chunk in iter(lambda: f.read(1024 * 1024), b""):
            h.update(chunk)
    return h.hexdigest()


def check_guidance_samples(case_id, proof, indices):
    """Match MATLAB linear indices to global poses on the actual task grid."""
    case_file = Path(__file__).resolve().parents[1]/"cases"/f"Case{case_id:02d}.mat"
    case = loadmat(case_file, simplify_cells=True)["caseData"]
    goal = case["task"]
    speeds = [np.sign(s["speed"]) for s in np.atleast_1d(proof["stages"])]
    if speeds != ([1,-1] if case["family"]=="parallel" else [-1]):
        raise ValueError("HJBA phase sequence differs from the parking task")
    eligible = int(proof["eligible_count"])
    poses = np.asarray(proof["samples"]).reshape(-1,3)
    if (indices.size != min(20, eligible) or np.unique(indices).size != indices.size
            or len(poses) != indices.size or np.size(proof["sample_values"]) != indices.size
            or np.size(proof["sample_safe"]) != indices.size or not np.all(proof["sample_safe"])
            or not np.all(proof["sample_values"] <= 0)
            or not np.all(poses[:,:2] >= [goal["xf"],goal["yf"]])):
        raise ValueError("HJBA sample count or candidate eligibility mismatch")
    n = int(proof["grid_size"][0])
    ix,iy,iz = np.unravel_index(indices-1,(n,n,n),order="F")
    x,y = np.linspace(*proof["bounds"],n).T
    expected = np.column_stack((x[ix],y[iy],goal["thetaf"]+(iz-n//2)*(2*np.pi/n)))
    if not np.allclose(expected,poses,atol=1e-10,rtol=0):
        raise ValueError("HJBA indices and poses disagree")
    return dict(eligible_count=eligible, sample_geometry_checked=True)


def timing_evidence(source, raw):
    """Keep process evidence for the live first stage. Nested times are not recharged."""
    phase = source.get("stage_kind")
    if not phase or phase == "single":
        return {}
    stage = raw["diagnostics"]["stages"]
    proof = stage.get("evidence")
    if not isinstance(proof, dict) or not proof:
        if source["success"]:
            raise ValueError("Completed first stage has no evidence")
        return {"first_stage_evidence": {"complete": False}}
    data = {"complete": True}
    if phase == "hybrid_search":
        if proof.get("shared_initialization") != 0:
            raise ValueError("Expected an independently executed search")
        data.update(shared_initialization=False, search_success=bool(proof["success"]))
        search = float(proof["search_wall_s"])
        certificate = float(proof.get("certificate_wall_s", 0.))
        if (not np.isfinite([search,certificate]).all() or search <= 0 or certificate < 0
                or search+certificate > stage["first_s"]+1e-6):
            raise ValueError("Inconsistent search or certificate clock")
        safe = bool(proof["certificate"]["swept_body_safe"])
        if data["search_success"] and (not safe or certificate <= 0):
            raise ValueError("Successful search lacks a swept-body certificate")
        data.update(search_wall_s=search,certificate_wall_s=certificate,swept_body_safe=safe)
    if phase == "guidance" and "sample_seed" in proof:
        if proof["sample_seed"] != source["seed"]:
            raise ValueError("Guidance sample seed differs from the trial")
        data["sample_seed"] = int(proof["sample_seed"])
        data["refinement_stopped_at_deadline"] = bool(raw["diagnostics"].get("refinement_stopped_at_deadline", False))
        solver = raw.get("solver") or {}
        for key in ("workers", "connected_states", "completed_branches", "uncollected_branches", "successful_branches", "best_branch"):
            if key in solver:
                data[key] = int(solver[key])
        if "sample_indices" in proof:
            indices=np.asarray(proof["sample_indices"],dtype="<i8").reshape(-1)
            if source.get("planner") == "HJBA":
                data.update(check_guidance_samples(source["case_id"], proof, indices))
            data["sample_count"] = int(indices.size)
            data["sample_indices_sha256"] = hashlib.sha256(indices.tobytes()).hexdigest()
    return {"first_stage_evidence": data}


def solver_evidence(raw):
    """Retain numerical flags and mesh diagnostics without copying absolute paths."""
    out = {}
    diagnostics = raw.get('diagnostics', {})
    solver = raw.get('solver', {})
    if not isinstance(solver, dict):
        solver = {}
    if raw.get('planner') == 'TEB':
        # The random roadmap can differ while the same band is selected.
        cycles = []
        for cycle in np.atleast_1d(diagnostics.get('cycles', [])):
            exp = cycle.get('exploration') if isinstance(cycle, dict) else None
            if isinstance(exp, dict):
                cycles.append({k:int(exp[k]) for k in ('edges','sample_trials','goal_paths','new_classes') if k in exp})
        if cycles:
            out['exploration'] = cycles
        if isinstance(solver.get('selected_origin'), str):
            out['selected_origin'] = solver['selected_origin']
    for label, src, fields in (
        ('solver', raw.get('solver', {}), ('success', 'flag', 'solve_result_num', 'native_converged',
         'converged', 'exitflag', 'ipopt_native_return', 'process_code', 'process_exit_code',
         'infeasibility', 'accepted_lm_steps', 'convergence_certificate', 'iterations',
         'coarse_cg_exitflag', 'fine_cg_exitflag', 'retained_search_path')),
        ('shortening', solver.get('shortening',{}), ('attempts','accepted_shortcuts','initial_length','final_length')),
        ('global_search', diagnostics.get('global_search',{}), ('iterations','vertices')),
        ('refinement', diagnostics.get('budget',{}) if np.isfinite(diagnostics.get('budget',{}).get('first_solution_s',np.nan)) else {},
         ('first_solution_s','current_deadline_s')),
        ('candidate', diagnostics.get('selected_candidate_solver', {}),
         ('success','solve_result_num','native_converged','exitflag')),
        ('mesh', diagnostics.get('mesh_check', {}), ('passed', 'samples','step_s',
          'max_ode_defect','max_bound_violation'))):
        if not isinstance(src, dict):
            continue
        data = {}
        for k in fields:
            if k not in src:
                continue
            arr = np.asarray(src[k])
            if not arr.size or arr.dtype.kind not in 'fbiu' or arr.size>32:
                continue
            data[k] = arr.tolist() if np.isfinite(arr).all() else None
        if data:
            out[label] = data
    return out


def validate_native(source, raw):
    """Never promote a failed wrapper using a successful intermediate solve."""
    s = raw["status"]
    if (raw["planner"] != source["planner"] or raw["case_id"] != source["case_id"]
            or s["code"] != source["native_status"]["code"]
            or s["success"] not in (0, 1)
            or bool(s["success"]) != source["native_status"]["success"]):
        raise ValueError("Receipt and native planner identity/status disagree")
    for name in ("solver_stage_s", "seed_search_s", "guidance_s", "planning_s"):
        recorded = raw["computation_time_s" if name == "planning_s" else name]
        if not np.isfinite(recorded) or abs(recorded - source[name]) > 1e-8:
            raise ValueError("Receipt and MAT clocks disagree: " + name)
    if "trial_seed" in raw and raw["trial_seed"] != source["seed"]:
        raise ValueError("Native seed differs from the receipt")
    if "stage_kind" in source:
        stage = raw["diagnostics"]["stages"]
        if (stage["kind"] != source["stage_kind"] or stage["stage_limit_s"] != 100
                or abs(stage["first_s"] - source["seed_search_s"] - source["guidance_s"]) > 1e-8
                or abs(stage["solver_s"] - source["solver_stage_s"]) > 1e-8
                or abs(stage["total_s"] - source["planning_s"]) > 1e-8):
            raise ValueError("Native timing evidence does not match stage fields")
    if not source["success"]:
        return
    if not s["success"]:
        raise ValueError("A failed native result cannot be admitted")
    if max(source[k] for k in ("solver_stage_s", "seed_search_s", "guidance_s")) > 100:
        raise ValueError("A planning stage exceeded 100 s")
    for solver in (raw.get("solver", {}), raw.get("diagnostics", {}).get("selected_candidate_solver", {})):
        if not isinstance(solver, dict):
            continue
        for field in ("native_converged", "success", "exitflag", "solve_result_num"):
            if field not in solver:
                continue
            flags = np.asarray(solver[field])
            if field == "exitflag" and not np.issubdtype(flags.dtype, np.number):
                continue
            if field in ("success", "native_converged"):
                ok = flags == 1
            elif field == "exitflag":
                ok = flags > 0
            else:
                ok = (flags >= 0) & (flags < 100)
            if not flags.size or not np.isfinite(flags).all() or not ok.all():
                raise ValueError("An unsuccessful native " + field + " cannot be admitted")


def verify_case(c):
    """A receipt may not change the vehicle, obstacle vertices or target."""
    official = loadmat(Path(__file__).resolve().parents[1]/"cases"/f"Case{int(c['id']):02}.mat",
                       simplify_cells=True, variable_names="caseData")["caseData"]
    for section, keys in (("task", ("x0","y0","theta0","xf","yf","thetaf")),
                          ("vehicle", ("lw","lf","lr","lb","vmax","amax","phimax","wmax"))):
        for key in keys:
            if not np.isclose(c[section][key], official[section][key], rtol=0, atol=1e-12):
                raise ValueError("Case mismatch: " + section + "." + key)
    def obs(case):
        items=case["obstacle"]["obs"]
        return [items] if isinstance(items,dict) else list(items)
    for a,b in zip(obs(c),obs(official),strict=True):
        for key in ("x","y"):
            if not np.array_equal(a[key], b[key]):
                raise ValueError("Reference contains different obstacle vertices")


def score(receipt, archive):
    return score_record(json.loads(receipt.read_text(encoding='utf-8-sig')), archive)


def score_record(source, archive, *, recorded_controls=None):
    if archive and recorded_controls is not None:
        raise ValueError('Replay cannot produce a new measurement archive')
    if source.get('reference_conversion_error'):
        raise ValueError(source['failure_reason'])
    row={k:source[k] for k in ('planner','case_id','trial','seed','planning_s','solver_stage_s','seed_search_s','guidance_s','success')}
    clocks=[row[k] for k in ('solver_stage_s','seed_search_s','guidance_s','planning_s')]
    if not np.all(np.isfinite(clocks)) or min(clocks)<0 or abs(sum(clocks[:3])-clocks[3])>1e-8:
        raise ValueError('Planning time must include measured initialization exactly once')
    row['native_code']=source['native_status']['code']
    row['native_success']=source['native_status']['success']
    if type(row['success']) is not bool or row['native_success'] not in (True,False):
        raise ValueError('Invalid native or receipt status')
    if 'source_sha256' in source and source['source_sha256'] != digest(source['source_file']):
        raise ValueError('Changed native MAT')
    r=loadmat(source['source_file'],simplify_cells=True,variable_names='result')['result']
    validate_native(source, r)
    row.update(timing_evidence(source,r))
    row['solver_evidence']=solver_evidence(r)
    if row['success'] and row['solver_evidence'].get('mesh',{}).get('passed',1)!=1:
        raise ValueError('A failed native mesh check cannot be admitted')
    if not row['success']:
        row['scored']=False
        row['failure_reason']=source.get('failure_reason') or row['native_code']
        return row
    if 'reference_sha256' in source and source['reference_sha256'] != digest(source['reference_file']):
        raise ValueError('Changed reference MAT')
    f=loadmat(source['reference_file'],simplify_cells=True)
    if r['planner']!=row['planner'] or r['case_id']!=row['case_id'] or f['caseData']['id']!=row['case_id']:
        raise ValueError('Receipt, output and case must agree')
    verify_case(f['caseData'])
    p,t=submitted(r)
    q=attach_path_schedule(f['q'],r);c=f['caseData']
    if q.get('geometric_steering',False) and r['kind']!='path':raise ValueError('Only geometric paths can carry curvature jumps')
    info=assess(q,c,p,commands=recorded_controls,retain=bool(archive),mesh_t=t)
    row['success']=info.pop('valid')
    if archive and row['success']:
        data={k:row[k] for k in ('planner','case_id','trial')}
        data.update(kind=r['kind'],reference=saved_reference(q,FIELDS),caseData={k:c[k] for k in ('id','vehicle','obstacle','task')},
                    submitted=p,mesh_t=t,control_updates=info.pop('control_updates'))
        savemat(archive,data,do_compression=True,appendmat=False)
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
