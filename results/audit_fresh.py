"""Independent, read-only checks for the live per-call benchmark."""
from pathlib import Path
from collections import Counter
from hashlib import sha256
import math
import sys
import re

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT/'scoring'), str(ROOT/'protocol')]
from fresh_batch import (prepare, bind, context, read, digest, check_row,
                         key, STAGES, campaign, registry, encode, public_status)
from source_manifest import source_manifest
from aggregate import compare, QUALITY_FIELDS
from submission import OPT
from evaluate import solver_evidence
from scipy.io import loadmat
from local_tracking import CONFIG as cfg, ENGINE


def require(ok, message):
    if not ok:
        raise ValueError(message)


def near(a, b):
    require(math.isfinite(a) and math.isfinite(b) and
            math.isclose(a, b, abs_tol=1e-8, rel_tol=1e-10), f'{a} does not match {b}')


def trial_key(r):
    return key(r['planner'], r['case_id'], r['trial'])


def check_registry(methods):
    expected = read(ROOT/'protocol/evaluated_methods.json')
    counts = {m['planner']: m['trials'] for m in expected}
    require(len(methods) == len(expected) == len(counts) > 0 and
            all(type(n) is int and n in (1,30) for n in counts.values()), 'Unexpected trial registry')
    require({m['planner']: m['trials'] for m in methods} == counts, 'Method catalog disagrees with registry')
    subset = read(ROOT/'survey/roster.json')
    require(set(subset) == {m['planner'] for m in methods if m['in_narrative']} and
            all(subset[p]['repetitions']==counts[p] for p in subset) and
            all(m['in_corpus'] and m['citation'] and m['description'] and m['adaptation']
                for m in methods), 'Inconsistent method catalog')
    require(OPT <= counts.keys(), 'Unknown optimizer mesh')
    return counts


def check_scores(r):
    check_row(r)
    for k in ('success', 'scored', 'native_success'):
        require(type(r[k]) is bool, 'Invalid Boolean '+k)
    require(r['budget_ms'] == 100000 and r['native_code'] != 'planner_exception', 'Budget or exception')
    require(r['planner_status']['success'] == r['native_success'] and
            r['planner_status']['code'] == r['native_code'], 'Inconsistent native outcome')
    require(r['seed'] == 261210000 + 100*r['case_id'] + r['trial'], 'Wrong trial seed')
    times = [r[k] for k in STAGES]
    require(all(math.isfinite(t) and t >= 0 for t in times), 'Negative or invalid time')
    near(sum(times), r['planning_s'])
    phase = r['stage_kind']
    require(phase in ('search', 'hybrid_search', 'guidance', 'single') and
            (phase in ('search', 'hybrid_search')) == (r['seed_search_s'] > 0) and
            (phase == 'guidance') == (r['guidance_s'] > 0), 'Timing stage mismatch')
    if max(times) > 100:
        require(not r['success'] and not r['native_success'] and
                r['native_code'] == 'planning_deadline_exceeded', 'Unenforced stage cap')
    if r['success'] and phase != 'single':
        proof = r.get('first_stage_evidence',{})
        require(proof.get('complete') is True, 'Missing first-stage evidence')
        if phase=='hybrid_search':
            require(proof.get('shared_initialization') is False, 'Reused initial path')
            if 'leg_count' in proof:
                require(proof['leg_count'] >= 1, 'No segment search')
            else:
                require(proof['search_wall_s'] > 0 and proof['certificate_wall_s'] >= 0 and
                        proof['search_wall_s']+proof['certificate_wall_s'] <= r['seed_search_s']+1e-6,
                        'Missing or double-charged search')
                if proof['search_success']:
                    require(proof['swept_body_safe'] and proof['certificate_wall_s'] > 0,
                            'Invalid swept-body certificate')
        if 'sample_seed' in proof:
            require(proof['sample_seed']==r['seed'], 'Wrong first-stage sampling seed')
    require(r['disposition'] == ('scored' if r['scored'] else 'contact' if r['success']
                                 else 'rejected'), 'Incorrect disposition')
    if not r['success']:
        require(r.get('failure_reason') and 'control_count' not in r and
                'archive_sha256' not in r, 'Inconsistent rejection')
        return
    require(r['engine_sha256'] == ENGINE and r['has_output'] and r['reference_s'] > 0,
            'No accepted reference or different evaluator')
    require(0 < r['minimum_command_s'] <= .10000001 and r['control_count'] > 0 and
            0 <= r['match_end_s'] <= r['reference_s']+1e-8 and
            bool(re.fullmatch('[a-f0-9]{64}', r['command_hash'])), 'Invalid controls')
    require(r['schedule_source'] == ('native_path' if r['kind']=='path' else 'signed_trajectory'),
            'Wrong motion schedule')
    require(r['open_hit_count'] == 0 and r['open_pose_count'] >= 3 and
            0 <= r['closed_hit_count'] <= r['closed_frame_count'] and
            r['closed_frame_count'] > 1, 'Inconsistent collision tests')
    near(r['open_collision_fraction'], 0)
    near(r['closed_collision_fraction'], r['closed_hit_count']/r['closed_frame_count'])
    if r['planner'] in OPT:
        require(r['open_pose_count'] == 400, 'Wrong optimizer mesh size')
    eps = cfg['starting_state_tolerance']
    require(max(abs(x) for x in (*r['open_boundary_errors'][0],r['initial_speed_mps'],
            r['initial_steering_rad'], r['submitted_start_max_xy_m'], r['submitted_start_yaw_rad'])) <= eps,
            'Invalid starting state')
    x,y,a = r['open_boundary_errors'][-1]
    require(max(abs(x), abs(y), r['registration_xy_m']) <= .05 + 1e-8 and
            max(abs(a), r['registration_yaw_rad']) <= math.pi/180 + 1e-8, 'Invalid pose or registration')
    stops = r['segment_stops']
    require(type(r['progress_stalled']) is bool and 1 <= len(stops) <= r['segment_count'] and
            (r['progress_stalled'] or len(stops) == r['segment_count']) and
            len(r['terminal_solves']) == len(stops)-int(r['progress_stalled']), 'Inconsistent stops')
    near(r['direction_violation_mps'], 0.)
    require(abs(r['final_speed_mps']) <= cfg['rest_speed_mps']+1e-10 and
            r['closed_frame_count'] >= stops[-1][2]/cfg['integration_dt_s']-1e-6,
            'Missing stop or sparse tracking trace')
    for j,(idx,sign,clock,phase,speed,steer,gap,angular) in enumerate(stops):
        require(j == idx and abs(sign) == 1 and clock > 0 and abs(speed) <= 1e-8 and
                abs(steer) <= .700001 and gap >= 0 and 0 <= angular <= math.pi+1e-9 and
                0 <= phase <= r['reference_s']+1e-8, 'Invalid stop record')
        if j:
            require(sign == -stops[j-1][1] and clock > stops[j-1][2] and
                    phase >= stops[j-1][3]-1e-8, 'Nonmonotone stop records')
    for j,(idx,clock,phase,left,brake,tf) in enumerate(r['terminal_solves']):
        require(idx == j and 0 <= left <= 2+1e-9 and max(.001,brake)-1e-9 <= tf <= 2+1e-9 and
                phase <= stops[j][3]+1e-9, 'Invalid terminal solve')
        near(clock+tf, stops[j][2])
    near(stops[-1][5], r['final_steering_rad'])
    if not r['scored']:
        return
    require(QUALITY_FIELDS.issubset(r) and 0 <= r['gear_changes'] <= r['executed_reversals'] and
            0 <= r['terminal_heading_error_rad'] <= math.pi and
            0 <= r['projected_uncompleted_fraction'] <= 1, 'Invalid score components')
    near(stops[-1][2], r['execution_s'])
    near(10000*(abs(r['terminal_dx_m'])+abs(r['terminal_dy_m'])), r['terminal_position_penalty'])
    near(10000*r['terminal_heading_error_rad'], r['terminal_heading_penalty'])
    near(100*r['execution_s'], r['tf_cost'])
    near(r['effort_integral'] + r['steering_integral'] + 5*r['gear_changes'], r['smoothness_cost'])
    factor = 1+10000*r['projected_uncompleted_fraction']**2
    near(factor, r['tracking_completion_multiplier'])
    near(10000*(r['tracking_absolute_area_m2']+r['tracking_mean_squared_pose_gap'])*factor, r['tracking_penalty'])
    parts = ('tf_cost','smoothness_cost','terminal_position_penalty','terminal_heading_penalty','tracking_penalty')
    require(all(r[k] >= 0 for k in parts), 'Negative cost component')
    near(sum(r[k] for k in parts), r['total_cost'])


def check_sources(run, names, ident):
    manifest = source_manifest()
    require(manifest['manifest'] == ident['frozen_manifest_sha256'], 'Policy differs from campaign')
    require(not list(run.glob('*.error')), 'Unresolved campaign errors')
    for name in names:
        source = read(run/(name+'.sources.json'))
        require(source['manifest'] == manifest['manifest'] and source['shared'] == manifest['shared']
                and source['planners'][name] == manifest['planners'][name], name+': changed source')
        require((run/(name+'.done')).is_file(), name+': missing completion marker')
    return manifest


def preflight(run):
    """Cheap source/clock preflight before exporting references and running NMPC."""
    jobs = registry()
    names = check_registry(read(ROOT/'results/methods.json'))
    native = run/'native'
    for extension in ('*.json','*.mat'):
        have = {p.stem for p in native.glob(extension) if p.is_file()}
        require(have == jobs.keys(),
                f'{extension}: {len(have)}/{len(jobs)}. Check {sorted(have ^ jobs.keys())[:5]}')
    ident = campaign(read(native/(next(iter(jobs))+'.json')))
    frozen = check_sources(run,names,ident)
    stats = Counter()
    for tag,expected in jobs.items():
        m = read(native/(tag+'.json'))
        require(tuple(m[k] for k in ('planner','case_id','trial','seed')) == expected and
                campaign(m) == ident and m['budget_ms']==100000 and
                frozen['planners'][expected[0]] == m['planner_source_sha256'], tag+': metadata mismatch')
        require((native/(tag+'.mat')).stat().st_size>0 and digest(native/(tag+'.mat'))==m.get('serialized_mat_sha256'),tag+': missing or changed native MAT')
        phase = m['stage_kind']
        require(phase in ('search','hybrid_search','guidance','single') and
                (phase in ('search','hybrid_search')) == (m['seed_search_s']>0) and
                (phase=='guidance') == (m['guidance_s']>0), tag+': stage mismatch')
        clocks = [m[k] for k in STAGES]
        require(min(clocks)>=0 and abs(sum(clocks)-m['planning_wall_s'])<=1e-8, tag+': clock mismatch')
        status = m['planner_status']
        require(status['code']!='planner_exception',tag+': failed planner invocation')
        if max(clocks)>100:
            require(not status['success'] and status['code']=='planning_deadline_exceeded', tag+': missing timeout')
            stats['stage_overruns']+=1
        stats[phase]+=1
    print(f'Verified {len(jobs)} native pairs and metadata, before evaluation.', dict(stats))


def verify_inputs(run, methods):
    """No call to the evaluator. Rebind every published value to the exact raw and assessed files."""
    names = check_registry(methods)
    native, receipts, dst = run/'native', run/'receipts', run/'evaluated'
    jobs, ident, size = prepare(native, receipts, False)
    require(len(jobs) == size == 12*sum(names.values()), 'Incomplete registry or campaign')
    manifest = check_sources(run,names,ident)
    policy = read(dst/'evaluation.json')
    require(policy == context(ident), 'Changed evaluator, configuration or environment')
    stamp = sha256(encode(policy)).hexdigest()
    final = read(dst/'complete.json')
    require(final['attempts'] == final['expected'] == size and not final['planner_exceptions']
            and final['run_sha256'] == stamp, 'Incomplete campaign')
    for file in ('trials', 'summary'):
        path = dst/('trials400.json' if file=='trials' else 'summary.json')
        require(digest(path) == final[file+'_sha256'], 'Changed '+file)
    rows = read(dst/'trials400.json')
    require(len(rows) == size and [trial_key(r) for r in rows] == list(jobs),
            'Wrong trial identity, order or denominator')
    for folder in ('checks', 'assessed'):
        require({f.stem for f in (dst/folder).glob('*.json')} == jobs.keys(), 'Unmatched '+folder)
    admitted = {trial_key(r) for r in rows if r['success']}
    require({f.stem for f in (dst/'assessed').glob('*.mat')} == admitted, 'Unmatched control archives')
    refs = {trial_key(r) for r in rows if 'reference_sha256' in r}
    require({f.stem for f in (receipts/'references').glob('*.mat')} == refs, 'Unmatched references')
    for row in rows:
        tag = trial_key(row)
        try:
            item, hashes, meta = bind(native, receipts, tag, jobs[tag], ident)
            require(meta['planner_source_sha256'] == manifest['planners'][row['planner']],
                    'Unexpected planner version')
            require(row['run_sha256'] == stamp and all(row[k] == v for k,v in {**ident,**hashes}.items()),
                    'Provenance mismatch')
            raw = loadmat(native/(tag+'.mat'), variable_names='result', simplify_cells=True)['result']
            require(row['solver_evidence']==solver_evidence(raw),'Native numerical flags differ')
            require(row['planner_status']==public_status(meta['planner_status']), 'Native diagnostic differs')
            require(all(row[k] == meta[k] for k in ('stage_kind','has_output',
                    'budget_ms','planner_source_sha256')), 'Metadata mismatch')
            require(all(row[k] == item[k] for k in ('planning_s', *STAGES)) and
                    (not row['success'] or item['success']), 'Clock or receipt mismatch')
            snap = read(dst/'checks'/(tag+'.json'))
            saved = dst/'assessed'/(tag+'.json')
            archive = dst/'assessed'/(tag+'.mat')
            ah = digest(archive) if row['success'] else None
            require(snap == dict(inputs=hashes, run_sha256=stamp, result_sha256=digest(saved),
                                  archive_sha256=ah) and ah == row.get('archive_sha256'),
                    'Unmatched input or output hashes')
            require(read(saved) == {k:v for k,v in row.items() if k != 'loss_percent'},
                    'Trial and checkpoint differ')
            check_scores(row)
        except Exception as exc:
            raise ValueError(f'{tag}: {exc}') from exc
    require(Counter(r['disposition'] for r in rows) == final['outcomes'], 'Outcome totals differ')
    summary, best = compare(rows, verify=True)
    require(len(best)==12 and dict(summary=summary,best={str(i):v for i,v in best.items()}) == read(dst/'summary.json'),
            'Summary is not derived from this dataset')
    return rows, summary, best, manifest, policy, final


if __name__ == '__main__':
    import argparse
    parser = argparse.ArgumentParser(description='Preflight a complete native campaign before scoring.')
    parser.add_argument('--run',type=Path,required=True)
    preflight(parser.parse_args().run.resolve())
