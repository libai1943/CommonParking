"""Validate measurement inputs and bind each planner's entire trial set to one run."""
from hashlib import sha256
import json
from pathlib import Path, PurePosixPath
from zipfile import ZipFile

ROOT = Path(__file__).resolve().parents[1]
SUFFIXES = {'.m', '.py', '.cpp', '.c', '.h', '.hpp', '.json', '.mat', '.dll', '.mexw64'}


def check(condition, message):
    if not condition:
        raise ValueError(message)


def digest(names, fetch):
    # Same relative names, byte-level hashes and ordering as source_manifest.digest.
    out = sha256()
    for name in sorted(names):
        out.update(name.encode('utf8') + b'\0')
        out.update(sha256(fetch(name)).digest())
    return out.hexdigest()


def from_release(name):
    return (ROOT / name).read_bytes()


def reference_sources(report):
    """Distinguish the live solver from the exact code that produced the public tables."""
    from source_manifest import source_manifest
    live = source_manifest()
    if live == report['sources']:
        return live, from_release
    meta = json.loads(from_release('protocol/clock_sources.json'))
    check('batches' in report and live == meta['live'], 'Unregistered live solver sources')
    path = ROOT/'results'/'clock_sources.zip'
    check(sha256(path.read_bytes()).hexdigest()==meta['archive_sha256'], 'Table source archive')
    with ZipFile(path) as z:
        names = set(z.namelist())
        check(len(names)==len(z.infolist()), 'Duplicate table input')
        files = {k:z.read(k) for k in names}
    measured = report['sources']
    check(set(measured['planners'])==set(live['planners']), 'Roster mismatch')
    controls = {'protocol/evaluated_methods.json','protocol/selected_settings.json','protocol/live_run.json'}
    rules = json.loads(files['protocol/live_run.json'])
    for k in controls:
        if k != 'protocol/live_run.json':
            check(files[k]==from_release(k), 'Changed registry or settings')
    check(sha256(files['protocol/live_run.json']).hexdigest()==measured['manifest'], 'Table manifest')
    revised = json.loads(from_release('protocol/live_run.json'))
    check(set(revised)==set(rules) and all(revised[k]==v for k,v in rules.items() if k!='timing'),
          'Only the stage stopping rule may differ')
    common = {k for k in names if ('/' not in k and k.endswith('.m')) or
              k.startswith(('+cp/', 'common/', 'cases/'))}
    check(digest(common, files.__getitem__)==measured['shared'], 'Table shared sources')
    used = common | controls
    for p, h in measured['planners'].items():
        group = {k for k in names if k.startswith('planners/'+p+'/')}
        check(group and digest(group, files.__getitem__)==h, 'Table source mismatch: '+p)
        used |= group
    check(used==names, 'Extra table sources')
    return measured, files.__getitem__


def executable(name, data):
    """The measured planners may differ only by full-line comments or one message."""
    if not name.endswith(('.m', '.hpp')):
        return data
    prefix = b'%' if name.endswith('.m') else b'//'
    if name == 'planners/StateRoadmap/Plan_StateRoadmap.m':
        data = data.replace(b'Found a conservative multiresolution interval path.',
                            b'Found a path using numerically screened roadmap intervals.')
    return [line for line in data.splitlines(keepends=True) if not line.lstrip().startswith(prefix)]


def frozen_inputs(archive, batch, live, common_files, from_release):
    """Check original bytes in memory. Never import or execute the archived source."""
    with ZipFile(archive) as z:
        names = set(z.namelist())
        check(len(names) == len(z.infolist()), 'Duplicate input name')
        for n in names:
            p = PurePosixPath(n)
            check(not p.is_absolute() and '..' not in p.parts and '\\' not in n
                  and ':' not in n and p.as_posix() == n and p.suffix in SUFFIXES, n)
        rules = json.loads(z.read('protocol/live_run.json'))
        check(sha256(z.read('protocol/live_run.json')).hexdigest() == batch['manifest'], 'Protocol bytes')
        for field in ('registry', 'settings'):
            path = 'protocol/' + ('evaluated_methods.json' if field == 'registry' else 'selected_settings.json')
            check(sha256(z.read(path)).hexdigest() == rules[field + '_sha256'], path)
        for k in ('registry_sha256', 'settings_sha256'):
            rules.pop(k)
        active = json.loads(from_release('protocol/live_run.json'))
        check(rules == {k:v for k,v in active.items() if k not in ('registry_sha256', 'settings_sha256')},
              'Protocol rules differ')
        counts = {p['planner']: p['trials'] for p in json.loads(z.read('protocol/evaluated_methods.json'))}
        settings = json.loads(z.read('protocol/selected_settings.json'))
        settings['VPF'].update(json.loads(z.read('planners/VPF/paper_limits.json'))['VPF'])
        actual = json.loads(from_release('protocol/selected_settings.json'))
        for p in json.loads(from_release('protocol/evaluated_methods.json')):
            name = p['planner']
            check(counts[name] == p['trials'] and settings[name] == actual[name], 'Trial schedule or settings: '+name)
        base = {n for n in names if ('/' not in n and n.endswith('.m')) or
                (n.startswith('+cp/') and n.endswith('.m')) or n.startswith('common/') or
                (n.startswith('cases/Case') and n.endswith('.mat'))}
        check(digest(base, z.read) == batch['shared'], 'Measured shared implementation')
        used = base | {'protocol/live_run.json', 'protocol/selected_settings.json'}
        for name, value in batch['evaluator']['files'].items():
            check(sha256(z.read(name)).hexdigest() == value, 'Measured evaluator: '+name)
            if value != common_files[name]:
                check(name in {'protocol/evaluated_methods.json', 'evaluation/+cpe/MakeReference.m',
                               'scoring/ExportSceneReferences.m', 'scoring/evaluate.py', 'scoring/fresh_batch.py',
                               'scoring/mesh_methods.json', 'scoring/spatial.py', 'scoring/submission.py'},
                      'Unexpected evaluator change: '+name)
            used.add(name)
        for planner, expected in batch['planners'].items():
            files = {n for n in names if n.startswith('planners/'+planner+'/')}
            check(files and digest(files, z.read) == expected, 'Measured source: '+planner)
            check(digest(files, from_release) == live['planners'][planner], 'Live file set: '+planner)
            for n in files:
                check(executable(n, z.read(n)) == executable(n, from_release(n)), 'Planner logic differs: '+n)
            used |= files
        check(used == names, 'Unaccounted source files')


def validate_batches(report, live, files, rows):
    """Return one verified (policy, run ID, source hash) per planner."""
    measured, fetch = reference_sources(report)
    check(live==measured, "Incorrect reference sources")
    assigned = {}
    check(report['published_evaluator_files'] == files, 'Distributed evaluator bytes')
    check(set(report['batches']) == {'archived', 'current'}, 'Unknown measurement group')
    for label, group in report['batches'].items():
        policy = group['evaluator']
        check(set(policy['files']) == set(files), 'Missing evaluator sources')
        check(group['planners'] and group['manifest'] == policy['frozen_manifest_sha256'], label)
        stamp = sha256(json.dumps(policy, sort_keys=True, ensure_ascii=False, allow_nan=False,
                                  separators=(',', ':')).encode()).hexdigest()
        check(stamp == group['run_sha256'], 'Run identity: '+label)
        if label == 'archived':
            path = ROOT/'results'/'measurement_inputs.zip'
            check(sha256(path.read_bytes()).hexdigest() == group['inputs_sha256'], 'Measurement inputs')
            frozen_inputs(path, group, live, files, fetch)
        else:
            check(policy['files'] == files and group['manifest'] == live['manifest']
                  and group['shared'] == live['shared'], 'Current shared implementation')
            check(group['planners'] == {n:live['planners'][n] for n in group['planners']},
                  'Current planner source')
        check(sum(r['planner'] in group['planners'] for r in rows) == group['calls'], 'Group size')
        for name, code in group['planners'].items():
            check(name not in assigned, 'Two measurements for '+name)
            assigned[name] = policy, stamp, code
    check(set(assigned) == set(live['planners']), 'Incomplete planner coverage')
    return assigned
