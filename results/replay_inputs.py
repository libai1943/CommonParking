"""Bind a complete public extraction (or one named method) to its release."""
import hashlib
import json
import sys
from pathlib import Path
from trial_evidence import read_ledger, require, check_meta
ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'protocol'))
from measurement_sources import validate_batches, reference_sources
from source_manifest import source_manifest


def unique(pairs):
    d = dict(pairs)
    require(len(d) == len(pairs), 'Duplicate JSON key')
    return d


def public_index():
    names = ('results/release_manifest.json','results/trials400.json',
             'results/evidence/portable_index.json')
    hashes = {p:h for h,p in (s.split('  ',1) for s in (ROOT/'SHA256SUMS').read_text().splitlines())}
    def checked(p):
        blob = (ROOT/p).read_bytes()
        require(hashlib.sha256(blob).hexdigest()==hashes[p], p+' differs from the release')
        return blob
    report = json.loads(checked(names[0]), object_pairs_hook=unique)
    checked(names[1])
    trial_sha, groups = read_ledger(ROOT/names[1])
    index = json.loads(checked(names[2]), object_pairs_hook=unique)
    require(trial_sha == index['trials_sha256'] == report['complete']['trials_sha256'], 'Ledger identity')
    registry = json.loads((ROOT/'protocol/evaluated_methods.json').read_bytes())
    require(len(registry)==len(groups) and set(groups)==set(index['planners'])==
            {p['planner'] for p in registry}, 'Planner coverage')
    for p in registry:
        name = p['planner']
        require(len(groups[name])==12*p['trials'] and groups[name].keys()==index['planners'][name].keys(),
                name+' incomplete index')
    rows = [r for g in groups.values() for r in g.values()]
    if report['sources'] != source_manifest():
        checked('protocol/clock_sources.json')
    live, _ = reference_sources(report)
    require(live==report['sources'], 'Published sources do not match')
    if 'batches' in report:
        files = report['published_evaluator_files']
        require(all(hashlib.sha256((ROOT/p).read_bytes()).hexdigest()==h for p,h in files.items()),
                'Changed evaluator source')
        owners = validate_batches(report, live, files, rows)
        for p,records in groups.items():
            policy, stamp, implementation = owners[p]
            for key,r in records.items():
                require((r['configuration_id'],r['frozen_manifest_sha256'],r['run_sha256'],
                         r['planner_source_sha256']) == (policy['configuration_id'],
                         policy['frozen_manifest_sha256'],stamp,implementation), key+' measurement identity')
    else:
        ids = {(r['configuration_id'], r['frozen_manifest_sha256'],r['run_sha256']) for r in rows}
        require(len(ids)==1 and all(r['frozen_manifest_sha256']==live['manifest'] and
                r['planner_source_sha256']==live['planners'][r['planner']] for r in rows),
                'Unexpected campaign in single-run release')
    return groups, index['planners']


def verify_inputs(work, planner='', public=None):
    groups, index = public if public is not None else public_index()
    require(not planner or planner in groups, 'Unknown planner')
    native = Path(work).resolve()/'native'
    methods = [planner] if planner else sorted(groups)
    wanted = {k+s for p in methods for k in groups[p] for s in ('.mat','.json')}
    entries = list(native.iterdir())
    require({f.name for f in entries}==wanted and len(entries)==len(wanted)
            and all(f.is_file() and not f.is_symlink() for f in entries), 'Incomplete or unexpected native files')
    items = []
    for p in methods:
        for tag,r in sorted(groups[p].items()):
            src = native/(tag+'.mat')
            check_meta(src.with_suffix('.json').read_bytes(),r,tag)
            entry = index[p][tag]
            with src.open('rb') as f:
                sha = hashlib.file_digest(f,'sha256').hexdigest()
            require(sha==entry['mat_sha256'] and entry['sanitized'] is (sha!=r['source_sha256']),
                    tag+' incorrect public MAT')
            item = {k:r[k] for k in ('planner','case_id','trial','seed')}
            items.append(dict(item,source_file=str(src),mat_hash=sha,meta_hash=r['metadata_sha256']))
    return items


if __name__ == '__main__':
    import argparse
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('work',type=Path)
    parser.add_argument('output',type=Path)
    parser.add_argument('--planner',default='')
    args = parser.parse_args()
    items = verify_inputs(args.work,args.planner)
    with args.output.open('x',encoding='ascii') as f:
        json.dump(items,f,ensure_ascii=True)
    print('Validated', len(items), 'published native pairs.')
