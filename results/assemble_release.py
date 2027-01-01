"""Assemble an independently verifiable checkout from a completed staged run.

Use a separate, new directory. Only the independent candidate study is shared
across releases. No ranked results or command archives are taken from the checkout.
No git operations are performed.
"""
import argparse
import csv
import hashlib
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[1]
def demand(ok, reason):
    if not ok:
        raise ValueError(reason)

def sha(path):
    with path.open('rb') as f:
        return hashlib.file_digest(f, 'sha256').hexdigest()

def content(path):
    return json.loads(path.read_bytes())

def sources():
    groups = {'experiments', 'cases', 'common', '+cp', 'evaluation', 'figures', 'planners', 'protocol',
              'results', 'scoring', 'survey', 'tests'}
    names = {'.gitattributes', '.gitignore', 'LICENSE', 'README.md', 'SETUP.md', 'verify_release.py', 'RunCommonParking.cmd'}
    allowed = {'.m','.py','.c','.cpp','.hpp','.h','.md','.txt','.data','.json','.ps1','.csv','.mat'}
    for path in sorted(ROOT.rglob('*')):
        rel = path.relative_to(ROOT)
        if '.git' in rel.parts or '__pycache__' in rel.parts:
            continue
        if len(rel.parts)==1:
            if path.name not in names and path.suffix!='.m':
                continue
        elif rel.parts[0] not in groups:
            continue
        if not path.is_file():
            continue
        if rel.as_posix() in ('survey/accepted-manuscript.pdf',
                              'figures/frontiers/README.md', 'figures/frontiers/reconstruct.py',
                              'figures/frontiers/audit_calls.py', 'figures/frontiers/calls.csv',
                              'figures/frontiers/candidates.csv.gz', 'figures/frontiers/timing.json',
                              'figures/frontiers/figure10.pdf', 'figures/frontiers/figure10.png'):
            demand(not path.is_symlink() and path.resolve().is_relative_to(ROOT), str(rel))
            yield rel
            continue
        if rel.as_posix()=='protocol/clock_sources.json':
            continue  # Produced only for a distribution with separate measured sources.
        if rel.parts[0] in ('figures','results') and not (
                rel.parts[:3]==('figures','frontiers','fullbudget') and path.suffix in {'.py','.md'} or
                len(rel.parts)==2 and (path.suffix=='.py' or rel.as_posix()=='results/methods.json')):
            continue
        if rel.as_posix()=='survey/results.json':
            continue
        if path.name not in names | {'NOTICE'} and path.suffix not in allowed:
            continue
        demand(not path.is_symlink() and path.resolve().is_relative_to(ROOT), str(rel))
        yield rel

def source_check():
    data = list(sources())
    roster = {m['planner'] for m in content(ROOT/'results/methods.json')}
    with (ROOT/'protocol/literature_map.csv').open(encoding='utf-8-sig',newline='') as f:
        rows = list(csv.DictReader(f))
    registry=content(ROOT/'protocol/evaluated_methods.json')
    demand(len(rows)==len(roster)==len(registry)>0 and {m['planner'] for m in registry}==roster
           and {r['planner'] for r in rows}==roster, 'Literature coverage')
    files = {f.as_posix() for f in data}
    demand('survey/accepted-manuscript.pdf' in files, 'Missing accepted manuscript')
    for row in rows:
        for path in row['implementation_files'].split(' | '):
            demand(path in files, 'Missing implementation file '+path)
    demand(not any(s.startswith(('results/examples/', 'figures/data/','data/')) for s in files), 'Old data')
    demand('results/trials400.json' not in files and 'results/CommonParking.xlsx' not in files, 'Old results')
    print(len(data), 'source files and', len(rows),'literature records', flush=True)
    return data

def build(stage, destination, evidence=None):
    stage, dst = stage.resolve(), destination.resolve()
    for path in (ROOT,stage):
        demand(not dst.is_relative_to(path) and not path.is_relative_to(dst), 'Use a separate directory')
    demand(not dst.exists(), 'Choose a new destination')
    data = source_check()
    manifest = content(stage/'RELEASE.json')
    payload = manifest['files']
    actual = {f.relative_to(stage).as_posix() for f in stage.rglob('*') if f.is_file()}
    demand(actual==set(payload)|{'RELEASE.json'}, 'Untracked or missing staging files')
    expected = {'results/'+s+'.json' for s in ('completeness','initial_states','direction_audit',
                'input_checks','stage_audit','solver_flags','release_manifest','summary','trials400','interpretation')}
    expected.update('figures/data/HA_CG_%02d_01.npz'%i for i in range(1,13))
    expected.update(('results/CommonParking.xlsx','sheetdata.json','result_tables.md'))
    demand(expected <= set(payload), 'Missing new data or workbook')
    for name, hexdigest in payload.items():
        f=stage/name
        demand(f.resolve().is_relative_to(stage) and not f.is_symlink() and sha(f)==hexdigest, name)
        demand(name in expected or (f.parent==stage/'results/examples' and f.suffix=='.mat'), name)
    detail = content(stage/'results/release_manifest.json')
    demand(detail['complete']['run_sha256']==manifest['run_sha256'], 'Different campaign')
    calls=12*sum(m['trials'] for m in content(ROOT/'protocol/evaluated_methods.json'))
    demand(detail['complete']['attempts']==detail['complete']['expected']==calls, 'Incomplete campaign')
    pending = dst.with_name(dst.name+'.pending-'+os.urandom(4).hex())
    pending.mkdir(parents=True)
    def command(*args, capture=False):
        return subprocess.run([sys.executable,'-B',*args],cwd=pending,check=True,
                              stdout=subprocess.PIPE if capture else None).stdout
    print('Building and checking',pending,flush=True)
    for rel in data:
        (pending/rel).parent.mkdir(parents=True,exist_ok=True)
        shutil.copyfile(ROOT/rel,pending/rel)
    for name, hexdigest in payload.items():
        if name in ('sheetdata.json','result_tables.md'):
            continue
        file=pending/name
        file.parent.mkdir(parents=True,exist_ok=True)
        demand(not file.exists(), name)
        shutil.copyfile(stage/name,file)
        demand(sha(file)==hexdigest,name)
    example, = (pending/'results/examples').glob('HA_CG_*.mat')
    for doc in (pending/'README.md',pending/'scoring/README.md'):
        doc.write_bytes(doc.read_bytes().replace(b'results/examples/HA_CG_01_01.mat',
                ('results/examples/'+example.name).encode()))
    # A full new measurement has a single group. Avoid inheriting observations
    # specific to the archived timing study in the generated measurement guide.
    notes = pending / 'protocol' / 'measurements.md'
    if notes.exists() and 'batches' not in detail:
        notes.write_bytes((
            '# Measurement inputs\n\n'
            'The [manifest](../results/release_manifest.json) records the source and evaluator hashes '
            'for this campaign. Every planner contributes its entire registered trial set. '
            'Run `python verify_release.py --replay` to check the publication.\n\n'
            'Use `python results/interpretation.py` to verify [coverage, terminal pose and reversal counts]'
            '(../results/interpretation.json). Comparing the final physical pose with the open-loop window '
            'is descriptive only. Planning success and cost use the [shared rules](../scoring/README.md).\n'
        ).encode())
    # A local campaign can be inspected before publishing any raw archives.
    doc = pending / 'README.md'
    public = 'The public [trial archives](results/evidence) contain one ZIP per planner. Each attempt has a MATLAB output and a timing and status record. Each admitted attempt also includes the NMPC commands, including runs with contact. The [archive index](results/evidence/portable_index.json) distinguishes original MAT files from portable copies where local working directories and solver-library paths are replaced by a dot. The TDR-OBCA speed QP settings are stored as fields with their original values, so inspecting the record does not require the MATLAB options class. The recorded hashes in the trial ledger refer to the measurement files. The index supplies the hashes of the distributed copies.'
    local = 'This local checkout keeps the original measurements in the run directory. To include portable trial archives, follow [Share a new run](SETUP.md#share-a-new-run).'
    text = doc.read_text(encoding='utf-8')
    text = text.replace(public,local) if evidence is None else text.replace(local,public)
    doc.write_bytes(text.encode('utf-8'))
    if evidence is not None:
        evidence = evidence.resolve(strict=True)
        files = {m['planner']+'.zip' for m in content(ROOT/'results/methods.json')} | {'portable_index.json'}
        demand({p.name for p in evidence.iterdir()} == files, 'Unexpected evidence directory')
        target = pending/'results'/'evidence'
        target.mkdir()
        for filename in sorted(files):
            source=evidence/filename
            demand(source.is_file() and not source.is_symlink() and source.resolve().parent==evidence, filename)
            shutil.copyfile(source,target/filename)
        command('results/trial_evidence.py','--verify','--archives',str(target))
    command('protocol/build_guide.py')
    command('results/build_readme.py')
    demand((stage/'result_tables.md').read_bytes() in (pending/'README.md').read_bytes(),'Stale result tables')
    command('survey/audit.py','survey/results.json')
    json.loads(command('survey/contrasts.py','--json',capture=True))
    command('figures/draw_cases.py')
    command('figures/draw_overview.py')
    files=[f for f in sorted(pending.rglob('*')) if f.is_file()]
    for path in files:
        demand(path.stat().st_size < 100*1024*1024, 'File too large for git '+str(path))
    (pending/'SHA256SUMS').write_bytes(''.join(f'{sha(f)}  {f.relative_to(pending).as_posix()}\n'
                                               for f in files).encode('utf-8'))
    command('verify_release.py','--replay')
    print('Verified',len(files),'payload files',flush=True)
    pending.rename(dst)
    print('Complete verified checkout:',dst,flush=True)

if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--stage',type=Path)
    p.add_argument('--dest',type=Path)
    p.add_argument('--evidence',type=Path,help='Complete portable evidence ZIP set for this exact ledger')
    p.add_argument('--check-source',action='store_true')
    a=p.parse_args()
    if a.check_source:
        source_check()
    elif a.stage and a.dest:
        build(a.stage,a.dest,a.evidence)
    else:
        p.error('Specify --stage and --dest, or use --check-source')
