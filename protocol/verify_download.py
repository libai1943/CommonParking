"""Verify the download and all trial identifiers. Uses only Python's standard library."""
from pathlib import Path
import hashlib
import json
import subprocess
import sys

root = Path(__file__).resolve().parents[1]
def check(ok, label):
    if not ok:
        raise ValueError(label)

manifest = (root / 'SHA256SUMS').read_text(encoding='utf-8').splitlines()
for line in manifest:
    digest, name = line.split('  ', 1)
    f = (root / name).resolve(strict=True)
    check(f.is_relative_to(root) and f.is_file(), name)
    with f.open('rb') as stream:
        check(hashlib.file_digest(stream, "sha256").hexdigest() == digest, name)
registry = json.loads((root / 'protocol/evaluated_methods.json').read_bytes())
expected = {(m['planner'], c, r) for m in registry for c in range(1,13) for r in range(1,m['trials']+1)}
trials = json.loads((root / 'results/trials400.json').read_bytes())
for row in trials:
    p, c, r = (row[k] for k in ('planner','case_id','trial'))
    check((p,c,r) in expected, f'Unexpected or duplicate call {p} {c} {r}')
    expected.remove((p,c,r))
    check(row['seed'] == 261210000 + 100*c + r, 'Unexpected trial seed')
    check(row['success'] or not row['scored'], 'Unadmitted trial with score')
    check(bool(row['scored']) == ('total_cost' in row), 'Scoring mismatch')
    check(not row['scored'] or row['closed_hit_count'] == 0, 'Scored contact')
    clocks = [row[k] for k in ('seed_search_s','guidance_s','solver_stage_s')]
    check(all(v >= 0 for v in clocks) and abs(sum(clocks)-row['planning_s']) < 1e-6, 'Stage timing mismatch')
    check(not row['success'] or max(clocks) <= 100, 'Admitted over-budget stage')
check(not expected, 'Missing trial records')
print(f'Verified {len(manifest)} files and {len(trials)} trial IDs, seeds, eligibility flags and clocks.')
archives = root/'results/evidence'
if archives.is_dir():
    subprocess.run([sys.executable,'-B',str(root/'results/trial_evidence.py'),'--verify','--archives',str(archives)],check=True)
else:
    print('Local checkout without archived runs. No archive replay or verification performed.')

# The lightweight launcher can audit source identities without MATLAB, NumPy or SciPy.
report = json.loads((root / 'results/release_manifest.json').read_bytes())
if 'batches' in report:
    from source_manifest import source_manifest
    from measurement_sources import validate_batches, reference_sources
    live, _ = reference_sources(report)
    check(report['sources'] == live, 'Unexpected source tree')
    files = report['published_evaluator_files']
    check(all((root / n).resolve().is_relative_to(root) and
              hashlib.sha256((root / n).read_bytes()).hexdigest() == sha
              for n,sha in files.items()), 'Evaluator files')
    by_planner = validate_batches(report, live, files, trials)
    for row in trials:
        policy, stamp, implementation = by_planner[row['planner']]
        check(row['run_sha256'] == stamp and row['planner_source_sha256'] == implementation and
              row['configuration_id'] == policy['configuration_id'] and
              row['frozen_manifest_sha256'] == policy['frozen_manifest_sha256'], 'Trial source mismatch')
    print('All trial, planner and measurement source identities verified.')
