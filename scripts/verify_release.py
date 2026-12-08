"""Verify the complete current CommonParking distribution (standard library)."""
from pathlib import Path
import csv,json,hashlib,collections,math,statistics
ROOT=Path(__file__).resolve().parents[1]
def sha(path):return hashlib.sha256(path.read_bytes()).hexdigest()
def rows(path):return list(csv.DictReader(path.open(encoding='utf-8-sig',newline='')))
def flag(x):
 assert x in ['True','False'],x
 return x=='True'
summary=json.loads((ROOT/'docs/trial_summary.json').read_text(encoding='utf-8'))
case_hashes=json.loads((ROOT/'cases/SHA256.json').read_text(encoding='utf-8'))
assert len(case_hashes)==12
for name,digest in case_hashes.items():
 assert name in {f'Case{i:02}.mat' for i in range(1,13)} and sha(ROOT/'cases'/name)==digest
names={m['planner'] for m in summary};assert len(names)==len(summary)
assert names=={p.name for p in (ROOT/'planners').iterdir() if p.is_dir()}
trials=rows(ROOT/'docs/trial_outcomes.csv');cases=rows(ROOT/'docs/case_outcomes.csv')
assert len({(r['planner'],r['case_id'],r['trial']) for r in trials})==len(trials)
assert {r['planner'] for r in trials}==names
assert len(cases)==12*len(summary)
for m in summary:
 rr=[r for r in trials if r['planner']==m['planner']]
 assert len(rr)==m['calls']==12*m['trials']
 assert {(int(r['case_id']),int(r['trial'])) for r in rr}=={(c,t) for c in range(1,13) for t in range(1,m['trials']+1)}
 assert sum(flag(r['joint']) for r in rr)==m['joint']
 assert abs(m['success_rate']-m['joint']/m['calls'])<1e-14
 assert m['in_narrative'] or 12*m['joint']>=10*m['calls']
 for r in rr:
  assert flag(r['joint'])==(flag(r['native_success']) and flag(r['terminal']) and flag(r['collision_free']) and flag(r['evaluated']))
  assert not flag(r['native_success']) or float(r['planning_wall_s'])<=5
  assert int(r['budget_ms'])==5000
  assert int(r['seed'])==261209000+100*int(r['case_id'])+int(r['trial'])
  stem=f"{m['planner']}_{int(r['case_id']):02}_{int(r['trial']):02}"
  native=json.loads((ROOT/'docs/individual_runs'/m['planner']/(stem+'.json')).read_text(encoding='utf-8'))
  assessed=json.loads((ROOT/'docs/individual_runs'/m['planner']/(stem+'.evaluation.json')).read_text(encoding='utf-8'))
  assert flag(r['native_success'])==(bool(native['planner_status']['success']) and native['planning_wall_s']<=5)
  assert flag(r['evaluated'])==assessed['evaluated']
 for field,reported in m['quality'].items():
  values=[float(r[field]) for r in rr if flag(r['joint'])]
  assert len(values)==reported['n']
  if values:
   for k,v in [('mean',statistics.mean(values)),('median',statistics.median(values)),('min',min(values)),('max',max(values))]:
    assert math.isclose(reported[k],v,rel_tol=1e-12,abs_tol=1e-12),(m['planner'],field,k)
   if len(values)>1:assert math.isclose(reported['sample_variance'],statistics.variance(values),rel_tol=1e-12,abs_tol=1e-12)
 for c in range(1,13):
  cr=next(r for r in cases if r['planner']==m['planner'] and int(r['case_id'])==c)
  assert int(cr['joint'])==sum(flag(r['joint']) for r in rr if int(r['case_id'])==c)
case_quality=json.loads((ROOT/'docs/case_quality.json').read_text(encoding='utf-8'))
assert len(case_quality)==12*len(summary)
for case in case_quality:
 rr=[r for r in trials if r['planner']==case['planner'] and int(r['case_id'])==case['case_id']]
 assert len(rr)==case['calls'] and sum(flag(r['joint']) for r in rr)==case['joint']
 for field,reported in case['quality'].items():
  values=[float(r[field]) for r in rr if flag(r['joint'])]
  assert len(values)==reported['n']
  if values:
   for k,v in [('mean',statistics.mean(values)),('median',statistics.median(values)),('min',min(values)),('max',max(values))]:assert math.isclose(reported[k],v,rel_tol=1e-12,abs_tol=1e-12)
   if len(values)>1:assert math.isclose(reported['sample_variance'],statistics.variance(values),rel_tol=1e-12,abs_tol=1e-12)
contracts=rows(ROOT/'docs/algorithm_contracts.csv')
assert {r['planner'] for r in contracts}==names
for r in contracts:
 for path,digest in json.loads(r['entrypoint_sha256']).items():assert sha(ROOT/path)==digest,path
assert all(t['pass'] for t in json.loads((ROOT/'docs/equation_geometry_tests.json').read_text(encoding='utf-8')))
for record in json.loads((ROOT/'docs/result_manifest.json').read_text(encoding='utf-8')):
 folder=ROOT/'results'/record['planner'];stem=f"Case{record['case_id']:02}"
 if (folder/(stem+'.mat')).exists():data=(folder/(stem+'.mat')).read_bytes()
 else:
  storage=json.loads((folder/(stem+'.storage.json')).read_text(encoding='utf-8'))
  assert all('/' not in n and '\\' not in n and '..' not in n for n in storage['parts'])
  data=b''.join((folder/n).read_bytes() for n in storage['parts'])
  assert len(data)==storage['bytes'] and hashlib.sha256(data).hexdigest()==storage['sha256']
 assert len(data)==record['mat_bytes'] and hashlib.sha256(data).hexdigest()==record['mat_sha256']
for path,digest in json.loads((ROOT/'docs/file_manifest.json').read_text(encoding='utf-8')).items():assert sha(ROOT/path)==digest,path
for f in ROOT.rglob('*'):
 if '.git' in f.relative_to(ROOT).parts:continue
 assert not (f.is_file() and f.suffix.lower() in {'.pdf','.exe','.dll','.lic','.pyd','.pt'}),f
print(f"Verified {len(summary)} current methods, {len(trials)} complete prescribed calls, source hashes and first-call artifacts.")
