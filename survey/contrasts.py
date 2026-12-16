"""Reproduce the paired task contrasts without treating a family label as a causal variable."""
from pathlib import Path
from statistics import mean,median
import json,math
root=Path(__file__).parent
def read(n):return json.loads((root/(n+'.json')).read_text('utf-8'))
all_rows = json.loads((root.parent/'results/trials400.json').read_text('utf-8'))
assert len(all_rows)==5736
roster=read('roster')
published=json.loads((root.parent/'results/methods.json').read_text('utf-8-sig'))
assert {p['planner'] for p in published if p['in_narrative']}==set(roster)
rows=[r for r in all_rows if r['planner'] in roster]
methods=read('roster')
def subset(p,i=None):return [r for r in rows if r['planner']==p and (i is None or r['case_id']==i)]
def avg(g,k):return mean(r[k]for r in g)
def clear(g):return [r for r in g if r['success'] and not r['closed_hit_count']]
s=read('results')
for p in ('CC_PRM','HA_CG','HJBA','RRTStarConnect'):
 print(p)
 for i in [1,2]:
  g=subset(p,i)
  assert len(clear(g))==len(g)==methods[p]['repetitions']
  print('  case',i,'calls',len(g),'reversals',round(avg(g,'gear_changes'),3),'time to rest',round(avg(g,'execution_s'),3))
g=subset('HJBA')
print('HJBA means in seconds for preparation, search and full planning',*[round(avg(g,k),6)for k in ('guidance_s','solver_stage_s','planning_s')])
print('Case 9 shared search and swept check',subset('HA_CG',9)[0]['seed_search_s'])
g=[r for r in subset('HOPE',9)if r['success']]
print('HOPE case 9 admitted, clear, median T, mean T, most reversals',len(g),len(clear(g)),median(r['execution_s']for r in g),avg(g,'execution_s'),max(r['gear_changes']for r in g))
g=clear(g)
print('HOPE case 9 contact-free, median T, mean T, most reversals',len(g),median(r['execution_s']for r in g),avg(g,'execution_s'),max(r['gear_changes']for r in g))
for family,a in s['coverage'].items():
 print(family,'all calls eligible',len(a['complete']),'all calls contact-free',len(a['all_clear']))
for p in sorted(methods):
 if not methods[p]['family'].startswith('Numerical'):continue
 pairs=[(a,b)for i in range(1,13)for a in clear(subset(p,i))for b in clear(subset('HA_CG',i))]
 if pairs:
  print(p,'paired clear tasks vs HA*+CG',len(pairs),'shorter T',sum(a['execution_s']<b['execution_s']for a,b in pairs),'lower J',sum(a['total_cost']<b['total_cost']for a,b in pairs),'median T difference',round(median(a['execution_s']-b['execution_s'] for a,b in pairs),2))
colliding=[r for r in rows if r['success'] and r['closed_hit_count']]
if colliding: print('Minimum loss among trials with contact (%)',min(r['loss_percent'] for r in colliding))

trio=['HA_CG','TriangleArea','RITP']
common=[i for i in range(1,13) if all(len(clear(subset(p,i)))==1 for p in trio)]
print('Matched tasks for three refinements',common)
assert common==[i for i in range(1,13) if i!=9]
for p in trio[1:]:
    paired=[(clear(subset(p,i))[0],clear(subset('HA_CG',i))[0]) for i in common]
    assert all(a['seed_search_s']==b['seed_search_s']>0 for a,b in paired)
    dt=[a['execution_s']-b['execution_s'] for a,b in paired]
    print(p,'shorter T',sum(v<0 for v in dt),'lower J',sum(a['total_cost']<b['total_cost'] for a,b in paired),'median T change',round(median(dt),1))
