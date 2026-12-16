"""Recompute the manuscript results using the Python standard library."""
from collections import defaultdict, Counter
from pathlib import Path
from statistics import median, fmean
import math, json, sys
root=Path(__file__).resolve().parent
def read(n):return json.loads((root/(n+'.json')).read_text('utf-8'))
def eq(a,b):assert math.isclose(a,b,abs_tol=1e-8,rel_tol=1e-10),(a,b)
methods=read('roster')
all_rows = json.loads((root.parent/'results/trials400.json').read_text('utf-8'))
assert len(all_rows)==5736
roster=read('roster')
published=json.loads((root.parent/'results/methods.json').read_text('utf-8-sig'))
assert {p['planner'] for p in published if p['in_narrative']}==set(roster)
rows=[r for r in all_rows if r['planner'] in roster]
ref={str(i):min(r['total_cost'] for r in all_rows if r['case_id']==i and r['success'] and not r['closed_hit_count'])for i in range(1,13)}
assert len(rows)==4188 and len(methods)==30 and len(ref)==12
seen=set()
groups=defaultdict(list)
coverage=Counter()
for r in rows:
    p=r['planner']
    i=r['case_id']
    k=p,i,r['trial']
    assert k not in seen and 1<=i<=12 and 1<=r['trial']<=methods[p]['repetitions']
    seen.add(k)
    eq(r['planning_s'],r['seed_search_s']+r['guidance_s']+r['solver_stage_s'])
    if (r['guidance_s']>0)!=(p=='HJBA'):raise ValueError(k)
    groups[p,i].append(r)
    if not r['success']:
        assert 'total_cost' not in r and 'loss_percent' not in r
        continue
    assert r['solver_stage_s']<=100 and not r['open_hit_count'] and abs(r['final_speed_mps'])<=.0100000001
    assert max(abs(r[f])for f in ('initial_steering_rad','initial_speed_mps'))<=1e-6
    q=r['closed_hit_count']/r['closed_frame_count']
    C=10000*int(q>0)+1000*q
    eq(C,r['closed_collision_penalty'])
    E=r['effort_integral']+r['steering_integral']+5*r['gear_changes']
    D=1e4*(r['tracking_absolute_area_m2']+r['tracking_mean_squared_pose_gap'])*(1+1e4*r['projected_uncompleted_fraction']**2)
    B=1e4*(abs(r['terminal_dx_m'])+abs(r['terminal_dy_m'])+r['terminal_heading_error_rad'])
    eq(B,r['terminal_position_penalty']+r['terminal_heading_penalty'])
    J=100*r['execution_s']+E+D+C+B
    eq(J,r['total_cost'])
    R=ref[str(i)]
    eq(100*(max(J-C-R,0)+C)/R,r['loss_percent'])
    if not q:assert J>=R-1e-8
    coverage[p]+=1
fields=('execution_s','smoothness_cost','loss_percent','gear_changes','closed_collision_penalty','tracking_penalty','terminal_position_penalty','terminal_heading_penalty')
cases=defaultdict(dict)
table={}
for p,m in methods.items():
    allcalls=[]
    for i in range(1,13):
        g=groups[p,i]
        assert len(g)==m['repetitions']
        allcalls+=g
        valid=[x for x in g if x['success']]
        clear=[x for x in valid if not x['closed_hit_count']]
        a=dict(solved=len(valid),clear=len(clear),seconds=fmean(x['planning_s']for x in g))
        if valid:a.update({f:fmean(x[f]for x in valid)for f in fields})
        if clear:a['clear_execution_s']=fmean(x['execution_s'] for x in clear)
        cases[p][i]=a
    solved=[v for v in cases[p].values()if v['solved']]
    table[p]=dict(calls=len(allcalls),valid=coverage[p],tasks=len(solved),seconds=fmean(x['planning_s']for x in allcalls),open_runs=sum(x.get('open_hit_count',0)>0 for x in allcalls),closed_runs=sum(x['success'] and x['closed_hit_count']>0 for x in allcalls),**{f:fmean(x[f] for x in solved)if solved else None for f in fields})
classes={}
for family in sorted({m['family']for m in methods.values()}):
    names=[p for p in methods if methods[p]['family']==family]
    complete=[p for p in names if table[p]['valid']==table[p]['calls']]
    clear=[p for p in complete if not table[p]['closed_runs']]
    classes[family]=dict(methods=names,complete=complete,all_clear=clear,all_clear_medians_s=[median(cases[p][i]['execution_s'] for p in clear)for i in range(1,13)]if clear else [])
h=[r for r in groups['HOPE',9]if r['success']]
hc=[r for r in h if not r['closed_hit_count']]
d=dict(valid=sum(coverage.values()),attempts=len(rows),with_contact=sum(r['closed_runs'] for r in table.values()),table_II=table,case_means=cases,coverage=classes,
 HOPE_case9=dict(n=len(h),clear=len(hc),clear_median=median(x['execution_s'] for x in hc),clear_mean=fmean(x['execution_s'] for x in hc),clear_max_switches=max(x['gear_changes']for x in hc),median=median(x['execution_s']for x in h),mean=fmean(x['execution_s']for x in h),max_switches=max(x['gear_changes']for x in h)))
out=json.dumps(d,indent=2,allow_nan=False)
if len(sys.argv)>1:Path(sys.argv[1]).write_text(out,encoding='utf-8')
else:
    def close(x,y):
        if isinstance(x,dict):
            assert set(x)==set(y)
            for k in x:close(x[k],y[k])
        elif isinstance(x,list):
            assert len(x)==len(y)
            for a,b in zip(x,y):close(a,b)
        elif isinstance(x,float):eq(x,y)
        else:assert x==y
    close(read('results'),json.loads(out))
    print('All trial keys, clock sums, costs, losses, category counts and table values verified.')
