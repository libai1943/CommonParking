"""Score immutable timed candidates after their planning call, then assemble the plot input."""
import argparse
import hashlib
import csv
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
import json
from pathlib import Path
import math
import sys
import time
import traceback
import numpy as np
from scipy.io import loadmat

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'scoring'))
from evaluate import score_record
from fresh_batch import registry as protocol_registry

FIELDS = ('planner case_id trial status candidate stage_s admitted contact_frames J expected_trials '
          'seed native_value preparation_s return_stage_s return_wall_s stage source_sha256').split()


def read(path):
    return json.loads(path.read_bytes())


REPEATS = read(Path(__file__).with_name('roster.json'))
METHODS = tuple(REPEATS)


def registry():
    """Keep the benchmark's actual case, repeat and seed, restricted to the frontier roster."""
    survey=read(ROOT/'survey/roster.json')
    if len(REPEATS)!=12 or any(type(n) is not int or n not in (1,30)
                               or survey.get(p,{}).get('repetitions')!=n for p,n in REPEATS.items()):
        raise ValueError('Invalid survey planner or repeat count in the frontier roster')
    calls={k:job for k,job in protocol_registry().items() if job[0] in REPEATS}
    if len(calls)!=2580 or Counter(job[0] for job in calls.values())!={p:12*n for p,n in REPEATS.items()}:
        raise ValueError('Frontier calls disagree with the registered design')
    return calls


def save(path,data):
    temp=path.with_suffix('.tmp')
    temp.write_text(json.dumps(data,allow_nan=False),encoding='utf8')
    temp.replace(path)


def checked_capture(folder,job):
    record=read(folder/'ready.json')
    assert record==read(folder/'capture.json')
    assert tuple(record[k] for k in ('planner','case_id','trial','seed'))==job
    assert record['expected_trials']==REPEATS[job[0]] and record['return_status']!='planner_exception'
    assert record['limit_s']==100 and record['preparation_s']>=0
    assert abs(record['preparation_s']+record['return_stage_s']-record['return_wall_s'])<1e-7
    n=record['candidates']
    assert not n or record['preparation_s']<=record['limit_s']
    stamps=np.atleast_1d(record['stage_s'])
    costs=np.atleast_1d(record['native_value'])
    assert len(stamps)==n==len(costs) and np.all(np.diff(stamps)>=0) and np.all(np.diff(costs)<0)
    assert len(list(folder.glob('*_c*.mat')))==n
    return record,stamps,costs


def score(folder,job,pool):
    record,stamps,costs=checked_capture(folder,job)
    jobs=[(folder,job,record,i,stamp,cost) for i,(stamp,cost) in enumerate(zip(stamps,costs),1)]
    values=list(pool.map(candidate,jobs,chunksize=2))
    save(folder/'scores.json',values)


def candidate(args):
    folder,job,record,i,stamp,cost=args
    assert 0<=stamp<=min(100,record['return_stage_s']+1e-5) and math.isfinite(cost)
    tag=f'{folder.name}_c{i:06d}'
    src=folder/(tag+'.mat')
    meta=read(folder/'receipts'/(tag+'.json'))
    assert Path(meta['source_file']).resolve()==src.resolve()
    assert tuple(meta[k] for k in ('planner','case_id','trial','seed'))==job
    assert abs(meta['solver_stage_s']-stamp)<1e-8
    assert abs(meta['planning_s']-record['preparation_s']-stamp)<1e-8
    native=loadmat(src,simplify_cells=True,variable_names='result')['result']
    assert math.isclose(native['solver']['native_cost'],cost,rel_tol=1e-12,abs_tol=1e-12)
    # Reuse the production gates and controller. Rejected/contact rows keep an empty J.
    row=score_record(meta,None)
    assert row['scored']==(row['success'] and row['closed_hit_count']==0)==('total_cost' in row)
    row.update(source_sha256=meta['source_sha256'],candidate=i,stage_s=float(stamp),native_value=float(cost))
    return row


def check_cached(folder,job):
    record,times,costs=checked_capture(folder,job)
    scores=read(folder/'scores.json')
    assert len(scores)==record['candidates']
    for i,r in enumerate(scores,1):
        key=f'{folder.name}_c{i:06d}'
        meta=read(folder/'receipts'/(key+'.json'))
        assert r['candidate']==i and r['stage_s']==times[i-1] and r['native_value']==costs[i-1]
        assert 0<=times[i-1]<=min(100,record['return_stage_s']+1e-5)
        for obj in (r,meta):
            assert tuple(obj[k] for k in ('planner','case_id','trial','seed'))==job
        assert abs(meta['solver_stage_s']-r['stage_s'])<1e-8
        assert abs(meta['planning_s']-record['preparation_s']-r['stage_s'])<1e-8
        assert r['source_sha256']==meta['source_sha256']==hashlib.sha256((folder/(key+'.mat')).read_bytes()).hexdigest()
        assert r['scored']==(r['success'] and r['closed_hit_count']==0)==('total_cost' in r)
        if r['scored']:assert math.isfinite(r['total_cost']) and r['total_cost']>0


def gather(folder,dest,selected=METHODS):
    calls=registry()
    if not set(selected)<=REPEATS.keys():
        raise ValueError('Unknown planner in frontier selection')
    done=0
    count=0
    rows=[]
    for tag,(p,c,n,seed) in calls.items():
        if p not in selected:continue
        count+=1
        f=folder/tag
        base=dict(planner=p,case_id=c,trial=n,seed=seed,expected_trials=REPEATS[p])
        if (f/'scores.json').is_file():
            results=read(f/'scores.json')
            call=read(f/'ready.json')
            assert tuple(call[k] for k in ('planner','case_id','trial','seed','expected_trials'))==(p,c,n,seed,REPEATS[p])
            assert len(results)==call['candidates']
            base.update({k:call[k] for k in ('preparation_s','return_stage_s','return_wall_s','stage')})
            base['status']='complete'
            done+=1
            if not results:rows.append(base)
            for i,r in enumerate(results,1):
                assert tuple(r[k] for k in ('planner','case_id','trial','seed'))==(p,c,n,seed)
                assert r['candidate']==i and r['scored']==('total_cost' in r)
                rows.append(dict(base,candidate=i,stage_s=r['stage_s'],native_value=r['native_value'],
                    source_sha256=r['source_sha256'],admitted=int(r['success']),
                    contact_frames=r.get('closed_hit_count',''),J=r.get('total_cost','')))
        else:
            base['status']='error' if (f/'error.txt').exists() or (f/'evaluation_error.txt').exists() else (
                'running' if f.is_dir() else 'pending')
            rows.append(base)
    temp=dest.with_suffix('.part')
    with temp.open('w',encoding='utf-8',newline='') as stream:
        writer=csv.DictWriter(stream,fieldnames=FIELDS)
        writer.writeheader()
        writer.writerows(rows)
    temp.replace(dest)
    return done,count


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('work',type=Path)
    parser.add_argument('--watch',action='store_true')
    parser.add_argument('--plot',action='store_true')
    parser.add_argument('--workers',type=int,default=1)
    args=parser.parse_args()
    with ProcessPoolExecutor(max_workers=args.workers) as pool:
        process(args,pool)


def process(args,pool):
    work=args.work.resolve()
    folder=work/'calls'
    calls=registry()
    last=-1
    checked=set()
    while True:
        changed=False
        batch_start=time.monotonic()
        # Prefer earlier repeats across methods and tasks on a partial run.
        for f in sorted(folder.iterdir(),key=lambda p:(p.name[-2:],p.name[-5:-3],p.name)):
            if f.name in checked:continue
            if f.is_dir() and f.name not in calls:
                raise ValueError(f'Unregistered frontier call: {f.name}')
            if (f/'scores.json').exists():
                check_cached(f,calls[f.name])
                checked.add(f.name)
                continue
            if not (f/'ready.json').is_file():continue
            if (f/'evaluation_error.txt').exists() and args.watch:continue
            try:
                score(f,calls[f.name],pool)
                checked.add(f.name)
                changed=True
                print('Scored',f.name,flush=True)
                if time.monotonic()-batch_start>=50 and args.watch:break
            except Exception:
                err=traceback.format_exc()
                print(f,err,flush=True)
                (f/'evaluation_error.txt').write_text(err,encoding='utf8')
                if not args.watch:raise
        if changed or last<0 or time.monotonic()-last>120:
            dest=work/'candidates.csv'
            done,total=gather(folder,dest)
            print(f'{done}/{total} calls assessed',flush=True)
            if args.plot and done:
                import subprocess
                subprocess.run([sys.executable,'-B',str(ROOT/'figures/frontiers/fullbudget/plot.py'),
                                str(dest),str(work/'figure'),*(['--final'] if done==total else [])],check=True)
            last=time.monotonic()
            if done==total:break
        if not args.watch or (folder/'STOP').exists() or (work/'STOP_SCORER').exists():break
        time.sleep(1 if changed else 10)


if __name__=='__main__':main()
