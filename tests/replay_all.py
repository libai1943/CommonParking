"""Verify every saved execution against the trial ledger for the same campaign."""
from pathlib import Path
import argparse
import csv
import json
import math
import sys
import time

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'scoring'))
from evaluate import digest, replay
from aggregate import compare
from fresh_batch import registry, key
import numpy as np


def require(value, message):
    if not value:
        raise ValueError(message)


def verify(folder, ledger, report=None):
    rows = json.loads(ledger.read_bytes())
    jobs = registry()
    require(jobs and len(jobs) == len(rows),
            f"Expected {len(jobs)} scheduled calls, found {len(rows)} ledger rows")
    source = {key(v['planner'], v['case_id'], v['trial']): v for v in rows}
    require(set(source) == set(jobs), 'Trial IDs differ from the schedule')
    expected = {name for name, row in source.items() if row['success']}
    require({q.stem for q in folder.glob('*.mat')} == expected, 'Unexpected or missing executions')
    compare(rows, verify=True)
    records = []
    started = time.monotonic()
    for name in sorted(source):
        row = source[name]
        require(jobs[name] == (row['planner'],row['case_id'],row['trial'],row['seed']),name)
        if not row['success']:
            require(not row['scored'] and 'total_cost' not in row and 'archive_sha256' not in row,name)
            continue
        file = folder / (name+'.mat')
        require(row['native_success'] and digest(file)==row['archive_sha256'], name+': native/hash')
        result = replay(file)
        for k in ('planner','trial','case_id','success','scored','command_hash',
                  'open_hit_count','closed_hit_count','closed_frame_count','control_count'):
            require(row[k] == result[k], name+': '+k)
        for k,v in result.items():
            if isinstance(v,(float,int)):
                require(math.isclose(v,row[k],rel_tol=1e-9,abs_tol=1e-8), name+': '+k)
        for k in ('segment_stops','fixed_point_releases','terminal_solves','open_boundary_errors'):
            np.testing.assert_allclose(result[k],row[k],rtol=1e-9,atol=1e-8,err_msg=name+': '+k)
        require(result['scored'] == (result['closed_hit_count'] == 0) == ('total_cost' in result), name)
        records.append([name,row['archive_sha256'],result['command_hash'],result['closed_hit_count'],
                        result.get('total_cost','')])
        if len(records)%500 == 0:
            print(f'{len(records)}/{len(expected)} checked, {time.monotonic()-started:.1f} s', flush=True)
    if report:
        with report.open('x',encoding='utf-8-sig',newline='') as f:
            writer=csv.writer(f)
            writer.writerow(['trial','archive_sha256','command_hash','contact_frames','total_cost'])
            writer.writerows(records)
    print(f'{len(rows)} calls, {len(records)} command replays, {sum(x["scored"] for x in rows)} scored')


if __name__ == '__main__':
    args=argparse.ArgumentParser(description=__doc__)
    args.add_argument('--assessed',type=Path,required=True)
    args.add_argument('--trials',type=Path,default=ROOT/'results'/'trials400.json')
    args.add_argument('--report',type=Path,help='New CSV path for the verified command and score digests')
    options=args.parse_args()
    verify(options.assessed,options.trials,options.report)
