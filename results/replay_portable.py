"""Recheck decisions from MATLAB exports and replay recorded commands on the public vehicle."""
import argparse
from pathlib import Path
import math
import sys
import hashlib
import json
import csv
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'scoring'))
from evaluate import score_record, digest
from fresh_batch import registry, key
from aggregate import compare

def check(condition, message):
    if not condition:
        raise ValueError(message)

def verify(work, ledger, report, planner=None):
    if ledger.resolve() == (ROOT/'results'/'trials400.json').resolve():
        from replay_inputs import verify_inputs
        verify_inputs(work, planner or '')
    rows = json.loads(ledger.read_bytes())
    registered = registry()
    checks = {key(r['planner'],r['case_id'],r['trial']): r for r in rows}
    check(len(checks) == len(rows) and set(checks)==set(registered), 'Incomplete trial ledger')
    compare(rows,verify=True)
    records = []
    for name in sorted(checks):
        recorded = checks[name]
        if planner and recorded['planner'] != planner:
            continue
        meta = work/'native'/(name+'.json')
        native = meta.with_suffix('.mat')
        receipt = json.loads((work/'receipts'/(name+'.json')).read_bytes())
        check(digest(meta)==receipt['metadata_sha256']==recorded['metadata_sha256'], name+': metadata')
        check(Path(receipt['source_file']).resolve()==native.resolve(),name+': native file')
        if receipt.get('reference_file'):
            check(Path(receipt['reference_file']).resolve()==(work/'receipts'/'references'/(name+'.mat')).resolve(),name+': reference file')
        controls = None
        command_file = work/'controls'/(name+'.npy')
        check(command_file.is_file()==recorded['success'],name+': command file')
        if recorded['success']:
            controls = np.load(command_file,allow_pickle=False)
            check(controls.shape==(recorded['control_count'],8) and controls.dtype==np.dtype('<f8')
                  and hashlib.sha256(controls.tobytes()).hexdigest()==recorded['command_hash'],
                  name+': recorded command stream')
        result = score_record(receipt, None, recorded_controls=controls)
        for k in ('planner','trial','case_id','seed','native_success','native_code','success','scored'):
            check(result[k]==recorded[k],name+': '+k)
        if recorded['success']:
            for k in ('command_hash','open_hit_count','closed_hit_count','closed_frame_count','control_count'):
                check(result[k]==recorded[k],name+': '+k)
            for k in ('segment_stops','fixed_point_releases','terminal_solves','open_boundary_errors'):
                np.testing.assert_allclose(result[k],recorded[k],rtol=1e-9,atol=1e-8,err_msg=name+': '+k)
        for k,v in result.items():
            if isinstance(v,(float,int)) and k!='tracking_wall_s':
                check(math.isclose(v,recorded[k],rel_tol=1e-9,abs_tol=1e-8),name+': '+k)
        check(result['scored']==('total_cost' in result),name+': score availability')
        records.append([name,digest(native),recorded['source_sha256'],result['success'],
                        result.get('closed_hit_count',''),result.get('total_cost','')])
        if len(records)%250==0:
            print(len(records),'verified',flush=True)
    check(records,'No matching planner')
    if report:
        with report.open('x',encoding='utf-8-sig',newline='') as f:
            writer=csv.writer(f)
            writer.writerow(('trial','public_native_sha256','source_sha256','admitted','contact_frames','total_cost'))
            writer.writerows(records)
    print('Verified',len(records),'calls,',sum(q[3] for q in records),'executions and',
          sum(q[-1] != '' for q in records),'scores.')

if __name__=='__main__':
    args=argparse.ArgumentParser(description=__doc__)
    args.add_argument('--work',type=Path,required=True,help='Directory containing native, controls and receipts')
    args.add_argument('--trials',type=Path,default=ROOT/'results'/'trials400.json')
    args.add_argument('--planner',help='Check one planner by its directory name')
    args.add_argument('--report',type=Path,help='Save a new CSV of replay decisions')
    opt=args.parse_args()
    verify(opt.work.resolve(),opt.trials,opt.report,opt.planner)
