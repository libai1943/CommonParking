"""Score all receipts in an ExportBatch output directory and keep replay files."""
from pathlib import Path
import json, argparse
from evaluate import score
from aggregate import compare,loss_percent

def run(folder):
    base=Path(__file__).resolve().parents[1]
    methods=json.loads((base/'protocol/evaluated_methods.json').read_text())
    target=folder/'assessed'
    target.mkdir(exist_ok=True)
    rows=[]
    for m in methods:
        for i in range(1,13):
            for j in range(1,m['trials']+1):
                key=f"{m['planner']}_{i:02}_{j:02}"
                receipt=folder/'receipts'/(key+'.json')
                row=score(receipt,target/(key+'.mat'))
                if (row['planner'],row['case_id'],row['trial'])!=(m['planner'],i,j):
                    raise ValueError(f'Unexpected trial in {receipt}')
                (target/(key+'.json')).write_text(json.dumps(row,allow_nan=False),encoding='utf-8')
                rows.append(row)
        print(m['planner'],len(rows),flush=True)
    summary,best=compare(rows)
    for r in rows:
        if r['success']:r['loss_percent']=loss_percent(r,best[r['case_id']]['cost'])
    (folder/'trials400.json').write_text(json.dumps(rows,allow_nan=False),encoding='utf-8')
    (folder/'summary.json').write_text(json.dumps(dict(summary=summary,best=best),indent=2,allow_nan=False),encoding='utf-8')

if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('folder',type=Path)
    run(parser.parse_args().folder.resolve())
