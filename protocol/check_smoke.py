"""Smoke calls cannot be mistaken for a full benchmark campaign."""
import sys
import json
from pathlib import Path
root = Path(__file__).resolve().parents[1]
run = Path(sys.argv[1])
methods = json.loads((root/'protocol/evaluated_methods.json').read_bytes())
report = json.loads((run/'evaluated/partial.json').read_bytes())
if report['attempts'] != len(methods) or report['planner_exceptions']:
    raise RuntimeError(report)
for method in methods:
    key = method['planner']
    r = json.loads((run/'evaluated/assessed'/(key + '_03_01.json')).read_bytes())
    if (r['planner'],r['seed'],r['case_id'],r['trial']) != (key,261210301,3,1):
        raise RuntimeError(key)
print(f"Completed all {len(methods)} smoke calls and evaluations. Outcomes: {report['outcomes']}")
