"""Hash sources used for each planner. Never include output data or caches."""
from pathlib import Path
from hashlib import sha256
import json
import sys
import os
ROOT=Path(__file__).resolve().parents[1]
def digest(items):
    h=sha256()
    for f in sorted(set(items),key=lambda f:f.relative_to(ROOT).as_posix()):
        if f.is_file() and f.suffix in {'.m','.py','.cpp','.c','.h','.hpp','.json','.mat','.dll','.mexw64'}:
            h.update(f.relative_to(ROOT).as_posix().encode()+b'\0')
            h.update(sha256(f.read_bytes()).digest())
    return h.hexdigest()
def source_manifest():
    opts=ROOT/'protocol'
    config=opts/'live_run.json'
    rules=json.loads(config.read_bytes())
    for key,name in [('registry_sha256','evaluated_methods.json'),('settings_sha256','selected_settings.json')]:
        if sha256((opts/name).read_bytes()).hexdigest()!=rules[key]:
            raise ValueError('Changed protocol file: '+name)
    base=list(ROOT.glob('*.m'))+list((ROOT/'+cp').rglob('*.m'))+list((ROOT/'common').rglob('*'))+list((ROOT/'cases').glob('*.mat'))
    return {'manifest':sha256(config.read_bytes()).hexdigest(),'shared':digest(base),
            'planners':{q['planner']:digest((ROOT/'planners'/q['planner']).rglob('*')) for q in json.loads((opts/'evaluated_methods.json').read_bytes())}}
if __name__=='__main__':
    if os.environ.get('COMMONPARKING_TUNING'):
        raise ValueError('Custom tuning cannot produce registered trial receipts. Clear COMMONPARKING_TUNING.')
    print(json.dumps(source_manifest(),sort_keys=True,indent=2))
