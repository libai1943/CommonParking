from pathlib import Path
import json,hashlib
root=Path(__file__).resolve().parents[1]
manifest=json.loads((root/'docs/RESULT_MANIFEST.json').read_text(encoding='utf-8'))
for item in manifest['files']:
    f=root/item['path'];data=f.read_bytes()
    if f.suffix in ['.json','.csv','.txt','.md']:data=data.replace(b'\r\n',b'\n')
    assert len(data)==item['bytes'] and hashlib.sha256(data).hexdigest()==item['sha256'],item['path']
print('Verified',len(manifest['files']),'saved result files; text line endings normalized to LF.')
