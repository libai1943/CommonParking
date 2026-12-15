"""Check an external HOPE source tree and both model files before inference."""
from __future__ import annotations

import argparse
import hashlib
import json
from pathlib import Path


def validate(source: Path) -> int:
    manifest = json.loads(Path(__file__).with_name('checkpoint.json').read_text(encoding='utf-8-sig'))
    errors = []
    packages = manifest['source_sha256_lf']
    weights = {'model/ckpt/' + manifest['checkpoint']: manifest['sha256'],
               'model/ckpt/autoencoder.pt': manifest['autoencoder_sha256']}
    for name, digest in {**packages, **weights}.items():
        file = source / name
        if not file.is_file():
            errors.append(f'Missing {name}')
            continue
        data = file.read_bytes()
        if name in packages:
            data = data.replace(b'\r\n', b'\n')
        if hashlib.sha256(data).hexdigest() != digest:
            errors.append(f'SHA-256 mismatch for {name}')
    if errors:
        raise ValueError('\n'.join(errors))
    return len(packages) + len(weights)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('source', type=Path, help='HOPE src directory')
    print(f'{validate(parser.parse_args().source)} HOPE files verified.')

