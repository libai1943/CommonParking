"""Verify examples in the measurement notes from the public MATLAB outputs."""
from collections import Counter
import hashlib
from io import BytesIO
import json
from pathlib import Path
from zipfile import ZipFile

import numpy as np
from scipy.io import loadmat

ROOT = Path(__file__).resolve().parents[1] / 'results'


def require(ok, label):
    if not ok:
        raise ValueError(label)


def records(p, index, ledger, selected=None):
    """Check trial identity and byte hash before inspecting a MATLAB structure."""
    keys = sorted(k for k, r in ledger.items() if r['planner'] == p)
    require(set(index['planners'][p]) == set(keys), p)
    with ZipFile(ROOT / 'evidence' / (p + '.zip')) as archive:
        for tag in keys:
            row = ledger[tag]
            if selected and (row['case_id'], row['trial']) not in selected:
                continue
            raw = archive.read(tag+'.mat')
            digest = hashlib.sha256(raw).hexdigest()
            require(digest == index['planners'][p][tag]['mat_sha256'], tag)
            x = loadmat(BytesIO(raw), simplify_cells=True, variable_names=['result'])['result']
            require((x['planner'], x['case_id'], x['trial_seed']) == (p, row['case_id'], row['seed']), tag)
            yield tag, x


def main():
    raw = (ROOT / 'trials400.json').read_bytes()
    index = json.loads((ROOT / 'evidence' / 'portable_index.json').read_bytes())
    require(hashlib.sha256(raw).hexdigest() == index['trials_sha256'], 'Trial index mismatch')
    ledger = {f"{r['planner']}_{r['case_id']:02d}_{r['trial']:02d}": r for r in json.loads(raw)}
    args = (index, ledger)
    (tag, x), = records('GHATarget', *args, {(2, 1)})
    v, t = (x['trajectory'][k] for k in ('v', 't'))
    dt = np.diff(t)
    np.testing.assert_allclose(dt, dt[0], atol=1e-10, rtol=0)
    # First sample on the new side of each sign transition, inclusive endpoints.
    starts = np.flatnonzero(v[:-1] * v[1:] < 0) + 1
    lengths = [abs(v[a:b+1]).sum()*dt[0] for a, b in zip(starts, starts[1:])]
    threshold = x['diagnostics']['settings']['cusp']
    require(threshold == 0.6 and sum(s < threshold for s in lengths) == 2, tag)
    np.testing.assert_allclose(lengths, [6.265462, .424594, .507351, .604787], rtol=0, atol=1e-6)
    print(tag, 'distances between reversals in m', np.round(lengths, 6))

    for p in ('HuaTunnel', 'TEB'):
        (tag, x), = records(p, *args, {(1, 1)})
        d = x['diagnostics']
        local, used = d['options']['search'], d['stages']['evidence']['options']
        keys = ('maxExpanded', 'steeringSamples', 'collisionStep', 'maxSeconds')
        require([used[k] for k in keys[:3]] == [200000, 5, .005] and 0 < used['maxSeconds'] <= 99, tag)
        print(tag, 'local and effective', {k:(local[k], used[k]) for k in keys})

    received = Counter()
    for tag, x in records('HJBA', *args):
        count = x['solver'].get('completed_branches')
        if count is None:
            require(ledger[tag]['native_code']=='native_incumbent', tag)
        received[count] += 1
    print('HJBA received branches (None means unavailable)', dict(received))

    saved = Counter()
    for tag, x in records('WGRRT', *args):
        if not x['status']['success']:
            continue
        report = x['solver']['shortening']
        require(0 <= report['accepted_shortcuts'] <= report['attempts'], tag)
        require(abs(report['final_length'] - x['path']['s'][-1]) < 1e-7, tag)
        require(report['final_length'] <= report['initial_length'] + 1e-9, tag)
        if x['status']['code'] == 'native_incumbent':
            saved['deadline returns'] += 1
            if report['accepted_shortcuts']:
                saved['deadline returns with verified shortcuts'] += 1
    print('WGRRT', dict(saved))


if __name__ == '__main__':
    main()
