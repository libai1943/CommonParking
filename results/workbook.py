"""Build the 13-sheet workbook from a verified CommonParking publication.

After release_fresh.py, run python results/workbook.py --stage STAGING.
XlsxWriter is needed only for writing. The --verify-only path uses the
standard library and checks every formula and every published value.
"""
import argparse
import hashlib
import json
import math
from pathlib import Path
from xml.etree import ElementTree as ET
from zipfile import ZipFile

if __package__:
    from .render_workbook import formulas, render, trial_start
else:
    from render_workbook import formulas, render, trial_start


def read(path):
    return json.loads(path.read_bytes())


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def check(value, expected, location):
    if expected is None:
        match = value is None or value == ''
    elif isinstance(expected,str):
        match = value == expected
    else:
        match = value is not None and value!='' and math.isclose(float(value), expected, rel_tol=1e-10,abs_tol=1e-7)
    if not match:
        raise ValueError(f'{location}: {value!r} differs from {expected!r}')


def verify(path, data):
    expected_formulas=formulas(data)
    with ZipFile(path) as book:
        if book.testzip() is not None:
            raise ValueError('Damaged workbook')
        workbook=ET.fromstring(book.read('xl/workbook.xml'))
        tabs = ['Summary']+[f'Case{i:02}' for i in range(1,13)]
        if [x.get('name') for x in workbook.find('{*}sheets')] != tabs:
            raise ValueError('Unexpected worksheets')
        strings = [''.join(x.itertext()) for x in ET.fromstring(book.read('xl/sharedStrings.xml'))]
        for i,tab in enumerate(tabs):
            root=ET.fromstring(book.read(f'xl/worksheets/sheet{i+1}.xml'))
            pane = root.find('.//{*}pane')
            if pane is None or pane.get('topLeftCell')!='D9':
                raise ValueError(tab+': wrong frozen cell')
            values = {}
            actual_formulas = {}
            for cell in root.findall('.//{*}c'):
                address, typ, val = cell.get('r'),cell.get('t'),cell.findtext('{*}v')
                if typ=='e':
                    raise ValueError(f'{tab}!{address}: {val}')
                if cell.find('{*}f') is not None:
                    actual_formulas[address]=cell.findtext('{*}f')
                if typ=='s':
                    val = strings[int(val)]
                elif typ=='inlineStr':
                    val = ''.join(cell.find('{*}is').itertext())
                values[address] = val
            if actual_formulas!=expected_formulas[tab] or 'TEST ONLY' in str(values['B2']):
                raise ValueError(tab+': incomplete or altered formula region')
            check(values['B3'],tab,tab)
            def rows(start, expected):
                for n,row in enumerate(expected,start):
                    for j,v in enumerate(row):
                        address = chr(66+j)+str(n)
                        check(values.get(address),v,tab+'!'+address)
            if i==0:
                rows(9,data['summary'])
            else:
                scene = data['cases'][i-1]
                for k,v in zip(['G5','I5','M5'],scene['best'],strict=True):
                    check(values[k],v,tab+'!'+k)
                rows(9,scene['means'])
                rows(trial_start(scene),scene['detail'])


def build(stage, verify_only=False):
    stage=stage.resolve()
    manifest=read(stage/'RELEASE.json')
    for name in ('sheetdata.json','results/trials400.json','results/summary.json','result_tables.md'):
        if sha(stage/name)!=manifest['files'][name]:
            raise ValueError('Unverified workbook input '+name)
    data=read(stage/'sheetdata.json')
    roster=read(Path(__file__).resolve().parents[1]/'protocol'/'evaluated_methods.json')
    count,per_case=len(roster),sum(m['trials'] for m in roster)
    if (data['test'] or not count or len(data['summary'])!=count or len(data['cases'])!=12
            or sum(r[6] for r in data['summary'])!=12*per_case
            or any(len(c['means'])!=count or len(c['detail'])!=per_case for c in data['cases'])):
        raise ValueError('Missing rows or test data')
    target=stage/'results/CommonParking.xlsx'
    if verify_only:
        verify(target,data)
        if sha(target)!=manifest['files']['results/CommonParking.xlsx']:
            raise ValueError('Different workbook hash')
    else:
        if target.exists():
            raise FileExistsError(target)
        pending=target.with_suffix('.pending.xlsx')
        render(pending,data)
        verify(pending,data)
        pending.replace(target)
        manifest['files']['results/CommonParking.xlsx']=sha(target)
        update=stage/'RELEASE.json.tmp'
        update.write_text(json.dumps(manifest,sort_keys=True,allow_nan=False)+'\n',encoding='utf-8')
        update.replace(stage/'RELEASE.json')
    print(f'Verified 13 sheets and {12*per_case} trial rows. SHA-256 {sha(target)}')


if __name__ == '__main__':
    args=argparse.ArgumentParser(description=__doc__)
    args.add_argument('--stage',required=True,type=Path)
    args.add_argument('--verify-only',action='store_true')
    build(**vars(args.parse_args()))
