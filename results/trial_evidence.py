"""Bundle or check one ZIP per planner against a CommonParking trial ledger.

Create with NumPy and SciPy installed:
  python results/trial_evidence.py --create --native RUN/native --assessed RUN/evaluated/assessed --portable-native CLEAN --archives EVIDENCE --trials STAGE/results/trials400.json

Check or unpack with the Python standard library:
  python results/trial_evidence.py --verify --archives EVIDENCE [--unpack-to EMPTY]

Both commands accept --trials LEDGER and --planner NAME. For a downloaded
selection, keep the published portable_index.json with the requested ZIPs.
Verify the index against the repository checksums before using an external copy.
"""
import argparse
from collections import defaultdict
from hashlib import sha256
from io import BytesIO
import json
from pathlib import Path
import re
import stat
import struct
from tempfile import TemporaryDirectory
from zipfile import ZipFile, ZipInfo, ZIP_DEFLATED

ROOT = Path(__file__).resolve().parent
INDEX = 'portable_index.json'
LIMIT = 64 * 1024 * 1024
PRIVATE = re.compile(r'(?i)(?:(?<![a-z])[a-z]:[/\\]|\\\\|/(?:home|Users|mnt|tmp|var|opt|usr)/|\.codex\b)')
HEX = re.compile(r'[a-f0-9]{64}')


def require(ok, reason):
    if not ok:
        raise ValueError(reason)


def digest(data):
    return sha256(data).hexdigest()


def read_ledger(path):
    raw = path.read_bytes()
    groups = defaultdict(dict)
    for row in json.loads(raw):
        p, c, t = row['planner'], row['case_id'], row['trial']
        require(re.fullmatch(r'[A-Za-z][A-Za-z0-9_]*', p) and
                not re.fullmatch(r'(?i)con|prn|aux|nul|com\d|lpt\d', p), 'Unsafe planner name')
        require(type(c) is int and type(t) is int and 1 <= c <= 12 and 1 <= t <= 30, p)
        tag = f'{p}_{c:02d}_{t:02d}'
        require(tag not in groups[p] and row['seed'] == 261210000 + 100*c + t, tag+' identity')
        require(type(row['success']) is bool, tag+' admission')
        for field in ('source_sha256','metadata_sha256'):
            require(HEX.fullmatch(row[field]), tag+' '+field)
        for field in ('command_hash','archive_sha256','control_count'):
            require((field in row) == row['success'], tag+' '+field)
        if row['success']:
            require(HEX.fullmatch(row['command_hash']) and HEX.fullmatch(row['archive_sha256'])
                    and type(row['control_count']) is int and 0 < row['control_count'] <= LIMIT//64, tag)
        groups[p][tag] = row
    require(groups and len(groups)==len({p.casefold() for p in groups}), 'Invalid method roster')
    for p, rows in groups.items():
        n = len(rows)//12
        require(n in (1,30) and set(rows)=={f'{p}_{c:02d}_{t:02d}' for c in range(1,13)
                                           for t in range(1,n+1)}, p+' missing calls')
    return digest(raw), groups


def command_header(n):
    # NPY v1.0, little-endian float64, C order. Only this fixed layout is accepted.
    desc = ("{'descr': '<f8', 'fortran_order': False, 'shape': (%d, 8), }" % n).encode('ascii')
    return b'\x93NUMPY\x01\x00' + struct.pack('<H',118) + desc.ljust(117) + b'\n'


def commands(path, row):
    import numpy as np
    from scipy.io import loadmat
    raw = path.read_bytes()
    require(digest(raw)==row['archive_sha256'], path.name+' assessed MAT differs')
    a = loadmat(BytesIO(raw),variable_names=['control_updates'])['control_updates']
    n = row['control_count']
    require(a.shape==(n,8) and a.dtype==np.dtype('<f8') and np.isfinite(a).all(), path.name+' commands')
    payload = a.tobytes(order='C')
    require(digest(payload)==row['command_hash'], path.name+' command hash')
    return command_header(n) + payload


def mat_fields(raw, tag):
    """Fingerprint every field, including MATLAB dimensions and string values."""
    import numpy as np
    from scipy.io import loadmat
    fields, sensitive = {}, set()

    def visit(a, key):
        if hasattr(a,'_fieldnames'):
            fields[key] = 'struct'
            for name in a._fieldnames:
                item = getattr(a,name)
                if tag.startswith('TDR_OBCA_') and key==('result',0,'diagnostics',0,'options',0) and name=='qp':
                    # The options object has a MATLAB-specific MCOS representation.
                    # Distribute its public properties as data. MATLAB checks their equality.
                    if type(item).__name__=='MatlabOpaque':
                        require('optim.options.Quadprog' in repr(item), tag+' solver object')
                        sensitive.add(key+(name,))
                    else:
                        v = item.item()
                        require(v.Algorithm.size>0 and ''.join(v.Algorithm.astype('U').flat)=='interior-point-convex'
                                and v.MaxIterations.item()==500 and v.ConstraintTolerance.item()==1e-10
                                and v.OptimalityTolerance.item()==1e-10,tag+' speed QP settings')
                        visit(item,key+(name,))
                        for k in list(fields):
                            if k[:len(key)+1]==key+(name,):
                                del fields[k]
                    continue
                if name == 'working_directory':
                    if np.size(item) and not (item.dtype.kind in 'US' and ''.join(item.astype('U').flat)=='.'):
                        sensitive.add(key+(name,))
                    continue
                require(name.lower() not in {'process_id','pid','hostname','username','command_line'},
                        tag+' private process field')
                visit(item,key+(name,))
        elif isinstance(a,np.ndarray):
            if a.dtype.kind=='O':
                fields[key] = ('array',a.shape)
                for i,item in enumerate(a.flat):
                    visit(item,key+(i,))
            else:
                require(a.dtype.kind in 'biufcUS', tag+' unsupported MATLAB data')
                if a.dtype.kind in 'US':
                    text = ''.join(a.astype('U').flat)
                    if key[-1]=='message' and "'hsllib': '" in text:
                        safe = re.sub(r"('hsllib': ')[^']+(')",r"\g<1>.\g<2>",text)
                        if safe != text:
                            sensitive.add(key)
                        require(not PRIVATE.search(safe),tag+' other private text field '+str(key))
                        fields[key] = ('solver log',safe)
                        return
                    require(not PRIVATE.search(text),tag+' private text field '+str(key))
                # MATLAB can serialize unused solver-history cells in either
                # of two empty encodings when saving a cleaned structure.
                if (key[:-1]==('result',0,'diagnostics',0,'history') and
                        (a.shape,a.dtype.str) in (((1,0),'<f8'),((0,0),'|u1'))):
                    fields[key] = 'empty history cell'
                else:
                    fields[key] = (a.shape,a.dtype.str,digest(a.tobytes()))
        else:
            raise ValueError(tag+' unsupported MATLAB type at '+str(key))

    data = loadmat(BytesIO(raw),struct_as_record=False,chars_as_strings=False,mat_dtype=False)
    extra=set(data)-{'__header__','__version__','__globals__','result'}
    require(not extra or (extra=={'__function_workspace__'} and tag.startswith('TDR_OBCA_')),tag+' MATLAB variables')
    if extra:
        sensitive.add(('__function_workspace__',))
    require(not PRIVATE.search(str(data.get('__header__',b''))),tag+' private header')
    visit(data['result'],('result',))
    return fields, sensitive


def portable_mat(args, tag, row):
    name = tag+'.mat'
    raw = (args.native/name).read_bytes()
    require(digest(raw)==row['source_sha256'], name+' source hash')
    fields, private = mat_fields(raw,tag)
    if not private:
        return raw
    require(args.portable_native and (args.portable_native/name).is_file(),
            name+' requires a portable copy with working_directory removed')
    clean = (args.portable_native/name).read_bytes()
    actual, private = mat_fields(clean,tag)
    require(not private and actual==fields, name+' private data or changed payload')
    return clean


def check_meta(raw, row, tag):
    require(digest(raw)==row['metadata_sha256'],tag+' metadata hash')
    meta = json.loads(raw)
    require(all(meta[k]==row[k] for k in ('planner','case_id','trial','seed','planner_source_sha256',
                                          'configuration_id','frozen_manifest_sha256')),tag+' metadata identity')
    if 'serialized_mat_sha256' in meta:
        require(meta['serialized_mat_sha256']==row['source_sha256'],tag+' serialized source hash')
    require(not PRIVATE.search(json.dumps(meta,ensure_ascii=False).replace('\\\\','\\')),tag+' private metadata')
    require(set(meta) <= {'planner','case_id','trial','seed','planner_source_sha256','configuration_id',
           'frozen_manifest_sha256','stage_kind','budget_ms','solver_stage_s','seed_search_s','guidance_s',
           'planning_wall_s','planner_status','has_output','serialized_mat_sha256'} and
           set(meta['planner_status']) <= {'success','code','message'}, tag+' unexpected metadata')


def create_one(args, rows, path):
    table = {}
    with ZipFile(path,'x') as out:
        for tag,row in sorted(rows.items()):
            meta = (args.native/(tag+'.json')).read_bytes()
            check_meta(meta,row,tag)
            mat = portable_mat(args,tag,row)
            data = {'.mat':mat,'.json':meta}
            if row['success']:
                data['.npy'] = commands(args.assessed/(tag+'.mat'),row)
            sha = digest(mat)
            table[tag] = {'mat_sha256':sha,'sanitized':sha!=row['source_sha256']}
            for suffix,raw in data.items():
                # No host paths, timestamps, file attributes or auxiliary logs.
                info = ZipInfo(tag+suffix)
                info.create_system = 3
                info.external_attr = (stat.S_IFREG | 0o644) << 16
                out.writestr(info,raw,compress_type=ZIP_DEFLATED,compresslevel=6)
    return table


def verify_one(path, rows, table, output=None):
    require(set(rows)==set(table), path.name+' index does not match the ledger')
    expected = {tag+s for tag,r in rows.items() for s in ('.mat','.json','.npy') if s!='.npy' or r['success']}
    with ZipFile(path) as src:
        items = src.infolist()
        require(not src.comment and len(items)==len(expected) and set(src.namelist())==expected,
                path.name+' missing, duplicate or unsafe members')
        for info in items:
            name = info.filename
            require(info.orig_filename==name and not info.extra and not info.comment and
                    stat.S_ISREG(info.external_attr>>16) and info.compress_type==ZIP_DEFLATED and
                    not info.flag_bits & 1 and 0 < info.file_size <= LIMIT, name+' unsafe member')
            raw = src.read(info)
            tag,suffix = name.split('.')
            row = rows[tag]
            if suffix=='mat':
                entry = table[tag]
                require(set(entry)=={'mat_sha256','sanitized'} and digest(raw)==entry['mat_sha256']
                        and entry['sanitized'] is (entry['mat_sha256']!=row['source_sha256']), name+' hash')
            elif suffix=='json':
                check_meta(raw,row,tag)
            else:
                n = row['control_count']
                require(len(raw)==128+64*n and raw[:128]==command_header(n)
                        and digest(raw[128:])==row['command_hash'],name+' command layout or hash')
            if output:
                target = output/('controls' if suffix=='npy' else 'native')/name
                with target.open('xb') as f:
                    f.write(raw)


def empty_directory(path):
    require(not path.is_symlink() and (not path.exists() or path.is_dir() and not any(path.iterdir())),
            'Destination must be new or empty')
    path.mkdir(parents=True,exist_ok=True)


def main(args):
    trial_sha, groups = read_ledger(args.trials)
    names = sorted(set(args.planner) if args.planner else groups)
    require(set(names)<=groups.keys(), 'Unknown planner')
    root = args.archives
    if args.create:
        require(args.native and args.assessed and not args.unpack_to,'Specify --native and --assessed for creation')
        empty_directory(root)
        with TemporaryDirectory(dir=root) as stage:
            idx = {'trials_sha256':trial_sha,'planners':{}}
            for p in names:
                path = Path(stage)/(p+'.zip')
                table = create_one(args,groups[p],path)
                verify_one(path,groups[p],table)
                idx['planners'][p] = table
            (Path(stage)/INDEX).write_bytes((json.dumps(idx,sort_keys=True,indent=2)+'\n').encode())
            for p in names:
                (Path(stage)/(p+'.zip')).rename(root/(p+'.zip'))
            (Path(stage)/INDEX).rename(root/INDEX)
    else:
        idx = json.loads((root/INDEX).read_bytes())
        require(idx['trials_sha256']==trial_sha, 'Index does not match the trial ledger')
        if not args.planner:
            require(set(idx['planners'])==set(names) and
                    {p.name for p in root.glob('*.zip')}=={p+'.zip' for p in names}, 'Incomplete ZIP set')
        for p in names:
            verify_one(root/(p+'.zip'),groups[p],idx['planners'][p])
        if args.unpack_to:
            target = args.unpack_to
            empty_directory(target)
            (target/'native').mkdir()
            (target/'controls').mkdir()
            for p in names:
                verify_one(root/(p+'.zip'),groups[p],idx['planners'][p],target)
    print('Verified',len(names),'planners,',sum(len(groups[p]) for p in names),'calls,',
          sum(row['success'] for p in names for row in groups[p].values()),'command arrays,',
          sum(item['sanitized'] for p in names for item in idx['planners'][p].values()),'portable MAT copies.')


if __name__=='__main__':
    parser = argparse.ArgumentParser(description=__doc__,formatter_class=argparse.RawDescriptionHelpFormatter)
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument('--create',action='store_true')
    mode.add_argument('--verify',action='store_true')
    parser.add_argument('--trials',type=Path,default=ROOT/'trials400.json')
    parser.add_argument('--archives',type=Path,default=ROOT/'evidence')
    parser.add_argument('--native',type=Path)
    parser.add_argument('--assessed',type=Path)
    parser.add_argument('--portable-native',type=Path)
    parser.add_argument('--planner',action='append')
    parser.add_argument('--unpack-to',type=Path)
    main(parser.parse_args())
