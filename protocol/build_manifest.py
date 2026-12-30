"""Verify the native toolchain and exact outputs on a Windows resume."""
from argparse import ArgumentParser
import ctypes
import hashlib
import importlib.metadata as md
import json
import os
from pathlib import Path
import platform
import sys

ROOT = Path(__file__).resolve().parents[1]
MODULES = {'hc_steer_mex', 'hcr_steer_mex', 'cc_steer_mex', 'guostrategy_mex',
           'gha_mex', 'directmap_mex', 'wadappr_mex',
           'bl_dijkstra_mex', 'bicchi_tangents_mex', 'hjba_hj_mex'}


def sha(path):
    with path.open('rb') as f:
        return hashlib.file_digest(f, 'sha256').hexdigest()


def capture():
    native = Path(os.environ["CP_BUILD_NATIVE"])
    matlab = Path(os.environ["CP_BUILD_MATLAB"])
    solver = Path(md.distribution('casadi').locate_file('casadi'))
    tools = {'matlab': matlab/'bin/win64/MATLAB.exe',
             'zig': Path(os.environ["CP_BUILD_ZIG"]),
             'hsl': Path(os.environ["COMMONPARKING_HSL"]),
             'ipopt': solver/'libipopt-3.dll', 'python': Path(sys.executable)}
    targets = {p.name: p for p in native.glob('*.mexw64')}
    expected = {name + '.mexw64' for name in MODULES}
    if set(targets) != expected:
        raise ValueError(f'Native module mismatch: {sorted(set(targets) ^ expected)}')
    targets['nmpc'] = native/'segment_nmpc.dll'
    controller = ctypes.CDLL(str(targets['nmpc']))
    if controller.dense_steps() != 2000 or not controller.solve_mpc:
        raise ValueError('Incompatible NMPC controller')
    keys = {'.cpp', '.c', '.h', '.hpp', '.data'}
    src = [p for d in ('planners', 'common', 'scoring') for p in (ROOT/d).rglob('*')
           if p.is_file() and (p.suffix in keys or p.name.startswith('Build'))]
    src.extend([ROOT/'BuildNativeModules.m', ROOT/'scoring/build_nmpc.py'])
    return dict(toolchain={k: sha(f) for k, f in tools.items()}, python=platform.python_version(),
                packages={name: md.version(name) for name in ('numpy', 'scipy', 'casadi')},
                binaries={k: sha(f) for k, f in targets.items()},
                sources={f.relative_to(ROOT).as_posix(): sha(f) for f in src})


if __name__ == '__main__':
    parser = ArgumentParser(description=__doc__)
    group = parser.add_mutually_exclusive_group(required=True)
    group.add_argument('--write', type=Path)
    group.add_argument('--check', type=Path)
    args = parser.parse_args()
    state = capture()
    if args.check:
        if json.loads(args.check.read_bytes()) != state:
            raise SystemExit('Native toolchain, binaries or build sources changed. Select a new run directory.')
    else:
        with args.write.open('x', encoding='utf-8') as f:
            json.dump(state, f, sort_keys=True, indent=2)
    print(f'Verified {len(MODULES)} MATLAB MEX modules and the NMPC controller.')
