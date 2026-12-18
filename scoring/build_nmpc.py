"""Build the portable CommonParking feedback solver using a C compiler."""
from pathlib import Path
import argparse
import os
import shutil
import subprocess
import sys
import importlib.util
from fast_mpc import SRC, library_path

def compiler(name):
    if name:
        cmd=[name]
        if Path(name).stem.lower()=='zig': cmd.append('cc')
        return cmd
    for exe in ('cc','clang','gcc','zig'):
        if shutil.which(exe): return compiler(exe)
    if importlib.util.find_spec('ziglang'):
        return [sys.executable,'-m','ziglang','cc']
    raise RuntimeError('Install clang, GCC or Zig (python -m pip install ziglang) or set --cc.')

def build(out,cc=None):
    out=Path(out).resolve()
    out.parent.mkdir(parents=True,exist_ok=True)
    flags=['-O3','-dynamiclib' if sys.platform=='darwin' else '-shared','-fno-math-errno']
    if os.name!='nt':flags.append('-fPIC')
    args=compiler(cc)+flags+[str(SRC),'-o',str(out)]
    if os.name!='nt':args+=['-lm']
    subprocess.run(args,check=True)
    print(out)

if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--cc',help='Path to clang, gcc, cc or zig')
    parser.add_argument('--output',type=Path,default=library_path())
    args=parser.parse_args()
    build(args.output,args.cc)
