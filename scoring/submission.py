"""Decode the immutable submitted configurations of paths and optimizer outputs."""
from pathlib import Path
import json
import numpy as np
from scipy.interpolate import BarycentricInterpolator
from spatial import extract_timed

OPT = set(json.loads(Path(__file__).with_name('mesh_methods.json').read_text(encoding='utf-8-sig')))


def mesh(r):
    planner = r['planner']
    if planner in {'RITP', 'HA_CG'}:
        return extract_timed(r)
    if planner == 'IndirectOCP':
        native = r['diagnostics']['native']
        return native['t'], native['states'][:, :3]
    if planner == 'BOMP':
        diagnostics = r['diagnostics']
        native = diagnostics['native']
        if diagnostics['options']['constraintNodes'] != 400:
            raise ValueError('BOMP must submit 400 collision samples')
        # Use a private, fixed permutation for SciPy's barycentric weights.
        interp = BarycentricInterpolator(native['nodes'], native['states_controls'][:, :3], random_state=0)
        return np.linspace(0, native['tf'], 400), interp(np.linspace(-1, 1, 400))
    q = r['trajectory']
    return q['t'], np.c_[q['x'], q['y'], q['theta']]


def submitted(r):
    if r['planner'] in OPT:
        t,p=mesh(r)
        if (p.shape!=(400,3) or t.shape!=(400,) or not np.isfinite(p).all()
            or t[-1]<=0 or not np.allclose(t,np.linspace(0,t[-1],400),rtol=0,atol=1e-10)):
            raise ValueError('A 400-point uniform time mesh is required')
        return p,t
    g=r[r['kind']]
    return np.column_stack([g[k] for k in ('x','y','theta')]),np.array([])
