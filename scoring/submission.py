"""Decode the immutable submitted configurations of paths and optimizer outputs."""
from pathlib import Path
import json
import numpy as np
from scipy.interpolate import BarycentricInterpolator
from spatial import extract_timed
OPT=set(json.loads(Path(__file__).with_name('mesh_methods.json').read_text()))
def mesh(r):
    m=r['planner'];d=r['diagnostics'];n=d.get('native',{})
    if m in {'RITP','DL_IAPS_PJSO','DFTPAV_Path','Eta3','HA_CG'}:return extract_timed(r)
    if m=='KinoDeform':return d['mesh']['times'],d['mesh']['states'][:,:3]
    if m=='IndirectOCP':return n['t'],n['states'][:,:3]
    if m=='PointPotentialOCP':
        z=n['local_states'];f=n['frame'];return n['t'],np.c_[z[:,:2]@f['R']+f['origin'],z[:,2]+f['angle']]
    if m=='BOMP':
        assert d['options']['constraintNodes']==400
        return np.linspace(0,n['tf'],400),BarycentricInterpolator(n['nodes'],n['states_controls'][:,:3])(np.linspace(-1,1,400))
    q=r['trajectory'];return q['t'],np.c_[q['x'],q['y'],q['theta']]

def submitted(r):
    if r['planner'] in OPT:
        t,p=mesh(r)
        if (p.shape!=(400,3) or t.shape!=(400,) or not np.isfinite(p).all()
            or t[-1]<=0 or not np.allclose(t,np.linspace(0,t[-1],400),rtol=0,atol=1e-10)):
            raise ValueError('A 400-point uniform time mesh is required')
        return p,t
    g=r[r['kind']]
    return np.column_stack([g[k] for k in ('x','y','theta')]),np.array([])
