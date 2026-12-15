import math
import numpy as np

def footprint_collision(pose,c):
    n=len(pose);hit=np.zeros(n,dtype=bool);v=c['vehicle'];L=v['lw']+v['lf']+v['lr'];halfL=L/2;halfW=v['lb']/2;offset=(v['lw']+v['lf']-v['lr'])/2
    u=np.column_stack([np.cos(pose[:,2]),np.sin(pose[:,2])]);w=np.column_stack([-u[:,1],u[:,0]]);center=pose[:,:2]+offset*u;radius=math.hypot(halfL,halfW)
    obs=c['obstacle']['obs'];obs=[obs] if isinstance(obs,dict) else list(obs)
    for ob in obs:
        poly=np.column_stack([ob['x'],ob['y']]);poly=poly[:-1] if np.linalg.norm(poly[0]-poly[-1])<1e-10 else poly
        lo=poly.min(axis=0);hi=poly.max(axis=0);ids=np.flatnonzero((~hit)&np.all(center+radius>=lo-1e-12,axis=1)&np.all(center-radius<=hi+1e-12,axis=1))
        if not len(ids):continue
        cc=center[ids];uu=u[ids];ww=w[ids];sep=np.zeros(len(ids),bool)
        for axis,extent in [(uu,halfL),(ww,halfW)]:
            a=axis@poly.T;b=np.einsum('ij,ij->i',axis,cc);sep|=(b+extent<a.min(axis=1)-1e-12)|(b-extent>a.max(axis=1)+1e-12)
        edges=np.roll(poly,-1,axis=0)-poly
        for e in edges:
            if np.linalg.norm(e)<1e-12:continue
            axis=np.array([-e[1],e[0]])/np.linalg.norm(e);a=poly@axis;b=cc@axis;r=halfL*np.abs(uu@axis)+halfW*np.abs(ww@axis)
            sep|=(b+r<a.min()-1e-12)|(b-r>a.max()+1e-12)
        hit[ids[~sep]]=True
    return hit
