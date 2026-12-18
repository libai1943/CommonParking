"""Reference-only geometry for a gear-by-gear tracker. Times are local to the supplied clock."""
from dataclasses import dataclass
from bisect import bisect_right
import numpy as np

def wrap(x):
    return np.arctan2(np.sin(x), np.cos(x))

@dataclass(frozen=True)
class Leg:
    begin: float
    end: float
    sign: int

ZERO_SPEED=1e-10
NATIVE_FIELDS=('leg_signs','native_cusp_indices','native_cusp_poses')

def attach_path_schedule(reference,raw):
    """Keep the original signed edge runs, even when the scoring mesh differs."""
    if raw['kind']!='path':return reference
    path=raw['path']
    if 'gear' not in path:
        raise ValueError('A path must include its native per-edge direction vector')
    gear=np.asarray(path['gear'],float).ravel()
    poses=np.column_stack([np.ravel(path[k]) for k in ('x','y','theta')])
    if len(gear)+1!=len(poses) or not len(gear) or not np.all(abs(gear)==1):
        raise ValueError('Expected one signed gear per native path edge')
    breaks=np.r_[0,np.flatnonzero(gear[1:]!=gear[:-1])+1,len(gear)]
    if 'cusp_indices' in path and not np.array_equal(np.ravel(path['cusp_indices']),breaks+1):
        raise ValueError('Native gear changes and cusp indices disagree')
    q=reference.copy()
    q.update(leg_signs=gear[breaks[:-1]].astype(np.int8),native_cusp_indices=breaks+1,
             native_cusp_poses=poses[breaks])
    return q

def saved_reference(q,fields):
    names=['t',*fields,*[f for f in NATIVE_FIELDS if f in q]]
    if q.get('geometric_steering',False):names.append('geometric_steering')
    return {f:q[f] for f in names}

def split_legs(t,z,schedule=None):
    """Assign the native runs their zero-speed times. A dwell goes with the next run."""
    v=z[:,3]
    # A signed path declares its changes explicitly. For solver trajectories
    # without gear metadata, discard only numerical zero in the reported speed.
    epsilon=ZERO_SPEED if schedule is not None and 'leg_signs' in schedule else 1e-8
    moving=np.flatnonzero(np.abs(v)>epsilon)
    if not moving.size:raise ValueError('No signed progress in the timed reference')
    changes=np.flatnonzero(np.signbit(v[moving[:-1]])!=np.signbit(v[moving[1:]]))
    signs=np.sign(v[moving[np.r_[0,changes+1]]]).astype(int)
    boundaries=np.empty(len(signs)+1)
    boundaries[0]=t[0];boundaries[-1]=t[-1]
    if changes.size:
        l=moving[changes];r=moving[changes+1]
        # With one or more samples at rest, use the first one. When the sign
        # changes between adjacent knots, find the zero on the supplied clock.
        fraction=np.where(r==l+1,v[l]/(v[l]-v[r]),1.)
        boundaries[1:-1]=t[l]+fraction*(t[l+1]-t[l])
    if schedule is not None and any(f in schedule for f in NATIVE_FIELDS):
        if not all(f in schedule for f in NATIVE_FIELDS):raise ValueError('Incomplete native path schedule')
        native=np.ravel(schedule['leg_signs'])
        if not np.array_equal(native,signs):raise ValueError('Timed directions disagree with native path gears')
        indices=np.ravel(schedule['native_cusp_indices'])
        if len(indices)!=len(boundaries) or indices[0]!=1 or np.any(np.diff(indices)<=0):
            raise ValueError('Invalid native path breakpoints')
        target=np.atleast_2d(schedule['native_cusp_poses'])
        if target.shape!=(len(boundaries),3) or not np.isfinite(target).all():
            raise ValueError('Invalid native cusp poses')
        delta=np.column_stack([np.interp(boundaries,t,z[:,i]) for i in range(3)])-target
        if np.max(np.linalg.norm(delta[:,:2],axis=1))>.05+1e-8 or np.max(abs(wrap(delta[:,2])))>np.pi/180+1e-8:
            raise ValueError('A timed cusp differs from its submitted pose')
        signs=native
    if np.min(np.diff(boundaries))<=0:raise ValueError('Empty gear interval')
    return [Leg(float(a),float(b),int(s))for a,b,s in zip(boundaries,boundaries[1:],signs)]


def project(t,z,pose,lo,hi,yaw_weight=3.0):
    """Nearest weighted pose on the clipped polyline. Keep the earliest tie."""
    if hi <= lo+1e-12:
        return float(lo)
    l=max(0,t.searchsorted(lo,side='right')-1)
    r=min(len(t)-1,t.searchsorted(hi,side='left'))
    a=z[l:r,:3]; b=z[l+1:r+1,:3]
    dt=t[l+1:r+1]-t[l:r]
    delta=b-a
    e=pose[:3]-a
    e[:,2]=wrap(e[:,2])
    w=np.array([1.,1.,yaw_weight])
    wd=delta*w
    norm=(wd*delta).sum(axis=1)
    u=(wd*e).sum(axis=1)/np.maximum(norm,1e-28)
    u=np.clip(u,np.maximum(0.,(lo-t[l:r])/dt),np.minimum(1.,(hi-t[l:r])/dt))
    gap=e-delta*u[:,None]
    cost=(gap*gap*w).sum(axis=1)
    i=int(cost.argmin())
    return float(np.clip(t[l+i]+u[i]*dt[i],lo,hi))

def stationary_intervals(t,z):
    # Identical poses do not identify elapsed time. The native clock does.
    fixed=(np.max(np.abs(np.diff(z[:,:3],axis=0)),axis=1)<1e-10)
    fixed &= (abs(z[:-1,3])<1e-7)&(abs(z[1:,3])<1e-7)
    edges=np.flatnonzero(np.diff(np.r_[False,fixed,False]))
    return [(float(t[i]),float(t[j])) for i,j in edges.reshape(-1,2)]

def next_phase(t,z,pose,phase,leg,dt,pauses,weight,terminal=False,releases=None):
    """One bounded, nondecreasing match for progress, trigger and feedback."""
    hi=min(leg.end,phase+2*dt)
    i=bisect_right(pauses,phase+1e-10,key=lambda p:p[1])
    if i<len(pauses):
        begin,end=pauses[i]
        if begin<=phase+1e-10:
            return min(phase+dt,end,leg.end)
        hi=min(hi,begin)
    matched=project(t,z,pose,phase,hi,weight)
    if terminal or matched-phase>=.2*dt:return matched
    # A stationary match can be ambiguous during slow steering, or when
    # the chassis is already ahead of a target that would require backing
    # up. Resolve at most one tick with the same clock, inside this run.
    tick=min(hi,phase+dt)
    if tick<=matched:return matched
    j=max(0,int(np.searchsorted(t,phase))-1)
    k=min(len(t),int(np.searchsorted(t,tick))+1)
    a,b=np.array([np.interp([phase,tick],t[j:k],z[j:k,m]) for m in range(3)]).T
    slow=np.linalg.norm(a[:2]-b[:2])<=.002 and abs(a[2]-b[2])<=.001
    past=leg.sign*((pose[0]-b[0])*np.cos(b[2])+(pose[1]-b[1])*np.sin(b[2]))>=0.
    if slow or past:return tick
    # A rolling optimum can repeatedly schedule all motion after the first
    # control block. Release a fixed point by one reference tick only.
    # This never edits the chassis state or crosses a dwell or a cusp.
    if abs(pose[3])<=1.e-4 and matched-phase<=.001*dt:
        if releases is not None:releases.append((float(phase),float(tick),float(pose[3])))
        return tick
    return matched
