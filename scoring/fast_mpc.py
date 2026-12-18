"""Nonlinear shooting on 2,000 intervals with 20 blocked input pairs."""
from pathlib import Path
import ctypes as ct
import os,sys
import numpy as np
HERE=Path(__file__).resolve().parent
SRC=HERE/'segment_nmpc.c'
def library_path():
    name='segment_nmpc'+('.dll' if os.name=='nt' else '.dylib' if sys.platform=='darwin' else '.so')
    return Path(os.environ.get('COMMONPARKING_NMPC_LIB',str(HERE/name)))

class ShootingMPC:
    def __init__(self,vehicle,config):
        self.v=vehicle
        self.n=config['control_blocks'];self.h=config['control_dt_s']
        self.count=config['prediction_nodes']
        self.params=np.array([self.h,self.h,vehicle['lw'],vehicle['vmax'],vehicle['phimax'],
            vehicle['amax'],vehicle['wmax'],*config['tracking_weights'],config['input_weight'],
            config['input_difference_weight'],config['terminal_factor'],self.n+1.,0.,0.],dtype=np.float64)
        self.warm=None
        lib=ct.CDLL(str(library_path()))
        if lib.dense_steps()!=self.count or self.n!=20 or self.count!=2000 or self.h!=.1:
            raise ValueError('Rebuild the library for the 2000-interval, 20-block controller')
        self.solve=lib.solve_mpc
        arr=np.ctypeslib.ndpointer(dtype=np.float64,flags='C_CONTIGUOUS')
        self.solve.argtypes=[arr,arr,arr,arr,ct.c_int];self.solve.restype=ct.c_double
        self.unit=np.linspace(0.,1.,self.count+1)
        self.refclock=self.unit*(self.h*self.n)
    def plan(self,state,previous,gear,t,z,start,end,tail):
        """One horizon. In terminal mode optimize duration on a bounded interval.
        All variable-duration iterations use the same normalized reference.
        """
        remaining=max(0.,end-start)
        query=(start+remaining*self.unit) if tail else np.minimum(end,start+self.refclock)
        ref=np.empty((self.count+1,5),float)
        lo=max(0,int(t.searchsorted(start))-1);hi=min(len(t),int(t.searchsorted(query[-1]))+1)
        for j in range(5):ref[:,j]=np.interp(query,t[lo:hi],z[lo:hi,j])
        if np.min(gear*ref[:,3]) < -1e-8:
            raise ValueError('Reference velocity contradicts the active gear')
        ref[:,2]+=2*np.pi*round((state[2]-ref[0,2])/(2*np.pi))
        if tail:ref[-1,3]=0.
        elif remaining<2.:ref[query>=end,3]=0.
        x=np.concatenate((state,previous))
        if x.shape!=(7,) or gear not in (-1,1):raise ValueError('Invalid controller state')
        self.params[-2:]=(int(tail),gear)
        d=np.diff(ref[::100,3:5],axis=0)
        def solve(tf,warm=None):
            h=tf/self.n
            u=np.ascontiguousarray(d/h) if warm is None else warm.copy()
            self.params[:2]=h
            value=self.solve(self.params,x,ref,u,12 if tail else 6)
            if not np.isfinite(value) or not np.isfinite(u).all():raise RuntimeError('Nonfinite NMPC iterate')
            return float(value+tf if tail else value),u
        if not tail:
            guess=None
            if self.warm is not None:
                guess=self.warm.copy();guess[:-1]=guess[1:];guess[-1]=0.
            cost,self.warm=solve(2.,guess)
            return self.warm[:1].copy(),self.h,cost
        lower=max(.001,abs(state[3])/self.v['amax'])
        if lower>2.+1e-10:raise ValueError('A physical stop needs more than two seconds')
        lower=min(2.,lower)
        trials={}
        def sample(tf):
            tf=float(np.clip(tf,lower,2.))
            if tf not in trials:trials[tf]=solve(tf)
            return trials[tf][0]
        # Bracket the best coarse duration, including the native remaining time,
        # then minimize the same penalized tracking objective in that bracket.
        for tf in (*np.linspace(lower,2.,5),remaining):sample(tf)
        grid=sorted(trials)
        j=min(range(len(grid)),key=lambda i:trials[grid[i]][0])
        lo=grid[max(0,j-1)];hi=grid[min(len(grid)-1,j+1)]
        g=.5*(np.sqrt(5.)-1.)
        a=hi-g*(hi-lo);b=lo+g*(hi-lo)
        for _ in range(15):
            if hi-lo<=.001:break
            if sample(a)<=sample(b):
                hi,b=b,a;a=hi-g*(hi-lo)
            else:
                lo,a=a,b;b=lo+g*(hi-lo)
        tf=min(trials,key=lambda s:trials[s][0])
        cost,u=trials[tf]
        if abs(state[3]+tf/self.n*np.sum(u[:,0]))>1e-8:raise RuntimeError('Unfinished terminal brake')
        return u,tf/self.n,cost
