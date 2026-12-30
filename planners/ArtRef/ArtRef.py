"""Artificial-reference NMPC (Yang et al. 2026), independent local implementation.
The measured trajectory in this simulation is the open-loop submission.
The external CommonParking evaluator is not used by the planner.
"""
import os,sys,time
from pathlib import Path
for k in ('OMP_NUM_THREADS','MKL_NUM_THREADS','OPENBLAS_NUM_THREADS'):os.environ[k]='1'
import numpy as np
from scipy.io import loadmat,savemat
import casadi as ca
def ipopt_ma57():
    hsl=Path(os.environ['COMMONPARKING_HSL']).resolve(strict=True)
    folders=[str(Path(ca.__file__).parent),str(hsl.parent)]
    folders.extend(filter(None,os.environ.get('COMMONPARKING_HSL_DEPS','').split(os.pathsep)))
    os.environ['PATH']=os.pathsep.join(folders+[os.environ['PATH']])
    if os.name=='nt':
        ipopt_ma57.handles=[os.add_dll_directory(str(Path(p).resolve(strict=True))) for p in folders]
    return {'ipopt.option_file_name':'','ipopt.linear_solver':'ma57','ipopt.hsllib':str(hsl)}
N=24
STRETCH=3.55
HOLD=18
GAP=.007
# Fixed positive weights for actual-artificial and artificial-reference errors
Q=np.array([45.,45.,24.,1.,1.5])
P=np.array([30.,30.,18.,.65,1.0])
def separators(Z,vertices,local):
    # Initialization only. Choose the most separating of the SAT axes.
    p=Z[:,:2];a=Z[:,2];c=np.cos(a);s=np.sin(a)
    M=np.stack([np.stack([c,-s],1),np.stack([s,c],1)],1)
    car=p[:,None,:]+(M@local.T).transpose(0,2,1)
    out=[]
    for V in vertices:
        e=np.diff(V,axis=0,append=V[:1]);n=np.c_[-e[:,1],e[:,0]]/np.linalg.norm(e,axis=1)[:,None]
        normals=np.concatenate([np.broadcast_to(n,(len(Z),len(n),2)),M.transpose(0,2,1)],axis=1)
        normals=np.concatenate([normals,-normals],axis=1)
        lo=np.min(normals@V.T,axis=2);hi=np.max(normals@car.transpose(0,2,1),axis=2)
        ix=(np.arange(len(Z)),np.argmax(lo-hi,axis=1));u=normals[ix]
        out.extend([.96*u[:,0],.96*u[:,1],.48*(lo[ix]+hi[ix])])
    return np.column_stack(out)
def build(v,verts,local,h):
    # Stage variables: x(k+1),u(k), xA(k+1),uA(k), support lines.
    # u is parameterized by (v,phi), omega = v*tan(phi)/L.
    nd=10+3*len(verts)
    w=ca.SX.sym('w',nd,N)
    p=ca.SX.sym('p',10+5*N);R=ca.reshape(p[10:],5,N)
    J=0;g=[];lb=[];ub=[]
    def restrict(z,lower=0,upper=0):
        m=int(z.numel());g.append(z);lb.extend(np.broadcast_to(lower,(m,)));ub.extend(np.broadcast_to(upper,(m,)))
    rate=np.array([min(v['a_accel'],v['a_brake']),v['wmax']])*h
    cmdlo=[-v['v_reverse'],-v['phimax']];cmdhi=[v['v_forward'],v['phimax']]
    def twist(u):return ca.vertcat(u[0],u[0]*ca.tan(u[1])/v['lw'])
    def arc(x,u):
        b=twist(u)[1]*h/2
        # sinc expansion near zero avoids division by zero for straight motion.
        d=h*u[0]*ca.if_else(ca.fabs(b)<1e-4,1-b*b/6+b**4/120,ca.sin(b)/b)
        return x+ca.vertcat(d*ca.cos(x[2]+b),d*ca.sin(x[2]+b),2*b)
    last=p[:10]
    for j in range(N):
        z=w[:,j];x=last[:3];a=last[5:8];u=z[3:5];b=z[8:10]
        restrict(z[:3]-arc(x,u));restrict(z[5:8]-arc(a,b))
        restrict(u-last[3:5],-rate,rate);restrict(b-last[8:10],-rate,rate)
        da=ca.vertcat(x-a,twist(u)-twist(b));db=ca.vertcat(a-R[:3,j],twist(b)-twist(R[3:,j]))
        J+=ca.dot(da**2,Q)+ca.dot(db**2,P)
        # Exact positive-distance separation, eliminating polytope duals:
        # max body projection <= b, min obstacle projection >= b+GAP.
        # n has norm at most one. Each obstacle has an independent normal at every step.
        for m,V in enumerate(verts):
            n=z[10+3*m:12+3*m];off=z[12+3*m];restrict(ca.dot(n,n),-np.inf,1.)
            ct=ca.cos(z[2]);st=ca.sin(z[2])
            nlocal=ca.vertcat(n[0]*ct+n[1]*st,n[1]*ct-n[0]*st)
            restrict(off-ca.dot(n,z[:2])-local@nlocal,0,np.inf)
            restrict(V@n-off,GAP,np.inf)
        last=z
    a=np.full(nd,-np.inf);b=np.full(nd,np.inf)
    for i in (3,8):a[i:i+2]=cmdlo;b[i:i+2]=cmdhi
    opts={'print_time':False,'error_on_fail':False,'ipopt.print_level':0,'ipopt.sb':'yes','ipopt.max_iter':150,'ipopt.tol':2e-6,'ipopt.constr_viol_tol':1e-7,'ipopt.acceptable_tol':5e-6,'ipopt.bound_relax_factor':0.,'ipopt.mu_strategy':'adaptive','ipopt.warm_start_init_point':'yes','ipopt.warm_start_bound_push':1e-6,'ipopt.warm_start_mult_bound_push':1e-6,'ipopt.warm_start_slack_bound_push':1e-6}
    opts.update(ipopt_ma57())
    return ca.nlpsol('M','ipopt',{'x':ca.vec(w),'p':p,'f':J,'g':ca.vertcat(*g)},opts),np.tile(a,N),np.tile(b,N),np.array(lb),np.array(ub),nd
def main(src,dst):
    t0=time.perf_counter();d=loadmat(src,simplify_cells=True);s=d['s'];v=d['vehicle']
    polys=d['polygons']
    verts=[polys] if polys.ndim==2 and polys.dtype!=object else list(np.atleast_1d(polys))
    L=v['lw']+v['lf'];B=v['lb']/2;A=v['lr']
    local=np.array([[L,B],[L,-B],[-A,B],[-A,-B]])
    tf=s['t'][-1];h=STRETCH*tf/(399-HOLD)
    t=np.minimum(tf,np.arange(401+N)*h/STRETCH)
    R=np.column_stack([np.interp(t,s['t'],s[k]) for k in ('x','y','theta','v','phi')])
    R[:,3]/=STRETCH
    sep=separators(R[1:],verts,local)
    # Loading a Windows plugin by relative path also works under a non-ASCII home directory.
    old=Path.cwd()
    try:
        if os.name=='nt':
            os.chdir(Path(ca.__file__).parent);dll=os.add_dll_directory(os.getcwd());ca.GlobalOptions.setCasadiPath('.')
        solver,l,u,lg,ug,nd=build(v,verts,local,h)
    finally:os.chdir(old)
    nm=len(lg)//N;records=[];pred=[];stats=[];flag='';horizons=[]
    init=np.column_stack([R[1:,:3],R[:-1,3:]])
    ref=np.column_stack([init,init,sep]);warm=ref[:N].copy()
    prev=np.tile(R[0],2);duals={};ok=False
    for i in range(400):
        if time.perf_counter()-t0>float(d['max_seconds']):flag='Budget';break
        lo=l.copy();hi=u.copy()
        if i==0:
            for j in (3,8):lo[j:j+2]=0;hi[j:j+2]=0
        sol=solver(p=np.r_[prev,R[i:i+N].ravel()],lbx=lo,ubx=hi,lbg=lg,ubg=ug,x0=warm.ravel(),**duals)
        info=solver.stats();flag=info['return_status']
        if flag in ('Invalid_Option','Internal_Error','Not_Enough_Memory','Unrecoverable_Exception'):
            raise RuntimeError('IPOPT/MA57 backend error: '+flag)
        g=sol['g'].full().ravel();z=sol['x'].full().reshape(N,nd)
        err=max(0.,max(lg-g),max(g-ug),max(lo-z.ravel()),max(z.ravel()-hi))
        stats.append([float(sol['f']),info['iter_count'],err])
        if (not info['success'] or flag not in ('Solve_Succeeded','Solved_To_Acceptable_Level')
                or err>1e-6 or not np.isfinite(z).all() or not np.isfinite(g).all()
                or not np.isfinite(float(sol['f']))):break
        records.append(np.r_[prev[:3],z[0,3:5]]);pred.append(np.r_[prev[5:8],z[0,8:10]])
        horizons.append(z.copy())
        prev=z[0,:10].copy()
        warm[:-1]=z[1:];warm[-1]=ref[i+N]
        for key,width in [('lam_x',nd),('lam_g',nm)]:
            mu=sol[key].full().reshape(N,width)
            duals[key+'0']=np.r_[mu[1:].ravel(),np.zeros(width)]
    ok=len(records)==400
    actual=np.array(records)
    print(src.name,len(records),flag,'elapsed',round(time.perf_counter()-t0,2),'end',actual[-1,:4]-R[399,:4] if len(records) else 'none',flush=True)
    savemat(dst,dict(ok=ok,flag=flag,h=h,actual=actual,artificial=np.array(pred),reference=R,stats=np.array(stats),horizons=np.array(horizons),Q=Q,P=P,N=N,stretch=STRETCH,hold=HOLD,gap=GAP,linear_solver='ma57'))
if __name__=='__main__':
    main(*[Path(s).resolve() for s in (sys.argv[1:] or ['input.mat','output.mat'])])

