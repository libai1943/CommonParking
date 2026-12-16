"""Common receding-horizon nonlinear MPC; submitted configurations are checked before tracking.

An identical obstacle-blind tracker and perfect bicycle chassis are used for
all methods. A submitted footprint in contact fails the open-loop check. Executed-frame
contact and the discrepancy between the reference and execution add cost.
"""
from pathlib import Path
import os
os.environ.setdefault('OMP_NUM_THREADS','1')
os.environ.setdefault('OPENBLAS_NUM_THREADS','1')
import json, hashlib, math, time
import numpy as np
from scene_geometry import footprint_collision

CONFIG = dict(version='execution-v5', initial_steering_tolerance_rad=1e-6, starting_state_tolerance=1e-6, control_dt_s=.1, prediction_nodes=20,
              rest_speed_mps=.01, max_hold_steps=100,
              integration_dt_s=.001,
              tracking_weights=[100.,100.,50.,5.,1.], terminal_factor=5.,
              input_weight=.01, input_difference_weight=.05,
              native_xy_validity_m=.05, native_heading_validity_rad=math.pi/180,
              numeric_bound_tolerance=.001, terminal_pose_weight=10000.,
              time_weight=100., effort_weight=1., steering_weight=1.,
              switch_weight=5., closed_collision_step=10000.,
              closed_collision_weight=1000., tracking_weight=1e4,
              tracking_heading_length_m=2.8, incomplete_progress_multiplier=1e4)
TRACKER_SETTINGS=Path(__file__).with_name('tracker_settings.json')
if not TRACKER_SETTINGS.is_file():raise FileNotFoundError(TRACKER_SETTINGS)
if TRACKER_SETTINGS.is_file():
    overrides=json.loads(TRACKER_SETTINGS.read_text(encoding='utf-8'))['settings']
    permitted={'control_dt_s','prediction_nodes','tracking_weights','input_weight','input_difference_weight'}
    assert set(overrides)<=permitted
    CONFIG.update(overrides)
ENGINE=hashlib.sha256(json.dumps(CONFIG,sort_keys=True).encode()+Path(__file__).read_bytes()+Path(__file__).with_name('scene_geometry.py').read_bytes()).hexdigest()
FIELDS=['x','y','theta','v','phi','a','omega']
wrap=lambda x: np.arctan2(np.sin(x),np.cos(x))

class NMPC:
    def __init__(self,vehicle):
        import casadi as ca
        # Windows plugin discovery can fail for non-ASCII installation paths.
        if os.name=='nt' and not ca.has_nlpsol('ipopt'):
            old_dir=Path.cwd()
            old_path=ca.GlobalOptions.getCasadiPath()
            try:
                os.chdir(Path(ca.__file__).parent)
                ca.GlobalOptions.setCasadiPath('.')
                ca.load_nlpsol('ipopt')
            finally:
                ca.GlobalOptions.setCasadiPath(old_path)
                os.chdir(old_dir)
        self.v=vehicle; n=CONFIG['prediction_nodes']; self.n=n; h=CONFIG['control_dt_s']; self.h=h
        X=ca.SX.sym('X',5,n+1); U=ca.SX.sym('U',2,n)
        P=ca.SX.sym('P',5+5*(n+1)+2)
        ref=ca.reshape(P[5:5+5*(n+1)],5,n+1); old=P[-2:]
        def rhs(x,u):return ca.vertcat(x[3]*ca.cos(x[2]),x[3]*ca.sin(x[2]),x[3]*ca.tan(x[4])/vehicle['lw'],u)
        g=[X[:,0]-P[:5]]; cost=0; weights=ca.DM(CONFIG['tracking_weights'])
        for k in range(n):
            a=rhs(X[:,k],U[:,k]);b=rhs(X[:,k]+h*a/2,U[:,k]);c=rhs(X[:,k]+h*b/2,U[:,k]);d=rhs(X[:,k]+h*c,U[:,k])
            g.append(X[:,k+1]-X[:,k]-h*(a+2*b+2*c+d)/6)
            e=X[:,k]-ref[:,k]
            cost+=ca.dot(weights*e,e)+CONFIG['input_weight']*ca.sumsqr(U[:,k])
            cost+=CONFIG['input_difference_weight']*ca.sumsqr(U[:,k]-(U[:,k-1] if k else old))
        e=X[:,-1]-ref[:,-1];cost+=CONFIG['terminal_factor']*ca.dot(weights*e,e)
        z=ca.vertcat(ca.reshape(X,-1,1),ca.reshape(U,-1,1))
        options={'print_time':False,'error_on_fail':False,'ipopt.print_level':0,'ipopt.sb':'yes','ipopt.tol':1e-7,'ipopt.acceptable_tol':1e-5,'ipopt.max_iter':60,'ipopt.warm_start_init_point':'yes'}
        self.solver=ca.nlpsol('common_nmpc','ipopt',{'x':z,'p':P,'g':ca.vertcat(*g),'f':cost},options)
        lower=np.tile([-np.inf,-np.inf,-np.inf,-vehicle['vmax'],-vehicle['phimax']],n+1)
        upper=np.tile([np.inf,np.inf,np.inf,vehicle['vmax'],vehicle['phimax']],n+1)
        self.lb=np.r_[lower,np.tile([-vehicle['amax'],-vehicle['wmax']],n)]
        self.ub=np.r_[upper,np.tile([vehicle['amax'],vehicle['wmax']],n)]
        self.ng=5*(n+1);self.warm=None

    def control(self,state,reference,previous):
        # A shifted native solution is the warm start, never a pose teleport.
        n=self.n; r=reference.copy();r[:,2]+=2*np.pi*round((state[2]-r[0,2])/(2*np.pi))
        if self.warm is None:
            xx=r.copy();xx[0]=state
            uu=np.column_stack([np.diff(r[:,3])/self.h,np.diff(r[:,4])/self.h]);uu=np.clip(uu,[-self.v['amax'],-self.v['wmax']],[self.v['amax'],self.v['wmax']])
        else:
            xx,uu=self.warm;xx=np.vstack([xx[1:],xx[-1]]);xx[0]=state;uu=np.vstack([uu[1:],uu[-1]])
        init=np.r_[xx.ravel(),uu.ravel()]
        s=self.solver(x0=init,p=np.r_[state,r.ravel(),previous],lbx=self.lb,ubx=self.ub,lbg=np.zeros(self.ng),ubg=np.zeros(self.ng))
        z=np.asarray(s['x']).ravel();xx=z[:5*(n+1)].reshape(n+1,5);uu=z[5*(n+1):].reshape(n,2)
        residual=float(np.max(np.abs(np.asarray(s['g']))));stats=self.solver.stats()
        valid=np.all(np.isfinite(z)) and residual<1e-5 and np.all(z>=self.lb-1e-6) and np.all(z<=self.ub+1e-6)
        if valid:self.warm=(xx,uu);return uu[0],bool(stats['success']),residual
        # Retain a bounded previous command only on a numerical tracker failure.
        # The complete executed trace and fallback count remain in the artifact.
        return np.clip(previous,[-self.v['amax'],-self.v['wmax']],[self.v['amax'],self.v['wmax']]),False,residual

def reference_matrix(q):
    t=np.asarray(q['t'],float).reshape(-1);z=np.column_stack([np.asarray(q[k],float).reshape(-1) for k in FIELDS]);z[:,2]=np.unwrap(z[:,2])
    if len(t)<2 or z.shape!=(len(t),7) or not np.all(np.isfinite(z)) or not np.all(np.isfinite(t)) or abs(t[0])>1e-10 or t[-1]<=0 or np.any(np.diff(t)<=0):raise ValueError('Malformed native reference.')
    return t,z

def sample(t,z,query):return np.column_stack([np.interp(query,t,z[:,j]) for j in range(z.shape[1])])

def validity(q,c):
    t,z=reference_matrix(q);v=c['vehicle'];task=c['task'];p=np.array([[task['x0'],task['y0'],task['theta0']],[task['xf'],task['yf'],task['thetaf']]])
    e=z[[0,-1],:3]-p;e[:,2]=wrap(e[:,2]);reason=[]
    if np.max(np.abs(e[:,:2]))>CONFIG['native_xy_validity_m']+1e-8:reason.append('Open-loop start/goal position is outside the 5 cm task vicinity.')
    if np.max(np.abs(e[:,2]))>CONFIG['native_heading_validity_rad']+1e-8:reason.append('Open-loop start/goal heading differs by more than one degree.')
    excess=np.max(np.abs(z[:,3:7]),axis=0)-[v['vmax'],v['phimax'],v['amax'],v['wmax']]
    if np.any(excess>CONFIG['numeric_bound_tolerance']):reason.append('Native states/controls exceed the unchanged physical bounds.')
    if np.max(np.abs(e[0]))>CONFIG['starting_state_tolerance'] or abs(z[0,3])>CONFIG['starting_state_tolerance']:
        reason.append('Open-loop departure pose or speed differs from the prescribed stationary state.')
    if abs(z[0,4])>CONFIG['initial_steering_tolerance_rad']:
        reason.append('Open-loop front wheels do not start straight.')
    # Each stored segment must allow a continuous bounded-speed connection.
    # Small transcription defects are assessed through tracking, not gated out.
    dt=np.diff(t);d=np.linalg.norm(np.diff(z[:,:2],axis=0),axis=1);allowed=(v['vmax']+.001)*dt+.002
    angular=np.abs(np.diff(z[:,2]));angleallowed=(v['vmax']+.001)*math.tan(v['phimax']+.001)/v['lw']*dt+.001
    if np.any(d>allowed) or np.any(angular>angleallowed):reason.append('Disconnected adjacent native trajectory samples.')
    # Bound changes of the states themselves even when reported controls look legal.
    if (np.any(abs(np.diff(z[:,3]))>(v['amax']+.001)*dt+1e-9) or
        np.any(abs(np.diff(z[:,4]))>(v['wmax']+.001)*dt+1e-9)):
        reason.append('Speed or steering changes faster than its actuator limit.')
    length=float(np.sum(d));T=float(t[-1]);amax=v['amax'];vmax=v['vmax']
    rest_distance=amax*T*T/4 if T<=2*vmax/amax else vmax*(T-vmax/amax)
    if length>rest_distance+.05:reason.append('Open-loop duration cannot support the total distance under the fixed rest-to-rest speed/acceleration bounds.')
    if max(abs(z[0,3]),abs(z[-1,3]))>.01:reason.append('The open-loop task does not start and finish at rest.')
    # A per-knot tolerance must not accumulate into a hidden teleport when an
    # inconsistent path is oversampled. Also check displacement over windows.
    mileage=np.r_[0.,np.cumsum(d)];grid=np.unique(np.r_[np.arange(0,T,.1),T]);local=np.interp(grid,t,mileage)
    if np.any(np.diff(local)>(vmax+.001)*np.diff(grid)+.005):reason.append('A native trajectory window exceeds the fixed translational speed envelope.')
    return not reason,' '.join(reason),e

def executed_penalties(dx,dy,yaw,hits,frames):
    """Metres and shortest angular difference in radians. All are terminal frame values."""
    if not (0<=hits<=frames and frames>0 and np.isfinite([dx,dy,yaw]).all()):
        raise ValueError('Invalid terminal pose or contact counts')
    heading=abs(float(wrap(yaw)))
    return dict(terminal_dx_m=float(dx),terminal_dy_m=float(dy),terminal_heading_error_rad=heading,
                terminal_position_penalty=CONFIG['terminal_pose_weight']*(abs(float(dx))+abs(float(dy))),
                terminal_heading_penalty=CONFIG['terminal_pose_weight']*heading,
                closed_collision_penalty=CONFIG['closed_collision_step']*int(hits>0)+CONFIG['closed_collision_weight']*(hits/frames))

COST_TERMS=('tf_cost','smoothness_cost','tracking_penalty','closed_collision_penalty','terminal_position_penalty','terminal_heading_penalty')

def track(q,c,commands=None):
    """Track the full reference and hold its final pose to operational rest.

    An archived command prefix may end at the reference horizon. The terminal
    phase starts with a fresh NMPC warm start for both new and archived runs.
    A complete command replay uses the recorded terminal controls as well.
    """
    t,z=reference_matrix(q);T=t[-1];v=c['vehicle'];task=c['task'];controller=NMPC(v) if commands is None else None;state=np.array([task['x0'],task['y0'],task['theta0'],0.,0.]);origin=state[:2].copy()
    # Translate only numerical coordinates; original task/reference stay saved.
    zz=z[:,:5].copy();zz[:,:2]-=origin;state[:2]-=origin
    timeline=np.r_[np.arange(0,T,CONFIG['control_dt_s']),T]
    nominal=len(timeline)-1
    if commands is not None and len(commands)<nominal:
        raise ValueError('Missing reference-phase commands')
    timeline=np.r_[timeline,T+CONFIG['control_dt_s']*np.arange(1,CONFIG['max_hold_steps']+1)]
    capacity=int(math.ceil(timeline[-1]/CONFIG['integration_dt_s']))+len(timeline)+2
    traces=np.empty((capacity,8));used=1;traces[0]=np.r_[0.,state[:2]+origin,state[2:],0.,0.]
    previous=np.zeros(2);failures=0;resmax=0.;controls=[];clock=time.perf_counter()
    for k in range(len(timeline)-1):
        now=timeline[k];end=timeline[k+1]
        if k>=nominal and abs(state[3])<=CONFIG['rest_speed_mps']+1e-10:
            break
        if commands is not None and k<len(commands):
            if abs(commands[k,0]-now)>1e-10:
                raise ValueError('Replay commands do not match the reference clock')
            u=commands[k,1:3].copy()
        else:
            if k==nominal:
                if controller is None:controller=NMPC(v)
                controller.warm=None
            elif commands is not None and len(commands)!=nominal:
                raise ValueError('Incomplete recorded terminal hold')
            ref=sample(t,zz,now+controller.h*np.arange(controller.n+1))
            if k>=nominal:ref[:,3]=0.
            u,solved,res=controller.control(state,ref,previous)
            failures+=not solved;resmax=max(resmax,res)
        # Rate-limited chassis response, RK4, <=1 ms; saturation prevents
        # a tracker fallback from violating the immutable actuator/state bounds.
        duration=end-now;nodes=max(1,int(math.ceil(duration/CONFIG['integration_dt_s'])));h=duration/nodes
        u=np.clip(u,[-v['amax'],-v['wmax']],[v['amax'],v['wmax']])
        u=np.minimum(u,[(v['vmax']-state[3])/duration,(v['phimax']-state[4])/duration]);u=np.maximum(u,[(-v['vmax']-state[3])/duration,(-v['phimax']-state[4])/duration])
        previous=u.copy()
        controls.append([now,float(u[0]),float(u[1])])
        local=np.arange(nodes)*h;va=state[3]+u[0]*local;vb=va+u[0]*h;vm=(va+vb)/2
        pa=state[4]+u[1]*local;pb=pa+u[1]*h;pm=(pa+pb)/2
        wa=va*np.tan(pa)/v['lw'];wb=vb*np.tan(pb)/v['lw'];wm=vm*np.tan(pm)/v['lw']
        dtheta=h*(wa+4*wm+wb)/6;theta=state[2]+np.r_[0.,np.cumsum(dtheta[:-1])]
        dx=h*(va*np.cos(theta)+2*vm*np.cos(theta+h*wa/2)+2*vm*np.cos(theta+h*wm/2)+vb*np.cos(theta+h*wm))/6
        dy=h*(va*np.sin(theta)+2*vm*np.sin(theta+h*wa/2)+2*vm*np.sin(theta+h*wm/2)+vb*np.sin(theta+h*wm))/6
        chunk=np.column_stack([now+local+h,state[0]+origin[0]+np.cumsum(dx),state[1]+origin[1]+np.cumsum(dy),theta+dtheta,vb,pb,np.full(nodes,u[0]),np.full(nodes,u[1])])
        traces[used:used+nodes]=chunk;used+=nodes;state=chunk[-1,1:6].copy();state[:2]-=origin
    if abs(state[3])>CONFIG['rest_speed_mps']+1e-10:
        raise RuntimeError('Terminal hold did not settle. Execution time is unavailable.')
    if commands is not None and len(commands) not in (nominal,len(controls)):
        raise ValueError('Extra or missing terminal commands')
    return traces[:used],np.asarray(controls),dict(tracker='receding-horizon nonlinear MPC; bounded perfect bicycle chassis',tracker_numerical_non_success_steps=int(failures),tracker_max_equality_residual=resmax,tracking_wall_s=time.perf_counter()-clock)

def registration(q,submitted,mesh_t=None):
    """Match collision samples to the actual tracked input, accounting for path retiming."""
    t,z=reference_matrix(q)
    def distance(a):
        return np.r_[0.,np.cumsum(np.linalg.norm(np.diff(a[:,:2],axis=0),axis=1))]
    if mesh_t is not None and np.size(mesh_t)>0 and abs(mesh_t[-1]-t[-1])<1e-4:
        u=np.asarray(mesh_t);v=t
    else:
        u=distance(submitted);v=distance(z)
        if min(u[-1],v[-1])<=1e-10:return math.inf,math.inf
        u=u/u[-1];v=v/v[-1]
    delta=sample(v,z[:,:3],u)-submitted
    return float(np.max(np.linalg.norm(delta[:,:2],axis=1))),float(np.max(np.abs(wrap(delta[:,2]))))

def evaluate(q,c,submitted,commands=None,keep_trace=False,mesh_t=None):
    valid,reason,errors=validity(q,c)
    if not valid:return dict(valid=False,failure_reason=reason)
    submitted=np.asarray(submitted,dtype=float)
    if submitted.ndim!=2 or submitted.shape[1]!=3 or len(submitted)<2 or not np.isfinite(submitted).all():
        raise ValueError('Expected finite submitted x, y, heading columns')
    task=c['task']
    delta=submitted[0]-np.array([task['x0'],task['y0'],task['theta0']])
    delta[2]=wrap(delta[2])
    if np.max(abs(delta))>CONFIG['starting_state_tolerance']:
        return dict(valid=False,failure_reason='First submitted configuration differs from the task start.')
    enderr=submitted[-1]-np.array([task['xf'],task['yf'],task['thetaf']])
    enderr[2]=wrap(enderr[2])
    if max(abs(enderr[:2]))>CONFIG['native_xy_validity_m']+1e-8 or abs(enderr[2])>CONFIG['native_heading_validity_rad']+1e-8:
        return dict(valid=False,failure_reason='Last submitted configuration does not reach the prescribed goal pose.')
    # Check for breaks in the submitted poses as well as in the timed reference.
    # The envelope matches a segment on the submitted clock or a sampled path.
    seg=np.linalg.norm(np.diff(submitted[:,:2],axis=0),axis=1)
    turn=abs(wrap(np.diff(submitted[:,2])))
    if len(seg)<2 or max(seg)>1. or max(turn)>.4:
        return dict(valid=False,failure_reason='Disconnected or insufficiently resolved submission.')
    mismatch,turn_error=registration(q,submitted,mesh_t)
    if mismatch>CONFIG['native_xy_validity_m']+1e-8 or turn_error>CONFIG['native_heading_validity_rad']+1e-8:
        return dict(valid=False,failure_reason='Submitted collision poses disagree with the timed reference.')
    openhit=footprint_collision(submitted,c)
    if openhit.any():
        return dict(valid=False,failure_reason='Contact at a submitted open-loop configuration.',
                    open_hit_count=int(openhit.sum()),open_pose_count=len(openhit),open_collision_fraction=float(openhit.mean()))
    t,z=reference_matrix(q);trace,controls,diagnostics=track(q,c,commands);tt=trace[:,0];closed=trace[:,1:];planned=sample(t,z,tt);T=float(tt[-1]-tt[0]);h=np.diff(tt)
    closedhit=footprint_collision(closed[:,:3],c)
    of=float(openhit.mean());cf=float(closedhit.mean())
    # Absolute area of each correspondence strip, triangulated at a fixed
    # diagonal. Absolute triangle areas prevent opposite lobes cancelling.
    a=planned[:-1,:2];b=planned[1:,:2];d=closed[:-1,:2];e=closed[1:,:2]
    cross=lambda p,q:p[:,0]*q[:,1]-p[:,1]*q[:,0]
    area=.5*float(np.sum(np.abs(cross(b-a,e-a))+np.abs(cross(e-a,d-a))))
    distance=np.linalg.norm(closed[:,:2]-planned[:,:2],axis=1);angular=wrap(closed[:,2]-planned[:,2]);L=CONFIG['tracking_heading_length_m']
    # Distance term also detects a longitudinal lag: enclosed area alone can
    # be zero for two differently completed collinear paths.
    gap=(distance**2+(L*angular)**2);gapmean=float(np.sum(h*(gap[:-1]+gap[1:])/2)/T)
    # Soft completion via projection, never a closed-loop endpoint-pass gate.
    # It prevents an early stopped execution from avoiding collision costs.
    mileage=np.r_[0.,np.cumsum(np.linalg.norm(np.diff(planned[:,:2],axis=0),axis=1))]
    projection_error=np.sum((planned[:,:2]-closed[-1,:2])**2,axis=1)+(L*wrap(planned[:,2]-closed[-1,2]))**2
    nearest=np.flatnonzero(projection_error<=projection_error.min()+1e-10)[-1]
    remaining=max(0.,1-float(mileage[nearest])/max(float(mileage[-1]),1e-12))
    completion_factor=1+CONFIG['incomplete_progress_multiplier']*remaining**2
    velocity=closed[:,3];phi=closed[:,4];acceleration=np.diff(velocity)/h;omega=np.diff(phi)/h
    eff=float(np.sum(h*acceleration**2+h*omega**2*(velocity[:-1]**2+velocity[:-1]*velocity[1:]+velocity[1:]**2)/3))
    steer=float(np.sum(h*(phi[:-1]**2+phi[:-1]*phi[1:]+phi[1:]**2)/3))
    signs=np.sign(velocity[np.abs(velocity)>=.01]);switches=int(np.sum(signs[1:]!=signs[:-1]))
    parts=dict(tf_cost=CONFIG['time_weight']*T,smoothness_cost=CONFIG['effort_weight']*eff+CONFIG['steering_weight']*steer+CONFIG['switch_weight']*switches,
               **executed_penalties(closed[-1,0]-task['xf'],closed[-1,1]-task['yf'],closed[-1,2]-task['thetaf'],int(closedhit.sum()),len(closedhit)),
               tracking_penalty=CONFIG['tracking_weight']*(area+gapmean)*completion_factor)
    result=dict(valid=True,initial_steering_rad=float(z[0,4]),initial_speed_mps=float(z[0,3]),**parts,total_cost=float(sum(parts[key] for key in COST_TERMS)),open_collision_fraction=of,closed_collision_fraction=cf,tracking_absolute_area_m2=area,tracking_mean_squared_pose_gap=gapmean,projected_uncompleted_fraction=remaining,tracking_completion_multiplier=completion_factor,open_boundary_errors=errors.tolist(),engine_sha256=ENGINE,**diagnostics)
    result.update(execution_s=T,terminal_hold_s=round(T-float(t[-1]),10),
                  final_speed_mps=float(velocity[-1]),
                  open_hit_count=int(openhit.sum()),open_pose_count=len(openhit),
                  closed_hit_count=int(closedhit.sum()),closed_frame_count=len(closedhit),
                  effort_integral=eff,steering_integral=steer,gear_changes=switches)
    if commands is not None:
        for name in diagnostics:result.pop(name,None)
    if keep_trace:result['trace']=trace;result['control_updates']=controls
    return result

