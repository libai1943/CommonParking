"""Common receding-horizon nonlinear MPC; submitted configurations are checked before tracking.

An identical obstacle-blind tracker and perfect bicycle chassis are used for
all methods. A submitted footprint in contact fails the open-loop check. Only contact-free
executions receive a duration, component costs and a total score.
"""
from pathlib import Path
import os
os.environ.setdefault('OMP_NUM_THREADS','1')
os.environ.setdefault('OPENBLAS_NUM_THREADS','1')
import json, hashlib, math, time
import numpy as np
from scene_geometry import footprint_collision
from fast_mpc import ShootingMPC
from gear_segments import split_legs, stationary_intervals, next_phase

CONFIG = dict(version='gear-tracking-v11', mpc_backend='shooting_ilqr', initial_steering_tolerance_rad=1e-6, starting_state_tolerance=1e-6, control_dt_s=.1, prediction_nodes=2000, control_blocks=20,
              rest_speed_mps=1e-8, projection_yaw_weight=3.,
              integration_dt_s=.001,
              tracking_weights=[100.,100.,50.,5.,1.], terminal_factor=10.,
              input_weight=.01, input_difference_weight=.05,
              native_xy_validity_m=.05, native_heading_validity_rad=math.pi/180,
              numeric_bound_tolerance=.001, terminal_pose_weight=10000.,
              time_weight=100., effort_weight=1., steering_weight=1.,
              switch_weight=5., tracking_weight=1e4,
              tracking_heading_length_m=2.8, incomplete_progress_multiplier=1e4)
TRACKER_SETTINGS=Path(__file__).with_name('tracker_settings.json')
if not TRACKER_SETTINGS.is_file():raise FileNotFoundError(TRACKER_SETTINGS)
if TRACKER_SETTINGS.is_file():
    overrides=json.loads(TRACKER_SETTINGS.read_text(encoding='utf-8'))['settings']
    permitted={'control_dt_s','prediction_nodes','tracking_weights','input_weight','input_difference_weight'}
    assert set(overrides)<=permitted
    CONFIG.update(overrides)
ENGINE=hashlib.sha256(json.dumps(CONFIG,sort_keys=True).encode()+Path(__file__).read_bytes()+Path(__file__).with_name('scene_geometry.py').read_bytes()+Path(__file__).with_name('gear_segments.py').read_bytes()+Path(__file__).with_name('segment_nmpc.c').read_bytes()+Path(__file__).with_name('fast_mpc.py').read_bytes()).hexdigest()
FIELDS=['x','y','theta','v','phi','a','omega']
wrap=lambda x: np.arctan2(np.sin(x),np.cos(x))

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
    dt=np.diff(t);d=np.linalg.norm(np.diff(z[:,:2],axis=0),axis=1);allowed=(v['vmax']+.001)*dt+.002
    angular=np.abs(np.diff(z[:,2]));angleallowed=(v['vmax']+.001)*math.tan(v['phimax']+.001)/v['lw']*dt+.001
    if np.any(d>allowed) or np.any(angular>angleallowed):reason.append('Disconnected adjacent native trajectory samples.')
    # Bound changes of the states themselves even when reported controls look legal.
    if (np.any(abs(np.diff(z[:,3]))>(v['amax']+.001)*dt+1e-9) or
        (not q.get('geometric_steering',False) and np.any(abs(np.diff(z[:,4]))>(v['wmax']+.001)*dt+1e-9))):
        reason.append('Speed or steering changes faster than its actuator limit.')
    length=float(np.sum(d));T=float(t[-1]);amax=v['amax'];vmax=v['vmax']
    rest_distance=amax*T*T/4 if T<=2*vmax/amax else vmax*(T-vmax/amax)
    if length>rest_distance+.05:reason.append('Open-loop duration cannot support the total distance under the fixed rest-to-rest speed/acceleration bounds.')
    if max(abs(z[0,3]),abs(z[-1,3]))>.01:reason.append('The open-loop task does not start and finish at rest.')
    # A per-knot tolerance must not accumulate into a hidden teleport when an
    # inconsistent path is oversampled. Also check displacement over windows.
    mileage=np.r_[0.,np.cumsum(d)];grid=np.unique(np.r_[np.arange(0,T,.1),T]);local=np.interp(grid,t,mileage)
    if np.any(np.diff(local)>(vmax+.001)*np.diff(grid)+.005):reason.append('A native trajectory window exceeds the fixed translational speed envelope.')
    if not np.any(abs(z[:,3])>1e-8):
        reason.append('A moving trajectory requires nonzero speed samples.')
    return not reason,' '.join(reason),e

def terminal_terms(dx,dy,yaw):
    """Metres and shortest angular difference in radians. All are terminal frame values."""
    if not (np.isfinite([dx,dy,yaw]).all()):
        raise ValueError('Invalid terminal pose')
    heading=abs(float(wrap(yaw)))
    return dict(terminal_dx_m=float(dx),terminal_dy_m=float(dy),terminal_heading_error_rad=heading,
                terminal_position_penalty=CONFIG['terminal_pose_weight']*(abs(float(dx))+abs(float(dy))),
                terminal_heading_penalty=CONFIG['terminal_pose_weight']*heading)

COST_TERMS=('tf_cost','smoothness_cost','tracking_penalty','terminal_position_penalty','terminal_heading_penalty')

def chassis_step(state,u,duration,v,clock,origin,sign):
    """Only physically applied feedback commands drive the virtual vehicle."""
    nodes=max(1,int(math.ceil(duration/CONFIG['integration_dt_s']-1e-12)))
    h=duration/nodes
    local=np.arange(nodes)*h
    vs=sign*(state[3]+u[0]*np.arange(nodes+1)*h)
    if vs.min()<-1e-8 or vs.max()>v['vmax']+1e-8:raise ValueError('Chassis speed outside the active gear')
    vs=sign*np.clip(vs,0.,v['vmax'])
    va=vs[:-1];vb=vs[1:];vm=(va+vb)/2
    pa=state[4]+u[1]*local;pb=pa+u[1]*h;pm=(pa+pb)/2
    wa=va*np.tan(pa)/v['lw'];wb=vb*np.tan(pb)/v['lw'];wm=vm*np.tan(pm)/v['lw']
    dtheta=h*(wa+4*wm+wb)/6;theta=state[2]+np.r_[0.,np.cumsum(dtheta[:-1])]
    dx=h*(va*np.cos(theta)+2*vm*np.cos(theta+h*wa/2)+2*vm*np.cos(theta+h*wm/2)+vb*np.cos(theta+h*wm))/6
    dy=h*(va*np.sin(theta)+2*vm*np.sin(theta+h*wa/2)+2*vm*np.sin(theta+h*wm/2)+vb*np.sin(theta+h*wm))/6
    return np.column_stack([clock+local+h,state[0]+origin[0]+np.cumsum(dx),state[1]+origin[1]+np.cumsum(dy),theta+dtheta,vb,pb,np.full(nodes,u[0]),np.full(nodes,u[1])])

def track(q,c,commands=None):
    """Rolling NMPC followed by one variable-duration stop on each directed run."""
    t,z=reference_matrix(q);v=c['vehicle'];task=c['task']
    replay=commands is not None
    controller=None if replay else ShootingMPC(v,CONFIG)
    h=CONFIG['control_dt_s'];n=CONFIG['control_blocks'];window=h*n
    origin=np.array([task['x0'],task['y0']]);state=np.array([0.,0.,task['theta0'],0.,0.])
    zz=np.array(z[:,:5],order='F',copy=True);zz[:,:2]-=origin
    legs=split_legs(t,z,q)
    pauses=stationary_intervals(t,zz)
    previous=np.zeros(2);controls=[];clock=time.perf_counter()
    traces=[np.r_[0.,origin,state[2:],0.,0.][None,:]];matches=[np.array([0.])]
    now=0.;stops=[];tails=[];releases=[];halted=False;phase=0.;prebrakes=0;worst=0.
    if replay:
        commands=np.atleast_2d(commands)
        if commands.shape[1]!=8 or not np.isfinite(commands).all():raise ValueError('Expected eight finite command columns')
    for j,leg in enumerate(legs):
        if abs(state[3])>1e-8:raise RuntimeError('Direction change attempted while moving')
        if controller is not None:controller.warm=None
        phase=leg.begin;began=now
        while True:
            left=max(0.,leg.end-phase)
            brake=abs(state[3])/v['amax']
            if now-began>max(12.,4*(leg.end-leg.begin)+5.):halted=True
            if halted and brake<1e-10:break
            tail=not halted and left<=window+1e-10 and brake<=window+1e-10
            # 0 = full rolling horizon; 1 = locked-in final solution;
            # 2 = braking to enter the feasible time interval; 3 = watchdog.
            mode=3 if halted else 1 if tail else 2 if left<=window+1e-10 else 0
            start=phase
            blocks=n if tail else 1
            if replay:
                if len(controls)+blocks>len(commands):raise ValueError('Missing closed-loop commands')
                solution=commands[len(controls):len(controls)+blocks,1:3]
                duration=commands[len(controls),3] if tail else (min(h,brake) if halted else h)
            elif mode==3:
                solution=np.array([[-leg.sign*v['amax'],0.]])
                duration=min(h,brake)
            else:
                solution,duration,_=controller.plan(state,previous,leg.sign,t,zz,start,leg.end,tail)
            if mode==2:prebrakes+=1
            if tail:
                tf=n*duration
                if tf+1e-9<max(.001,brake) or tf>window+1e-9:raise ValueError('Infeasible terminal duration')
                tails.append([j,now,phase,left,brake,tf])
            for i in range(blocks):
                if replay:
                    row=commands[len(controls)]
                    if max(abs(row[0]-now),abs(row[3]-duration),abs(row[4]-phase),abs(row[6]-j),abs(row[7]-mode))>1e-7:
                        raise ValueError('Mismatched command clock, phase, mode or gear segment')
                u=solution[i].copy()
                if mode==2:u[0]=-leg.sign*v['amax']
                speed=leg.sign*state[3]
                ceiling=v['vmax'] if not tail else min(v['vmax'],(n-i-1)*duration*v['amax'])
                lower=max(-v['amax'],-speed/duration)
                upper=min(v['amax'],(ceiling-speed)/duration)
                if lower>upper+1e-7:raise RuntimeError('Impossible bounded stop')
                u[0]=leg.sign*min(upper,max(lower,leg.sign*u[0]))
                u[1]=max(-v['wmax'],min(v['wmax'],u[1]))
                u[1]=min((v['phimax']-state[4])/duration,max((-v['phimax']-state[4])/duration,u[1]))
                if replay and np.max(np.abs(row[1:3]-u))>1e-7:raise ValueError('Inadmissible recorded command')
                if abs(u[0])>v['amax']+1e-7 or abs(u[1])>v['wmax']+1e-7:raise RuntimeError('Command outside physical envelope')
                previous=u.copy()
                chunk=chassis_step(state,u,duration,v,now,origin,leg.sign)
                state=chunk[-1,1:6].copy();state[:2]-=origin
                worst=min(worst,float(np.min(leg.sign*chunk[:,4])))
                if tail and i==n-1:
                    if abs(state[3])>1e-8:raise RuntimeError('Incomplete braking at segment boundary')
                    state[3]=0.;chunk[-1,4]=0.
                # The committed maneuver has a proportional reference clock.
                # Project only for scoring during these blocks. Never re-plan it.
                tick=left/n if tail else duration
                p=next_phase(t,zz,state,phase,leg,tick,pauses,CONFIG['projection_yaw_weight'],terminal=tail,releases=releases)
                if p<phase-1e-9 or p>leg.end+1e-9:raise RuntimeError('Invalid progress within a gear run')
                if replay and abs(row[5]-p)>1e-7:raise ValueError('Replayed projection differs from stored progress')
                controls.append([now,float(u[0]),float(u[1]),duration,phase,p,j,mode])
                matches.append(phase+(p-phase)*np.arange(1,len(chunk)+1)/len(chunk))
                traces.append(chunk);phase=p;now+=duration
            if tail:break
        target=sample(t,zz,np.array([leg.end]))[0]
        gap=float(np.linalg.norm(state[:2]-target[:2]))
        yaw_gap=abs(float(wrap(state[2]-target[2])))
        stops.append((j,leg.sign,now,float(phase),float(state[3]),float(state[4]),gap,yaw_gap))
        if halted:break
    if replay and len(commands)!=len(controls):raise ValueError('Extra closed-loop commands')
    if not controls or abs(state[3])>1e-8 or worst<0:raise RuntimeError('Invalid terminal stop or gear direction')
    diagnostics=dict(tracker='gear-segmented dense NMPC with free terminal time',tracking_wall_s=time.perf_counter()-clock,
        segment_count=len(legs),segment_stops=stops,progress_stalled=halted,terminal_solves=tails,
        fixed_point_releases=releases,prebrake_cycles=prebrakes,schedule_source='native_path' if 'leg_signs' in q else 'signed_trajectory',direction_violation_mps=abs(worst),_progress=np.concatenate(matches))
    return np.vstack(traces),np.asarray(controls),diagnostics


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
    if not valid:return dict(valid=False,scored=False,failure_reason=reason)
    submitted=np.asarray(submitted,dtype=float)
    if submitted.ndim!=2 or submitted.shape[1]!=3 or len(submitted)<2 or not np.isfinite(submitted).all():
        raise ValueError('Expected finite submitted x, y, heading columns')
    task=c['task']
    delta=submitted[0]-np.array([task['x0'],task['y0'],task['theta0']])
    delta[2]=wrap(delta[2])
    if np.max(abs(delta))>CONFIG['starting_state_tolerance']:
        return dict(valid=False,scored=False,failure_reason='First submitted configuration differs from the task start.')
    enderr=submitted[-1]-np.array([task['xf'],task['yf'],task['thetaf']])
    enderr[2]=wrap(enderr[2])
    if max(abs(enderr[:2]))>CONFIG['native_xy_validity_m']+1e-8 or abs(enderr[2])>CONFIG['native_heading_validity_rad']+1e-8:
        return dict(valid=False,scored=False,failure_reason='Last submitted configuration does not reach the prescribed goal pose.')
    # Check for breaks in the submitted poses as well as in the timed reference.
    # The envelope matches a segment on the submitted clock or a sampled path.
    seg=np.linalg.norm(np.diff(submitted[:,:2],axis=0),axis=1)
    turn=abs(wrap(np.diff(submitted[:,2])))
    if len(seg)<2 or max(seg)>1. or max(turn)>.4:
        return dict(valid=False,scored=False,failure_reason='Disconnected or insufficiently resolved submission.')
    mismatch,turn_error=registration(q,submitted,mesh_t)
    if mismatch>CONFIG['native_xy_validity_m']+1e-8 or turn_error>CONFIG['native_heading_validity_rad']+1e-8:
        return dict(valid=False,scored=False,failure_reason='Submitted collision poses disagree with the timed reference.')
    openhit=footprint_collision(submitted,c)
    if openhit.any():
        return dict(valid=False,scored=False,failure_reason='Contact at a submitted open-loop configuration.',
                    open_hit_count=int(openhit.sum()),open_pose_count=len(openhit),open_collision_fraction=float(openhit.mean()))
    t,z=reference_matrix(q);trace,controls,diagnostics=track(q,c,commands);tt=trace[:,0];closed=trace[:,1:];progress=diagnostics.pop("_progress")
    closedhit=np.concatenate([footprint_collision(a[:,:3],c) for a in np.array_split(closed,max(1,math.ceil(len(closed)/65536)))])
    moving=np.sign(closed[np.abs(closed[:,3])>1e-10,3])
    diagnostics['executed_reversals']=int(np.sum(moving[1:]!=moving[:-1]))
    scored=not closedhit.any()
    result=dict(valid=True,scored=bool(scored),initial_steering_rad=float(z[0,4]),
                initial_speed_mps=float(z[0,3]),reference_s=float(t[-1]),final_speed_mps=float(closed[-1,3]),
                open_collision_fraction=float(openhit.mean()),closed_collision_fraction=float(closedhit.mean()),
                open_hit_count=int(openhit.sum()),open_pose_count=len(openhit),
                closed_hit_count=int(closedhit.sum()),closed_frame_count=len(closedhit),
                open_boundary_errors=errors.tolist(),engine_sha256=ENGINE,**diagnostics)
    if commands is not None:
        result.pop("tracking_wall_s",None)
    if keep_trace:result['trace']=trace;result['control_updates']=controls;result['match_times']=progress
    # Keep the simulation available for audit. Never score a prefix or the
    # rest of a run after first contact, even if it later reaches the goal.
    if not scored:
        return result
    planned=sample(t,z,progress);T=float(tt[-1]-tt[0]);h=np.diff(tt)
    # Absolute area of each correspondence strip, triangulated at a fixed
    # diagonal. Absolute triangle areas prevent opposite lobes cancelling.
    a=planned[:-1,:2];b=planned[1:,:2];d=closed[:-1,:2];e=closed[1:,:2]
    cross=lambda p,q:p[:,0]*q[:,1]-p[:,1]*q[:,0]
    area=.5*float(np.sum(np.abs(cross(b-a,e-a))+np.abs(cross(e-a,d-a))))
    distance=np.linalg.norm(closed[:,:2]-planned[:,:2],axis=1);angular=wrap(closed[:,2]-planned[:,2]);L=CONFIG['tracking_heading_length_m']
    # Distance term also detects a longitudinal lag: enclosed area alone can
    # be zero for two differently completed collinear paths.
    gap=(distance**2+(L*angular)**2);gapmean=float(np.sum(h*(gap[:-1]+gap[1:])/2)/T)
    # Progress is monotone and tied to the active gear segment throughout.
    mileage=np.r_[0.,np.cumsum(np.linalg.norm(np.diff(z[:,:2],axis=0),axis=1))]
    covered=float(np.interp(progress[-1],t,mileage))
    remaining=max(0.,1-covered/max(float(mileage[-1]),1e-12))
    completion_factor=1+CONFIG['incomplete_progress_multiplier']*remaining**2
    velocity=closed[:,3];phi=closed[:,4];acceleration=np.diff(velocity)/h;omega=np.diff(phi)/h
    eff=float(np.sum(h*acceleration**2+h*omega**2*(velocity[:-1]**2+velocity[:-1]*velocity[1:]+velocity[1:]**2)/3))
    steer=float(np.sum(h*(phi[:-1]**2+phi[:-1]*phi[1:]+phi[1:]**2)/3))
    signs=np.sign(velocity[np.abs(velocity)>=.01]);switches=int(np.sum(signs[1:]!=signs[:-1]))
    parts=dict(tf_cost=CONFIG['time_weight']*T,smoothness_cost=CONFIG['effort_weight']*eff+CONFIG['steering_weight']*steer+CONFIG['switch_weight']*switches,
               **terminal_terms(closed[-1,0]-task['xf'],closed[-1,1]-task['yf'],closed[-1,2]-task['thetaf']),
               tracking_penalty=CONFIG['tracking_weight']*(area+gapmean)*completion_factor)
    result.update(**parts,total_cost=float(sum(parts[key] for key in COST_TERMS)),
                  execution_s=T,effort_integral=eff,steering_integral=steer,gear_changes=switches,
                  tracking_absolute_area_m2=area,tracking_mean_squared_pose_gap=gapmean,
                  projected_uncompleted_fraction=remaining,tracking_completion_multiplier=completion_factor)
    return result
