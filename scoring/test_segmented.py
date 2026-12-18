"""Run with python scoring/test_segmented.py from a built checkout."""
from pathlib import Path
import math, unittest
import numpy as np
from scipy.io import loadmat
from gear_segments import attach_path_schedule,split_legs,project,stationary_intervals,next_phase
from local_tracking import track,CONFIG,validity,terminal_terms,reference_matrix
ROOT=Path(__file__).resolve().parents[1]
def fixture():
    # Time-reversed straight return, overlapping the entire outbound leg.
    # Each primitive lasts 2.06 s, deliberately off the 0.1 s grid.
    duration=2.06
    s=np.linspace(0,duration,207)
    x=np.where(s<duration/2,s**2/2,(duration/2)**2-(duration-s)**2/2)
    v=np.minimum(s,duration-s)
    t=np.r_[s,duration+s[1:]]
    zero=np.zeros_like(t)
    q=dict(t=t,x=np.r_[x,x[-2::-1]],v=np.r_[v,-v[1:]],y=zero,theta=zero,phi=zero,a=zero,omega=zero)
    return q,dict(task=dict(x0=0.,y0=0.,theta0=0.,xf=0.,yf=0.,thetaf=0.),
                  vehicle=dict(lw=2.8,vmax=2.5,phimax=.7,amax=1.,wmax=.5))
class GearChecks(unittest.TestCase):
    def test_slow_direction_boundaries(self):
        # A genuine slow reverse leg cannot disappear inside a forward run.
        t=np.arange(7.);z=np.zeros((7,5))
        z[:,3]=[0,.021,0,-.008,0,.022,0]
        z[:,0]=[0,.0105,.021,.017,.013,.024,.035]
        a=dict(x=z[:,0],y=z[:,1],theta=z[:,2],gear=[1,1,-1,-1,1,1],cusp_indices=[1,3,5,7])
        q=attach_path_schedule({},dict(kind='path',path=a))
        self.assertEqual([x.sign for x in split_legs(t,z,q)],[1,-1,1])
        z[3,3]=-3e-7
        self.assertEqual([x.sign for x in split_legs(t,z,q)],[1,-1,1])
        z[3,3]=0.
        with self.assertRaises(ValueError):split_legs(t,z,q)
        a['cusp_indices']=[1,5,7]
        with self.assertRaises(ValueError):attach_path_schedule({},dict(kind='path',path=a))
    def test_single_phase_for_control_and_trigger(self):
        from unittest.mock import patch
        from fast_mpc import ShootingMPC
        q,c=fixture();events=[];original=ShootingMPC.plan
        def observed(self,state,previous,gear,t,z,start,end,tail):
            events.append((start,end,tail))
            return original(self,state,previous,gear,t,z,start,end,tail)
        with patch.object(ShootingMPC,'plan',observed):tr,u,d=track(q,c)
        start=0
        for phase,end,tail in events:
            self.assertAlmostEqual(phase,u[start,4])
            self.assertEqual(tail,end-phase<=2+1e-10)
            start+=20 if tail else 1
        self.assertEqual(start,len(u))
    def test_fixed_point_releases_one_tick_in_both_gears(self):
        from gear_segments import Leg
        for sign in (-1,1):
            t=np.array([0.,1.,3.]);z=np.zeros((3,5))
            z[:,0]=sign*t;z[:,3]=sign
            p=np.array([-.02*sign,0.,0.,0.,0.]);leg=Leg(0.,3.,sign)
            seen=[]
            self.assertAlmostEqual(next_phase(t,z,p,0.,leg,.1,[],3.,releases=seen),.1)
            self.assertEqual(len(seen),1)
            self.assertAlmostEqual(next_phase(t,z,p,0.,leg,.1,[(.05,.7)],3.),.05)
            self.assertEqual(next_phase(t,z,p,0.,leg,.1,[],3.,terminal=True),0.)
            p[3]=sign*.1
            self.assertEqual(next_phase(t,z,p,0.,leg,.1,[],3.),0.)
    def test_corner_never_uses_extension(self):
        t=np.arange(3.)
        z=np.array([[0,0,0],[1,0,0],[1,1,0]],float)
        self.assertAlmostEqual(project(t,z,np.array([1.5,.1,0]),0,2),1.1)
        self.assertAlmostEqual(project(t,z,np.array([0.,0.,0]),1.2,2),1.2)
        self.assertAlmostEqual(project(t,z,np.array([1.,2.,0]),0,1.3),1.3)
        z[:,2]=2*np.pi-.01
        self.assertAlmostEqual(project(t,z,np.array([1.,.75,-.01]),1.,2.),1.75)
    def test_pause_and_reversal(self):
        t=np.arange(7.)
        z=np.zeros((7,5));z[:,3]=[0,1,0,0,0,-1,0];z[:,0]=[0,.5,1,1,1,.5,0]
        legs=split_legs(t,z)
        self.assertEqual([(a.begin,a.end,a.sign) for a in legs],[(0,2,1),(2,6,-1)])
        self.assertEqual(stationary_intervals(t,z),[(2.,4.)])
        self.assertAlmostEqual(next_phase(t,z,z[2],2.,legs[1],.1,[(2.,4.)],3),2.1)
        z[:,3]=[0.,1.,.33,-.67,-1.,-.1,0.]
        self.assertAlmostEqual(split_legs(t,z)[0].end,2.33)
    def test_stops_limits_and_replay(self):
        q,c=fixture()
        tr,u,d=track(q,c)
        self.assertFalse(d['progress_stalled'])
        self.assertEqual(d['segment_count'],2)
        self.assertEqual(len(d['segment_stops']),2)
        self.assertTrue(all(s[4]==0 for s in d['segment_stops']))
        self.assertTrue((np.diff(d['_progress'])>=-1e-10).all())
        self.assertTrue((np.diff(tr[:,0])<=.001000001).all())
        self.assertTrue((abs(np.diff(tr[:,5]))<=.5*np.diff(tr[:,0])+1e-9).all())
        self.assertTrue((abs(u[:,1])<=1+1e-8).all() and (abs(u[:,2])<=.5+1e-8).all())
        self.assertTrue(np.any((u[:,3]>1e-9)&(u[:,3]<.09999999)))
        start=np.flatnonzero(u[:,6]==1)[0]
        self.assertTrue(np.max(u[:start,5])<=2.06+1e-8)
        self.assertTrue(np.min(u[start:,4])>=2.06-1e-8)
        self.assertAlmostEqual(u[start,0],u[start-1,0]+u[start-1,3])
        self.assertAlmostEqual(tr[-1,0],sum(u[:,3]))
        tr2,_,_=track(q,c,u)
        np.testing.assert_allclose(tr,tr2,rtol=0,atol=1e-9)
        for column,amount in ((1,9.),(3,.03),(4,.2),(5,.1),(6,1.)):
            b=u.copy();b[1,column]+=amount
            with self.assertRaises(ValueError):track(q,c,b)
    def test_hard_direction_and_one_shot_stop(self):
        from fast_mpc import ShootingMPC
        q,c=fixture()
        tr,u,d=track(q,c)
        self.assertEqual(len(d['terminal_solves']),2)
        self.assertEqual(d['direction_violation_mps'],0.)
        for j,t0,phase,left,brake,tf in d['terminal_solves']:
            leg=u[u[:,6]==j]
            self.assertLessEqual(left,2.+1e-10)
            self.assertGreaterEqual(tf,brake-1e-10)
            self.assertLessEqual(tf,2.+1e-10)
            self.assertEqual(np.count_nonzero(leg[:,7]==1),20)
            np.testing.assert_array_equal(leg[-20:,7],np.ones(20))
            self.assertAlmostEqual(leg[-20,0],t0)
            self.assertAlmostEqual(sum(leg[-20:,3]),tf)
            self.assertAlmostEqual(t0+tf,d['segment_stops'][j][2])
            mask=(tr[:,0]>leg[0,0]+1e-9)&(tr[:,0]<=t0+tf+1e-9)
            self.assertTrue(np.all(tr[mask,4]*(1 if j==0 else -1)>=0))
        ctl=ShootingMPC(c['vehicle'],CONFIG)
        self.assertEqual(len(ctl.unit),2001)
        self.assertLessEqual(max(np.diff(ctl.refclock)),.00100000001)
        t,z=reference_matrix(q)
        for gear in (-1,1):
            # A reference requesting the opposite direction cannot reverse the chassis.
            state=np.array([0.,0.,0.,gear*1.9,.45])
            if gear<0:
                with self.assertRaises(ValueError):ctl.plan(state,np.zeros(2),gear,t,z[:,:5],0.,1.9,True)
            ref=z[:,:5].copy();ref[:,3]*=gear
            controls,h,_=ctl.plan(state,np.zeros(2),gear,t,ref,0.,1.9,True)
            velocity=state[3]+np.cumsum(controls[:,0])*h
            self.assertTrue(np.all(gear*velocity>=-1e-9))
            self.assertAlmostEqual(velocity[-1],0.)
            self.assertLessEqual(max(abs(controls[:,0])),1.+1e-8)
            self.assertLessEqual(max(abs(controls[:,1])),.5+1e-8)
            self.assertLessEqual(max(abs(state[4]+np.cumsum(controls[:,1])*h)),.7+1e-8)
            self.assertTrue(1.9-1e-9<=20*h<=2.+1e-9)
        with self.assertRaises(ValueError):
            ctl.plan(np.array([0.,0.,0.,2.2,0.]),np.zeros(2),1,t,z[:,:5],0.,1.9,True)
    def test_dense_targets_between_block_boundaries(self):
        from fast_mpc import ShootingMPC
        _,c=fixture();ctl=ShootingMPC(c['vehicle'],CONFIG)
        t=np.linspace(0,2,2001);z=np.zeros((len(t),5))
        a,_,_=ctl.plan(np.zeros(5),np.zeros(2),1,t,z,0,2,False)
        z[:,0]=.08*np.sin(np.pi*t/.1)**2
        z[::100]=0.
        ctl.warm=None
        b,_,_=ctl.plan(np.zeros(5),np.zeros(2),1,t,z,0,2,False)
        # All 21 control-boundary targets are identical in both problems.
        self.assertGreater(np.linalg.norm(b-a),.001)
    def test_dense_terminal_objective_independently(self):
        from fast_mpc import ShootingMPC
        _,c=fixture();ctl=ShootingMPC(c['vehicle'],CONFIG)
        t=np.linspace(0,1.3,2001);z=np.zeros((len(t),5))
        z[:,0]=-.5*t;z[:,3]=-.5;z[-1,3]=0.;z[:,4]=.38
        x=np.array([.01,-.02,.16,-.6,.2]);prev=np.array([.1,.2])
        cmd,h,j=ctl.plan(x,prev,-1,t,z,0,1.3,True)
        a,w=np.repeat(cmd,100,axis=0).T
        dt=h/100
        v=x[3]+np.cumsum(a)*dt;phi=x[4]+np.cumsum(w)*dt
        m=v-a*dt/2;delta=dt*m*np.tan(phi-w*dt/2)/c['vehicle']['lw']
        yaw=x[2]+np.cumsum(delta)
        px=x[0]+np.cumsum(dt*m*np.cos(yaw-delta/2))
        py=x[1]+np.cumsum(dt*m*np.sin(yaw-delta/2))
        err=(z[1:]-np.column_stack([px,py,yaw,v,phi]))**2@np.array([1000.,1000.,500.,50.,10.])
        expected=err.sum()/100+10*err[-1]+.0001*np.sum(cmd**2)+.0001*np.sum(np.diff(np.vstack([prev,cmd]),axis=0)**2)+20*h
        self.assertAlmostEqual(j,expected,places=7)
        self.assertAlmostEqual(v[-1],0.,places=8)
        self.assertGreater(abs(phi[-1]),.01)
    def test_short_terminal_leg_one_solve(self):
        q,c=fixture()
        q['t']=q['t']/2;q['x']=q['x']/4;q['v']=q['v']/2
        tr,u,d=track(q,c)
        self.assertEqual(len(u),40)
        self.assertTrue((u[:,7]==1).all())
        self.assertTrue(all(0<s[-1]<=2 for s in d['terminal_solves']))
        self.assertAlmostEqual(u[20,0],d['terminal_solves'][0][-1])
        self.assertAlmostEqual(tr[-1,0],sum(s[-1] for s in d['terminal_solves']))
        b=u.copy();b[3,7]=0
        with self.assertRaises(ValueError):track(q,c,b)
    def test_initial_and_free_final_steering(self):
        q,c=fixture()
        self.assertTrue(validity(q,c)[0])
        q['phi']=.1*q['t']
        self.assertTrue(validity(q,c)[0])
        q['phi']=q['phi']+.001
        self.assertFalse(validity(q,c)[0])
        q,c=fixture()
        q['v']=q['v']*0.
        self.assertFalse(validity(q,c)[0])
    def test_no_terminal_deadband(self):
        p=terminal_terms(.001,-.002,2*math.pi-.001)
        self.assertAlmostEqual(p['terminal_position_penalty'],30)
        self.assertAlmostEqual(p['terminal_heading_penalty'],10)
    def test_one_contact_withholds_every_quality_field(self):
        from unittest.mock import patch
        from local_tracking import evaluate
        from aggregate import QUALITY_FIELDS
        q,c=fixture()
        poses=np.column_stack([q[k] for k in ('x','y','theta')])
        def check(points,case):
            contact=np.zeros(len(points),dtype=bool)
            if len(points)>len(poses):contact[-1]=True
            return contact
        with patch('local_tracking.footprint_collision',side_effect=check):
            row=evaluate(q,c,poses,mesh_t=q['t'])
        self.assertTrue(row['valid'])
        self.assertEqual(row['closed_hit_count'],1)
        self.assertFalse(row['scored'])
        self.assertFalse(QUALITY_FIELDS.intersection(row))

    def test_conditional_loss_and_coverage(self):
        from aggregate import compare,loss_percent
        def make(i,n,ok,hits,seconds,cost=None):
            r=dict(planner='X',case_id=i,trial=n,success=ok,planning_s=seconds,
                   closed_hit_count=hits,progress_stalled=False,scored=ok and not hits)
            if cost is not None:r.update(total_cost=cost,execution_s=cost/100)
            return r
        rows=[make(1,1,True,0,1,100),make(1,2,True,0,2,120),make(1,3,True,1,3),
              make(2,1,True,0,4,50),make(2,2,False,0,5),make(3,1,True,2,6)]
        (q,),refs=compare(rows)
        self.assertEqual(set(refs),{1,2})
        self.assertEqual((q['valid'],q['scored'],q['cases_with_loss']),(5,3,2))
        self.assertAlmostEqual(q['success_fraction'],5/6)
        self.assertEqual((q['mean_loss_percent'],q['mean_cost'],q['mean_planning_s']),(5,80,3.5))
        stopped=dict(rows[0],progress_stalled=True)
        self.assertEqual(compare([stopped])[0][0]['scored'],1)
        self.assertIsNone(compare(rows[-1:])[0][0]['mean_loss_percent'])
        with self.assertRaises(ValueError):loss_percent(rows[-1],1)
        with self.assertRaises(ValueError):compare([dict(rows[-1],total_cost=0)])
        with self.assertRaises(ValueError):compare([dict(rows[-1],scored=True)])
if __name__=='__main__':unittest.main()
