"""Integrate HA*+CG controls independently of CG position and heading samples."""
from pathlib import Path
import numpy as np
import json

def replay(ref,step):
    t,x,y,theta,v,phi=ref.T
    assert np.all(np.diff(t)>0)
    assert max(abs(np.diff(phi)/np.diff(t)))<=.500001
    assert max(abs(np.diff(v)/np.diff(t)))<=1.000001
    grid=np.linspace(0,t[-1],1+int(np.ceil(t[-1]/step)))
    h=grid[1]
    mid=grid[:-1]+h/2
    speed=np.interp(grid,t,v)
    u=np.interp(mid,t,v)
    w=speed*np.tan(np.interp(grid,t,phi))/2.8
    b=u*np.tan(np.interp(mid,t,phi))/2.8
    yaw=theta[0]+np.r_[0,np.cumsum(h*(w[:-1]+4*b+w[1:])/6)]
    m=yaw[:-1]+h*(5*w[:-1]+8*b-w[1:])/24
    state=[]
    for f,coord in [(np.cos,x),(np.sin,y)]:
        rate=f(yaw)*speed
        state.append(coord[0]+np.r_[0,np.cumsum(h*(rate[:-1]+4*u*f(m)+rate[1:])/6)])
    err=np.column_stack([np.interp(t,grid,col) for col in state+[yaw]])-ref[:,1:4]
    err[:,2]=np.arctan2(np.sin(err[:,2]),np.cos(err[:,2]))
    pos=np.linalg.norm(err[:,:2],axis=1)
    assert max(pos)<.001 and max(abs(err[:,2]))<.0002,(max(pos),max(abs(err[:,2])))
    return dict(max_step_s=step,terminal_xy_error_m=err[-1,:2].tolist(),terminal_yaw_error_deg=float(np.degrees(err[-1,2])),peak_position_error_m=float(max(pos)),peak_yaw_error_deg=float(np.degrees(max(abs(err[:,2])))))
def main():
    out=[]
    for i in range(1,13):
        with np.load(Path(__file__).resolve().parents[1]/f'figures/data/HA_CG_{i:02d}_01.npz')as f:
            ref=f['reference']
            assert np.max(abs(np.column_stack([np.interp(f['mesh_t'],ref[:,0],v) for v in ref[:,1:4].T])-f['mesh']))<1e-5
        out.append(dict(case_id=i,replay=[replay(ref,h) for h in (.001,.000125)]))
    return out
if __name__=='__main__':print(json.dumps(main(),indent=2))
