from pathlib import Path
import json
W=Path(__file__).resolve().parent
R=W.parent
cases=range(1,13)
rows=json.loads((R/'results/trials400.json').read_text(encoding='utf8'))
def v(planner,i,key):
    return next(row[key] for row in rows if row['planner']==planner and row['case_id']==i and row['trial']==1)
from scipy.io import loadmat
import numpy as np
import matplotlib
matplotlib.use('Agg')
from matplotlib import pyplot as plt
from matplotlib.patches import Polygon
from matplotlib.ticker import MultipleLocator
from matplotlib.colors import to_rgba
plt.rcParams.update({'font.family':'Arial','font.size':6.2,'pdf.fonttype':42,'axes.linewidth':.37,'axes.unicode_minus':False,'axes.labelcolor':'#233443','xtick.color':'#364453','ytick.color':'#364453','axes.edgecolor':'#65717b','xtick.major.size':1.7,'ytick.major.size':1.7,'xtick.major.pad':1.8,'ytick.major.pad':1.8,'xtick.major.width':.34,'ytick.major.width':.34})
def body(p,V):
    x,y,a=p
    u,w=V['lw']+V['lf'],V['lb']/2
    pts=np.array([[-V['lr'],-w],[u,-w],[u,w],[-V['lr'],w]])
    return pts@np.array([[np.cos(a),np.sin(a)],[-np.sin(a),np.cos(a)]])+[x,y]
titles=['Open slot','Compact slot','Skewed neighbors','Angled bay','Four-car pocket','Twin pillars','End bay','Post enclosure','Pillar choice','Wall-side bay','Tandem carport','Offset doorway']
fig=plt.figure(figsize=(7.10,4.52))
w=1.575;h=1.195
for i in cases:
    c=loadmat(R/'cases'/f'Case{i:02}.mat',simplify_cells=True)['caseData']
    V=c['vehicle']
    with np.load(R/'figures/data'/f'HA_CG_{i:02}_01.npz') as data:
        path=data['path']; t,vv,tracked,x,y=data['profiles'].T
        if v('HA_CG',i,'scored'):
            assert np.isclose(t[-1],v('HA_CG',i,'execution_s'))
        else:
            assert v('HA_CG',i,'closed_hit_count') > 0
    task=c['task']
    assert np.allclose(path[[0,-1]],[[task[k] for k in ks] for ks in (('x0','y0','theta0'),('xf','yf','thetaf'))],atol=1.e-6)
    s=np.r_[0,np.cumsum(np.linalg.norm(np.diff(path[:,:2],axis=0),axis=1))]
    col=(i-1)%4;row=(i-1)//4
    ax=fig.add_axes([(.156+col*1.781)/7.10,(.148+(2-row)*1.51)/4.52,w/7.10,h/4.52])
    extent=[]
    for o in c['obstacle']['obs']:
        X=np.c_[o['x'],o['y']]
        ax.add_patch(Polygon(X,closed=True,facecolor='#626d79',edgecolor='#333d48',linewidth=.29))
        extent.append(X)
    last=-1
    for p,d in zip(path,s):
        if d-last>=.8:
            X=body(p,V)
            ax.add_patch(Polygon(X,closed=True,facecolor=to_rgba('#3575b8',.052),edgecolor=to_rgba('#3874ae',.59),linewidth=.32))
            last=d;extent.append(X)
    ax.plot(*path[:,:2].T,color='#124fba',lw=.8,zorder=3)
    for p,color in ((path[0],'#007944'),(path[-1],'#be262c')):
        X=body(p,V);extent.append(X)
        ax.add_patch(Polygon(X,closed=True,facecolor=to_rgba(color,.09),edgecolor=color,linewidth=.61,zorder=4))
        ax.annotate('',xy=p[:2]+1.85*np.array([np.cos(p[2]),np.sin(p[2])]),xytext=p[:2],arrowprops=dict(color=color,arrowstyle='-|>',shrinkA=0,shrinkB=0,lw=.86,mutation_scale=5),zorder=5)
    pts=np.vstack(extent);ptlo,phi=pts.min(0),pts.max(0);mx,my=(ptlo+phi)/2
    scale=max((phi-ptlo)/[w,h])*1.105
    if i in (1,2): mx,my,scale=.12,1.58,12.78
    assert (np.abs(pts-[mx,my])<np.array([w,h])*scale/2-.07).all(),(i,ptlo,phi)
    ax.set_xlim(mx-.5*w*scale,mx+.5*w*scale);ax.set_ylim(my-.5*h*scale,my+.5*h*scale)
    ax.xaxis.set_major_locator(MultipleLocator(5));ax.yaxis.set_major_locator(MultipleLocator(5))
    ax.set_title(f'{i:02}   {titles[i-1]}',fontsize=7.15,pad=2.6,weight='normal',color='#142638')
fig.savefig(W/'survey-fig9.pdf',metadata={'Creator':'CommonParking','Title':'The twelve terminal parking tasks'})
fig.savefig(W/'survey-fig9.png',dpi=180)
