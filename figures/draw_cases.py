"""Redraw the 12 HA_CG panels from measured path and profile samples."""
from pathlib import Path
import json
import numpy as np
from scipy.io import loadmat
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.ticker import MaxNLocator
from matplotlib.patches import Polygon
from matplotlib.lines import Line2D

HERE=Path(__file__).resolve().parent
ROOT=HERE.parent
INK='#152f47'; NOTE='#455e73'; PATH='#1a58bd'; LIVE='#ba591c'
START='#087943'; GOAL='#c03939'; GREY='#606d7a'
plt.rcParams.update({'font.family':'DejaVu Sans','font.size':9,'text.color':INK,
                     'axes.labelcolor':NOTE,'xtick.color':NOTE,'ytick.color':NOTE,
                     'axes.spines.right':False,'axes.spines.top':False,
                     'axes.edgecolor':'#ccd7e0','axes.linewidth':.8,'axes.axisbelow':True})

def body(p,v):
    x,y,a=p
    u,w=v['lw']+v['lf'],v['lb']/2
    pts=np.array([[-v['lr'],-w],[u,-w],[u,w],[-v['lr'],w]])
    return pts@np.array([[np.cos(a),np.sin(a)],[-np.sin(a),np.cos(a)]])+[x,y]

def panel(i,row):
    c=loadmat(ROOT/'cases'/f'Case{i:02}.mat',simplify_cells=True)['caseData']
    vehicle=c['vehicle']
    with np.load(HERE/'data'/f'HA_CG_{i:02}_01.npz') as data:
        path=data['path']; t,v,executed,x,y=data['profiles'].T
        assert data['mesh'].shape==(400,3) and np.allclose(data['mesh_t'],np.linspace(0,data['mesh_t'][-1],400))
    assert np.isfinite(path).all() and row['success']
    if row['scored']:
        assert np.isclose(t[-1],row['execution_s'])
    else:
        assert row['closed_hit_count']>0 and 'execution_s' not in row
    s=np.r_[0,np.cumsum(np.linalg.norm(np.diff(path[:,:2],axis=0),axis=1))]
    fig=plt.figure(figsize=(10.2,3.54),facecolor='white')
    ax=fig.add_axes([.046,.134,.346,.735]);ax.set_aspect('equal',adjustable='datalim')
    ax.set_facecolor('#f8fafd')
    for o in c['obstacle']['obs']:
        ax.add_patch(Polygon(np.c_[o['x'],o['y']],closed=True,facecolor=GREY,edgecolor='#425366',linewidth=.65))
    last=-1
    for p,d in zip(path,s):
        if d-last>=.8:
            ax.add_patch(Polygon(body(p,vehicle),closed=True,facecolor='#3579c60f',
                                 edgecolor='#3773a687',linewidth=.52))
            last=d
    for p,color in ((path[0],START),(path[-1],GOAL)):
        ax.add_patch(Polygon(body(p,vehicle),closed=True,facecolor=color+'18',edgecolor=color,linewidth=1.15))
        ax.annotate('',xy=p[:2]+1.6*np.array([np.cos(p[2]),np.sin(p[2])]),xytext=p[:2],
                    arrowprops=dict(color=color,arrowstyle='-|>',shrinkA=0,shrinkB=0,lw=1.35,mutation_scale=12))
    ax.plot(*path[:,:2].T,color=PATH,lw=1.45)
    ax.margins(.067);ax.xaxis.set_major_locator(MaxNLocator(5,integer=True));ax.yaxis.set_major_locator(MaxNLocator(5,integer=True))
    ax.tick_params(length=2.5,pad=3,labelsize=8);ax.set_xlabel('x (m)',labelpad=1);ax.set_ylabel('y (m)',labelpad=1)
    fig.text(.046,.919,f'{i:02}    HA*+CG   /   Planned footprints',weight='bold',size=11.2)
    fig.add_artist(Line2D([.427,.427],[.1,.932],lw=.8,color='#dae3eb',transform=fig.transFigure))
    fig.text(.473,.919,'Signed speed',weight='bold',size=11.2)
    fig.text(.957,.919,(f'{s[-1]:.2f} m   ·   {t[-1]:.2f} s' if row['scored'] else f'{s[-1]:.2f} m   ·   Contact'),ha='right',size=10.4,color=NOTE)
    y1=fig.add_axes([.483,.214,.477,.527])
    y1.axhline(0,color='#879eaf',lw=.8)
    y1.fill_between(t,v,0,color='#e7f0fe')
    y1.plot(t,v,color=PATH,lw=1.95,label='Reference at matched progress')
    y1.plot(t,executed,color=LIVE,lw=1.18,dashes=(3,2),label='Tracked')
    y1.set_ylim(-2.78,2.78);y1.set_xlim(0,t[-1])
    y1.set_yticks([-2,-1,0,1,2])
    y1.grid(axis='y',color='#d9e3eb',lw=.48)
    y1.set_ylabel('Speed (m/s)',labelpad=1.6);y1.set_xlabel('Execution time (s)',labelpad=2.7)
    y1.tick_params(length=2.5,labelsize=8.5)
    y1.legend(loc='lower left',bbox_to_anchor=(-.015,1.015),borderaxespad=0,frameon=False,ncol=2,
              handlelength=2.8,handletextpad=.55,columnspacing=1.6,fontsize=9.4)
    fig.text(.96,.038,'Positive speed indicates forward travel. Negative speed indicates reverse.',ha='right',size=8.4,color=NOTE)
    fig.savefig(HERE/f'case-{i:02}.png',dpi=180,facecolor='white',metadata={'Software':'CommonParking'})
    plt.close(fig)

if __name__=='__main__':
    rows=json.loads((ROOT/'results/trials400.json').read_text(encoding='utf-8'))
    for i in range(1,13):
        panel(i,next(r for r in rows if r['case_id']==i and r['planner']=='HA_CG' and r['trial']==1))
