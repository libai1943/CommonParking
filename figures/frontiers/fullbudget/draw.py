import numpy as np
import matplotlib as mpl
mpl.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D

# Left column follows the four geometric planners, right two the eight search planners.
labels={
 'LaumondRS':('Laumond RS','#a96900','^'),
 'LamirauxSmooth':('Lamiraux','#005594','h'),
 'CC_PRM':('CC-PRM','#00839b','X'),
 'BiRRT_HC':('HC-BiRRT*','#b4374a','<'),
 'PrAC':('PrAC','#156bb5','v'),
 'StateRoadmap':('StateRoadmap','#763da0','p'),
 'DirectMap':('DirectMap','#ce510f','s'),
 'OSEHS':('OSEHS','#495b71','s'),
 'HJBA':('HJBA','#508123','P'),
 'RRTStarConnect':('RRT*-Connect','#4f49aa','o'),
 'WGRRT':('WGRRT','#007d63','D'),
 'GuoStrategy':('GuoStrategy','#90543b','>')}
def draw(curves,out):
    mpl.rcParams.update({'font.family':'serif','font.serif':['Times New Roman','Liberation Serif','DejaVu Serif'],'font.size':8.1,'mathtext.fontset':'stix','axes.unicode_minus':False,'axes.linewidth':.61,'axes.edgecolor':'#233044','xtick.color':'#1a2636','ytick.color':'#1a2636','text.color':'#141c27','pdf.fonttype':42,'path.simplify':False})
    fig=plt.figure(figsize=(3.47,3.47),facecolor='white',dpi=180)
    ax=fig.add_axes([.138,.269,.833,.709])
    ax.set_xlim(0,100);ax.set_ylim(.072,1.043)
    ax.set_xticks(np.arange(0,101,20));ax.set_xticks(np.arange(10,100,20),minor=True)
    ax.set_yticks(np.arange(1,11)/10)
    ax.tick_params(which='major',direction='in',length=2.45,width=.5,labelsize=7.6,pad=2.5,top=True,right=True)
    ax.tick_params(which='minor',direction='in',length=1.5,width=.5,top=True,right=True)
    ax.set_axisbelow(True)
    ax.grid(which='major',color='#dce3e9',linewidth=.34)
    ax.set_xlabel('Elapsed search or refinement time (s)',labelpad=2.5,fontsize=8.25)
    ax.set_ylabel('Best cost relative to first score',labelpad=2,fontsize=8.25)
    handles=[]
    if not set(curves) <= set(labels):
        raise ValueError('Unknown planner in figure data')
    for i,(name,(label,color,m)) in enumerate(labels.items()):
        if name not in curves:
            continue
        r=np.array(curves[name],dtype=float)
        t,lo,y,hi=r[:,0],r[:,3],r[:,4],r[:,5]
        assert t[0]>=0 and t[-1]==100 and np.all(np.diff(t)>0) and np.all(np.diff(y)<1e-10)
        keep=np.isfinite(lo)&np.isfinite(hi)
        if keep.any():
            assert np.all(lo[keep]<=y[keep]+1e-12) and np.all(hi[keep]>=y[keep]-1e-12)
            ax.fill_between(t,lo,hi,step='post',edgecolor='none',lw=0,facecolor=color,alpha=.112 if name in ('WGRRT','RRTStarConnect','LamirauxSmooth') else .068,zorder=1.2)
        ax.step(t,y,where='post',color=color,lw=.82 if i not in (1,6,9,10) else .99,label=label,zorder=2.3)
        xx=np.arange([9,18,24,29,16,22,25,11,26,13,9,19][i],98.9,32.5)
        xx=xx[xx>=t[0]]
        yy=y[np.searchsorted(t,xx,side='right')-1]
        ax.plot(xx,yy,linestyle='none',marker=m,color=color,markeredgewidth=.36,markeredgecolor='white',markersize=3.45,zorder=3.2)
        handles.append(Line2D([],[],color=color,lw=1,marker=m,markeredgewidth=.3,markeredgecolor='white',markersize=3.9,label=label))
    box=ax.get_position()
    leg=fig.legend(handles=handles,loc='lower left',bbox_to_anchor=(box.x0,.012,box.width,0),
        mode='expand',ncol=3,fontsize=7.45,
        facecolor='white',framealpha=.95,edgecolor='#a2adba',fancybox=False,frameon=True,handlelength=1.45,handletextpad=.4,
        borderpad=.5,columnspacing=1.15,labelspacing=.235,borderaxespad=0.)
    leg.get_frame().set_linewidth(.61)
    ax.set_xscale('linear')
    assert all(v.get_visible() for v in ax.spines.values()) and ax.get_xscale()=='linear'
    fig.canvas.draw()
    rr=fig.canvas.get_renderer()
    bb=leg.get_window_extent(rr).transformed(fig.transFigure.inverted())
    lab=ax.xaxis.label.get_window_extent(rr).transformed(fig.transFigure.inverted())
    assert np.allclose([bb.x0,bb.x1],[box.x0,box.x1],atol=1e-8,rtol=0) and bb.y1<lab.y0
    out.mkdir(exist_ok=True,parents=True)
    fig.savefig(out/'cost-frontiers.pdf',metadata={'Title':'CommonParking | Closed-loop execution cost during search','CreationDate':None})
    fig.savefig(out/'cost-frontiers.png',dpi=340)
    plt.close(fig)
