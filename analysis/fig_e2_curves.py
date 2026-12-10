from pathlib import Path
FIG = Path(__file__).resolve().parent.parent / 'figures'  # figures for the paper and the demo; run: python3 analysis/fig_e2_curves.py
import json, numpy as np, matplotlib
matplotlib.use('Agg'); import matplotlib.pyplot as plt
from matplotlib.lines import Line2D
L=lambda p:[json.loads(l) for l in open(p)]
eps=[e for e in L('/home/hasaan/e2/A2/episodes.jsonl') if e['outcome']!='aborted']
st=L('/home/hasaan/e2/A2/steps.jsonl')
gj=json.load(open('/home/hasaan/goals/A2/goals.json')); home=np.array(gj['home'])
goals={g['k']:np.array(g.get('position', home+np.r_[g['offset'],0])) for g in gj['goals']}
C={'frozen':'#f47230','loh':'#257de0'}; INK='#333333'; MUTED='#8a8a8a'
def curve(e):
    d=[s for s in st if s['i']==e['i'] and s['attempt']==e['attempt']]
    return [100*s['dist_m'] for s in d]+[100*e['final_dist_m']], d
plt.rcParams.update({'font.size':10,'axes.edgecolor':'#bbbbbb','axes.labelcolor':INK,'xtick.color':MUTED,'ytick.color':MUTED})
fig,ax=plt.subplots(1,4,figsize=(17,4.6),gridspec_kw={'width_ratios':[1,1,1,1.05]})
names={0:'Block 0: turned 90°',1:'Block 1: normal',2:'Block 2: turned 90°'}
for b in range(3):
    a=ax[b]
    for e in eps:
        if e['block']!=b: continue
        y,_=curve(e); a.plot(range(len(y)),y,color=C[e['arm']],lw=2,alpha=.85,solid_capstyle='round')
        a.plot(len(y)-1,y[-1],'o',ms=5,color=C[e['arm']],mec='white',mew=1.5)
    a.axhline(5,color=MUTED,lw=1,ls=(0,(4,3))); a.text(12.2,5.6,'success: 5 cm',color=MUTED,ha='right',fontsize=9)
    fz=[e for e in eps if e['block']==b and e['arm']=='frozen']; lh=[e for e in eps if e['block']==b and e['arm']=='loh']
    a.set_title(f"{names[b]}\nfrozen {sum(e['success'] for e in fz)}/{len(fz)}   LoH {sum(e['success'] for e in lh)}/{len(lh)}",color=INK,loc='left',fontsize=11)
    a.set_xlim(-.3,12.5); a.set_ylim(0,50); a.set_xlabel('move'); a.grid(axis='y',color='#eeeeee'); a.set_axisbelow(True)
    for s in ('top','right'): a.spines[s].set_visible(False)
ax[0].set_ylabel('distance to goal (cm)')
# paths from above, block 2 goal 0 (or block 0)
a=ax[3]
for e in eps:
    if e['block']==2 and e['k']==0:
        _,d=curve(e); p=np.array([[s['O_T_EE'][12],s['O_T_EE'][13]] for s in d])*100
        a.plot(p[:,1],p[:,0],'-o',color=C[e['arm']],lw=2,ms=4,mec='white',mew=1)
g=goals[0]*100; a.add_patch(plt.Circle((g[1],g[0]),5,fill=False,ec=MUTED,ls=(0,(4,3))))
a.plot(g[1],g[0],'*',ms=14,color=INK); a.text(g[1]+1,g[0]-1.2,'goal',color=INK)
a.plot(home[1]*100,home[0]*100,'s',ms=7,color=INK); a.text(home[1]*100+1.2,home[0]*100,'start',color=INK)
a.text(0.02,0.02,'last move not shown\n(LoH ended 4.3 cm from goal)',transform=a.transAxes,color=MUTED,fontsize=8.5); a.set_aspect('equal'); a.set_title('Hand path from above, block 2, goal 0',color=INK,loc='left',fontsize=11)
a.set_xlabel('y (cm)'); a.set_ylabel('x (cm)'); a.grid(color='#eeeeee')
for s in ('top','right'): a.spines[s].set_visible(False)
fig.legend([Line2D([],[],color=C['frozen'],lw=2),Line2D([],[],color=C['loh'],lw=2)],['Frozen V-JEPA 2-AC','V-JEPA 2-AC + LoH'],loc='upper center',ncol=2,frameon=False,bbox_to_anchor=(.5,1.04),fontsize=11)
fig.tight_layout(); fig.savefig(FIG/'e2_curves.png',dpi=110,bbox_inches='tight')
