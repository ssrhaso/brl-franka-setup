from pathlib import Path
FIG = Path(__file__).resolve().parent.parent / 'figures'  # figures for the paper and the demo; run: python3 analysis/fig_overview.py
import json, numpy as np, matplotlib
matplotlib.use('Agg'); import matplotlib.pyplot as plt
from matplotlib.lines import Line2D
L=lambda p:[json.loads(l) for l in open(p)]
OR,BL,INK,MU='#f47230','#257de0','#333333','#8a8a8a'
plt.rcParams.update({'font.size':10,'axes.edgecolor':'#bbbbbb','axes.labelcolor':INK,'xtick.color':MU,'ytick.color':MU})
fig,ax=plt.subplots(1,4,figsize=(19,5),gridspec_kw={'width_ratios':[.8,1,1.25,.9]})
def clean(a):
    for s in ('top','right'): a.spines[s].set_visible(False)
# E0
a=ax[0]; a.axis('off')
a.set_title('E0  Can the frozen model sense the arm?',loc='left',color=INK,fontsize=11.5,fontweight='bold')
a.text(0,.86,'150 random moves, no planning.\nRead each move back from the\nbefore/after camera images.',color=INK,va='top',transform=a.transAxes)
for y,(v,l) in zip([.52,.34,.16],[('R² 0.665','reading vs real move (rule ≥ 0.5)'),('87.6°','change seen when the\ncontroller is turned 90°'),('PASS','sensor is usable for LoH')]):
    a.text(0,y,v,fontsize=20,color=INK,fontweight='bold',transform=a.transAxes,va='center')
    a.text(.47,y,l,fontsize=9.5,color=MU,transform=a.transAxes,va='center')
# E1
a=ax[1]; ep={(e['i'],e['attempt']):e for e in L('/home/hasaan/e1/A2/episodes.jsonl') if e['outcome']!='aborted'}
st=L('/home/hasaan/e1/A2/steps.jsonl')
for (i,at),e in ep.items():
    y=[100*s['dist_m'] for s in st if s['i']==i and s['attempt']==at]+[100*e['final_dist_m']]
    a.plot(range(len(y)),y,color=OR,lw=1.8,alpha=.85,ls='-' if e['controller']=='normal' else (0,(3,2)))
a.axhline(5,color=MU,lw=1,ls=(0,(4,3)))
a.set_title('E1  Does the frozen model break?\nnormal 10/10   turned 0/10',loc='left',color=INK,fontsize=11.5,fontweight='bold')
a.set_xlabel('move'); a.set_ylabel('distance to goal (cm)'); a.set_ylim(0,52); a.set_xlim(-.3,12.5); a.grid(axis='y',color='#eee'); clean(a)
a.legend([Line2D([],[],color=OR,lw=2),Line2D([],[],color=OR,lw=2,ls=(0,(3,2)))],['normal controller','turned 90°'],frameon=False,loc='upper left')
# E2
a=ax[2]; e2=[e for e in L('/home/hasaan/e2/A2/episodes.jsonl') if e['outcome']!='aborted']
blocks=sorted({e['block'] for e in e2}); kinds={0:'turned',1:'normal',2:'turned',3:'turned',4:'normal'}
w=.36
for b in blocks:
    for j,(arm,c) in enumerate([('frozen',OR),('loh',BL)]):
        x=[e for e in e2 if e['block']==b and e['arm']==arm]; s=sum(e['success'] for e in x)
        a.bar(b+(j-.5)*w*1.06,s,w,color=c,edgecolor='white',linewidth=2)
        a.text(b+(j-.5)*w*1.06,s+.12,f'{s}/{len(x)}',ha='center',color=INK,fontsize=9.5)
a.set_xticks(blocks,[f'block {b}\n{kinds[b]}'+(' (running)' if len([e for e in e2 if e["block"]==b])<10 else '') for b in blocks]); a.set_ylim(0,6); a.set_ylabel('goals reached (of 5)')
a.set_title(f'E2  Does LoH fix it?  ({len(e2)} of 90 episodes so far)',loc='left',color=INK,fontsize=11.5,fontweight='bold'); a.grid(axis='y',color='#eee'); a.set_axisbelow(True); clean(a)
a.legend([plt.Rectangle((0,0),1,1,color=OR),plt.Rectangle((0,0),1,1,color=BL)],['frozen V-JEPA 2-AC','V-JEPA 2-AC + LoH'],frameon=False,loc='upper left',ncol=2)
# E3
a=ax[3]; a.axis('off')
a.set_title('E3  Pick and place  (not run yet)',loc='left',color=MU,fontsize=11.5,fontweight='bold')
a.add_patch(plt.Rectangle((0,.08),1,.8,transform=a.transAxes,fill=False,ec='#cccccc',ls=(0,(4,3)),lw=1.5))
a.text(.06,.8,'Planned (design not yet fixed):',color=INK,va='top',transform=a.transAxes)
a.text(.06,.68,'• pick the blue block, place it on\n   the grey block\n• sub-goal images: above, grasp,\n   lift, place\n• turned controller\n• frozen vs LoH\n• after all 90 E2 episodes',color=MU,va='top',transform=a.transAxes,linespacing=1.5)
fig.tight_layout(); fig.savefig(FIG/'experiments_overview.png',dpi=110,bbox_inches='tight')
