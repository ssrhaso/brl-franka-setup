from pathlib import Path
FIG = Path(__file__).resolve().parent.parent / 'figures'  # figures for the paper and the demo; run: python3 analysis/fig_e2_end_frames.py
import cv2, numpy as np, json
D='/home/hasaan/e2/A2/img/'; G='/home/hasaan/goals/A2/img/'
eps=[json.loads(l) for l in open('/home/hasaan/e2/A2/episodes.jsonl')]
att={(e['block'],e['arm'],e['k']):e for e in eps if e['outcome']!='aborted'}
def tile(p,label,col,w=420):
    im=cv2.imread(p)[30:560,150:950]; im=cv2.resize(im,(w,int(w*530/800)))
    bar=np.full((36,w,3),255,np.uint8); cv2.putText(bar,label,(6,25),cv2.FONT_HERSHEY_SIMPLEX,0.62,col,2 if col!=(60,60,60) else 1,cv2.LINE_AA)
    cv2.rectangle(im,(0,0),(w-1,im.shape[0]-1),col,3)
    return np.vstack([bar,im])
O=(48,114,244); B=(224,125,37); K=(60,60,60)
rows=[]
for k in (0,1,2):
    f=att[(2,'frozen',k)]; l=att[(2,'loh',k)]
    t=[tile(G+'home.png','start (both)',K), tile(G+f'goal_{k}.png',f'goal {k}',K),
       tile(D+f"e{f['attempt']:03d}_final.png",f"frozen: {100*f['final_dist_m']:.0f} cm off, fail",O),
       tile(D+f"e{l['attempt']:03d}_final.png",f"LoH: {100*l['final_dist_m']:.1f} cm, {l['moves']} moves",B)]
    g=np.full((t[0].shape[0],8,3),255,np.uint8)
    rows.append(np.hstack([t[0],g,t[1],g,t[2],g,t[3]]))
    rows.append(np.full((10,rows[-1].shape[1],3),255,np.uint8))
cv2.imwrite(str(FIG/'e2_end_frames.jpg'),np.vstack(rows[:-1]))
