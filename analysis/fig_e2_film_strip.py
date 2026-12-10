from pathlib import Path
FIG = Path(__file__).resolve().parent.parent / 'figures'  # figures for the paper and the demo; run: python3 analysis/fig_e2_film_strip.py
import cv2, numpy as np
D='/home/hasaan/e2/A2/img/'
def tile(path,label,col=(40,40,40)):
    im=cv2.imread(path)[60:620,120:1000]; im=cv2.resize(im,(440,280))
    bar=np.full((34,440,3),255,np.uint8); cv2.putText(bar,label,(8,24),cv2.FONT_HERSHEY_SIMPLEX,0.6,col,1,cv2.LINE_AA)
    return np.vstack([bar,im])
gap=lambda h:np.full((h,8,3),255,np.uint8)
def row(items,title,col):
    t=[tile(p,l,col) for p,l in items]; r=t[0]
    for x in t[1:]: r=np.hstack([r,gap(r.shape[0]),x])
    head=np.full((40,r.shape[1],3),255,np.uint8); cv2.putText(head,title,(8,28),cv2.FONT_HERSHEY_SIMPLEX,0.8,col,2,cv2.LINE_AA)
    return np.vstack([head,r])
O=(48,114,244); B=(224,125,37); K=(40,40,40)
fro=row([(D+'e021_t00.png','start'),(D+'e021_t03.png','after move 3'),(D+'e021_t06.png','after move 6'),(D+'e021_t09.png','after move 9'),(D+'e021_final.png','end: 39 cm from goal (fail)')],'Frozen V-JEPA 2-AC, turned controller (block 2, goal 0)',O)
loh=row([(D+'e022_t00.png','start'),(D+'e022_t01.png','after move 1 (wrong way)'),(D+'e022_t02.png','after move 2 (change found)'),(D+'e022_t04.png','after move 4 (stored hand)'),(D+'e022_final.png','end: 4.3 cm from goal (success)')],'V-JEPA 2-AC + LoH, same goal, same controller',B)
goal=row([('/home/hasaan/goals/A2/img/goal_0.png','the goal image the planner is given')],'Goal 0',K)
goal=np.hstack([goal,np.full((goal.shape[0],fro.shape[1]-goal.shape[1],3),255,np.uint8)])
out=np.vstack([goal,np.full((14,fro.shape[1],3),255,np.uint8),fro,np.full((14,fro.shape[1],3),255,np.uint8),loh])
cv2.imwrite(str(FIG/'e2_film_strip.jpg'),out)
