import sys,os; sys.path.insert(0,os.path.dirname(os.path.abspath(__file__))); import numpy as np
from picks import PICKS
def lift():
    """3-D point of every pick: its ray times the depth found around it in the drawn view."""
    m=np.load(os.path.join(os.path.dirname(os.path.abspath(__file__)),"map_view.npz")); idx,X=m["idx"],m["X"]
    az,el=np.radians(-80),np.radians(12); fw=np.array([np.cos(el)*np.cos(az),np.cos(el)*np.sin(az),np.sin(el)]); rt=np.cross(fw,[0,0,1]); rt/=np.linalg.norm(rt); R=np.stack([rt,np.cross(fw,rt),fw]); F,W,H=1121,1800,1300
    P=[];note=[]
    for n,x,y,u,v in PICKS:
        plate="plate" in n; r=12 if plate else 3
        j=np.array([idx[b,a] for b in range(int(y)-r,int(y)+r+1) for a in range(int(x)-r,int(x)+r+1)]); j=np.unique(j[j>=0]); z=np.sort(X[j]@R[2]); c=np.split(z,np.flatnonzero(np.diff(z)>.15)+1)
        c=[k for k in c if len(k)>=3]; k=max(c,key=len) if plate else c[0]; d=np.median(k)
        P.append(d*np.array([(x-W/2)/F,(y-H/2)/F,1])@R); note.append((n,round(d,3),round(float(np.ptp(k)),3),[(len(q),round(float(np.median(q)),2)) for q in c]))
    return np.array(P),np.array([p[3:] for p in PICKS],float),note
if __name__=="__main__":
    for q in lift()[2]: print(*q)
