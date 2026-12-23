"""How few pairs of pictures decide the correlation check (KI-42)? The pairs whose turning speed is furthest from the gyro's are taken
away first, at the shift the whole recording gives. Taking away what does not fit helps any recording, so a control: the gyro 1 s,
3 s and 10 s beside its true time, which must stay low. usage: e61_correlation_pairs.py <dump>..."""
import sys
from lab import *
def rates(d):
    P=d["poses"]; t=np.array([p["t"] for p in P]); R=np.array([p["R_ct"] for p in P]); g=1.6*d["frame_dt"]; i=np.flatnonzero(np.diff(t)<=g)
    w=np.array([Rot.from_matrix(R[k]@R[k+1].T).as_rotvec()/(t[k+1]-t[k]) for k in i]); return t[i],t[i+1],w
for n in sys.argv[1:]:
    d=load(n); s=solve(n,threads=4)["linear"]; a,b,w=rates(d); m=np.array(d["imu"]); T,G=m[:,0],m[:,1:4]; C=np.r_[np.zeros((1,3)),np.cumsum(.5*(G[1:]+G[:-1])*np.diff(T)[:,None],0)]
    I=lambda q: np.array([np.interp(q,T,C[:,j]) for j in range(3)]).T
    x=np.linalg.norm(w,axis=1)
    def table(sh):
        g=(I(b+sh)-I(a+sh))/(b-a)[:,None]; y=np.linalg.norm(g,axis=1); o=np.argsort(-np.abs(x-y)); return y,o,{k:round(float(np.corrcoef(np.delete(x,o[:k]),np.delete(y,o[:k]))[0,1]),3) for k in (0,1,5,10,20,50,len(x)//100,len(x)//20)}
    y,o,c=table(s["shift_s"]); print(n,len(x),"pairs; the method's peak",round(s["correlation"],4),"; without the worst k pairs:",c,"; the worst three, camera / gyro rad/s:",[(round(float(x[j]),2),round(float(y[j]),2)) for j in o[:3]])
    for e in (1,3,10): print("   control, gyro",e,"s beside:",table(s["shift_s"]+e)[2],flush=True)
