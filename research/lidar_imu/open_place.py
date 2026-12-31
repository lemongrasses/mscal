"""Made-up open place, 32 lines: share of a scan's thinned points on a flat cell (PlaneMap's cells) with a map of n scans. Precondition of the test only; nothing is fitted."""
import numpy as np
rng=np.random.default_rng(7)
# lo, hi of boxes standing on flat ground z=0; no walls around, the sky gives nothing
BOX=np.array([[[14,-18,0],[26,-6,7]],[[-30,9,0],[-12,16,5]],[[6,17,0],[16,24,9]],[[-22,-24,0],[-15,-13,6]],[[5,5.5,0],[7,7,1.6]],[[-7,-5,0],[-5.2,-3.4,1.8]],[[28,8,0],[34,20,8]],[[-3,-31,0],[8,-26,6]]],float)
def cast(o,d):
    with np.errstate(divide="ignore",invalid="ignore"):
        t=np.where(d[:,2]<-1e-9,-o[2]/d[:,2],1e9); who=np.zeros(len(d),int)
        for i,b in enumerate(BOX):
            a=(b[0]-o)/d; c=(b[1]-o)/d; t0=np.minimum(a,c).max(1); t1=np.maximum(a,c).min(1); h=(t0<=t1)&(t0>0)&(t0<t); t=np.where(h,t0,t); who[h]=i+1
    who[t>60]=-1; return t,who
def pose(t):  # slow: from rest
    s=lambda f,a:a*(1-np.cos(2*np.pi*f*t)); r=[s(.11,.03),s(.13,.03),s(.07,.12)]
    cx,sx,cy,sy,cz,sz=np.cos(r[0]),np.sin(r[0]),np.cos(r[1]),np.sin(r[1]),np.cos(r[2]),np.sin(r[2])
    R=np.array([[cz,-sz,0],[sz,cz,0],[0,0,1]])@np.array([[cy,0,sy],[0,1,0],[-sy,0,cy]])@np.array([[1,0,0],[0,cx,-sx],[0,sx,cx]])
    return R,np.array([s(.06,.5),s(.05,.4),1.5+s(.09,.05)])
B,N=32,512
def scan(t,noise=.01):
    el=np.radians(np.linspace(-25,25,B)); az=2*np.pi*np.arange(N)/N; E,A=np.meshgrid(el,az); d=np.stack([np.cos(E)*np.cos(A),np.cos(E)*np.sin(A),np.sin(E)],-1).reshape(-1,3)
    R,p=pose(t); r,w=cast(p,d@R.T); k=w>=0; r=r[k]+noise*rng.normal(size=k.sum()); return thin(r[:,None]*d[k]),k.mean()
def key(q,c): return np.floor(q/c).astype(np.int64)@np.array([1<<42,1<<21,1])
def thin(q,v=.1):
    _,i=np.unique(key(q,v),return_inverse=True); n=np.bincount(i); return np.stack([np.bincount(i,q[:,a])/n for a in range(3)],1)
def share(m,s):
    ok=np.zeros(len(s),bool); dead=ok.copy()
    for c in(.8,.4,.2):
        u,i=np.unique(key(m,c),return_inverse=True); n=np.bincount(i); mu=np.stack([np.bincount(i,m[:,a])/n for a in range(3)],1); d=m-mu[i]
        C=np.stack([np.bincount(i,d[:,a]*d[:,b])/n for a in range(3) for b in range(3)],1).reshape(-1,3,3); w,v=np.linalg.eigh(C); f=(w[:,0]<.035**2)&(w[:,1]>.05*w[:,2])&(w[:,1]>4*w[:,0])
        k=key(s,c); j=np.minimum(np.searchsorted(u,k),len(u)-1); has=(u[j]==k)&(n[j]>=10); todo=~ok&~dead; dead|=todo&~has; h=todo&has&f[j]; e=abs(np.einsum("ij,ij->i",s-mu[j],v[j][:,:,0])); ok|=h&(e<=.15); dead|=h&(e>.15)
    return ok
S=[scan(.05+.1*k)for k in range(40)]; print("rays that hit something %.2f, thinned points %d"%(S[0][1],len(S[0][0]))); S=[x[0] for x in S]
P=[pose(.05+.1*k)for k in range(40)]
for true in(True,False):
    for n in(1,2,3,5,10,20):
        v=[];g=[]
        for k in(n,n+3,n+8,n+15):
            at=lambda i:P[i] if true else P[k]
            m=np.vstack([S[i]@at(i)[0].T+at(i)[1] for i in range(k-n,k)]); q=S[k]@P[k][0].T+P[k][1]; o=share(m,q); v.append(o.mean()); g.append((o&(q[:,2]<.05)).mean())
        print("true poses  " if true else "all standing","map of %2d: share %.2f (%.2f-%.2f), of it ground %.2f"%(n,np.median(v),min(v),max(v),np.median(g)))
# yaw slip: how much of a scan still fits ten earlier ones at a wrong yaw
m=np.vstack([S[i]@P[i][0].T+P[i][1] for i in range(10)])
for a in(0,3,10,34,90):
    y=np.radians(a); Z=np.array([[np.cos(y),-np.sin(y),0],[np.sin(y),np.cos(y),0],[0,0,1]]); q=(S[10]@P[10][0].T)@Z.T+P[10][1]; o=share(m,q); print("yaw wrong by %2d deg: share %.2f, of it ground %.2f"%(a,o.mean(),(o&(q[:,2]<.05)).mean()))
