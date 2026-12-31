"""Research only (docs/evidence/board_bend_result.md, "The direction, checked"): is the direction in which bend.py finds a bend the right one?
The board is made in CAMERA space with OpenCV's camera (z forward, away from the lens), without bend.py: an edge "back" is farther from the lens along the
board's normal. Then the real corners, with the shape held at given ones.   usage: bend_sign.py <run folder of 12-24> <run folder of 12-11>   (OWN_CALIB set, as for bend.py)"""
import os, sys, cv2; sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from bend import *
R24, R11 = sys.argv[1:3]
def words(g): return ", ".join(f"{n}: {abs(v):.2f} {'ENDS' if v>0 else 'MIDDLE'}" for n,v in zip(("long side","short side","diag TL-BR","diag TR-BL"),g))
def prepared(where):
    r=of_run(where); r.cam=r.cam.copy(); r.cam[8]=0; X=as_measured(r.X,SIDES["checker"]); r.p=r.p+X.mean(0)-r.X.mean(0); r.X=X; return poses(r,6)
def made(r,back_short_edges,back_long_edges,seed=0,noise=.15):
    c=(r.X.max(0)+r.X.min(0))/2; h=(r.X.max(0)-r.X.min(0))/2; K=np.array([[r.cam[0],0,r.cam[2]],[0,r.cam[1],r.cam[3]],[0,0,1]]); g=np.random.default_rng(seed); U=[]; nearer=[]
    for i in range(len(r.n)):
        X=r.X[r.off[i]:r.off[i+1]]; Y=(r.R[i]@(X-r.p[i]).T).T; m=r.R[i]@(c-r.p[i]); n=np.cross(r.R[i][:,0],r.R[i][:,1]); n=n if n@m>0 else -n   # n: from the lens through the board, away from the camera
        a,b=((X-c)/np.where(h>0,h,1))[:,:2].T; Y=Y+1e-3*(back_short_edges*a*a+back_long_edges*b*b)[:,None]*n; nearer.append(n@m>0)
        U.append(cv2.projectPoints(Y,np.zeros(3),np.zeros(3),K,r.cam[4:8])[0][:,0])
    assert all(nearer); o=copy.copy(r); o.px=np.concatenate(U); o.px=o.px+g.normal(0,noise,o.px.shape); return o
for name,where in (("12-24, the 36",R24),("12-11, the 127",R11)):
    r=prepared(where); f0=r.cam[:2].mean(); front=np.sign(r.p[0,2]); print(name,"camera on the board's",("+" if front>0 else "-")+"z side")
    for what,a,b in (("flat",0,0),("short edges 1 mm BACK (middle nearer)",1,0),("short edges 1 mm FORWARD (hollow)",-1,0),("long edges 1 mm BACK",0,1),("long edges 1 mm FORWARD",0,-1)):
        F=[];G=[]
        for s in range(10): o=made(r,a,b,s); q0=fit(o); q1=fit(q0[0],Z); F.append((q0[0].cam[:2].mean()-f0,q1[0].cam[:2].mean()-f0)); G.append(gaps(q1[1],r.X,front))
        F=np.array(F); print(f"  {what:40s} table says -> {words(np.mean(G,0))} | taken flat: f {F[:,0].mean():+.1f} +- {F[:,0].std(ddof=1):.1f}; bend solved: {F[:,1].mean():+.1f}")
    s=solve(fit(made(r,1,0))[0],F4,SHAPE,size=1e9,most=80)[1]; print("  the 12-25 solve (11 numbers), short edges BACK: q6 =",s[6].round(2)," -> its sign for the stored results")
    q0=fit(r); q1=fit(q0[0],Z); m=lambda q,s: float(np.sqrt((rows(shaped(q,s),q.cam)[0]**2).mean())); print("  REAL corners: found",words(gaps(q1[1],r.X,front)),f"misfit {m(q1[0],q1[1]):.4f}; flat {m(q0[0],q0[1]):.4f}")
    for w,k in (("the found bend turned round",-1.),): z=fit(q0[0],(),q1[1]*k); print(f"  REAL corners, {w}: misfit {m(z[0],z[1]):.4f}, f {z[0].cam[:2].mean():.1f}")
    for A,B in ((1,0),(0,1),(.5,.5)): v=np.zeros(11); v[6]=-front*A; v[8]=-front*B/.879**2; z=fit(q0[0],(),v); print(f"  REAL corners, held at short edges {A} mm back, long edges {B} mm back [{words(gaps(v,r.X,front))}]: misfit {m(z[0],z[1]):.4f}, f {z[0].cam[:2].mean():.1f}")
    z=fit(q0[0],Z,-q1[1]); print("  REAL corners, solve begun at the turned shape ends at",words(gaps(z[1],r.X,front)))
