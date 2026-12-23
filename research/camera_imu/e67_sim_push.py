"""A simulated six-minute recording to try "new_recording.py push" on: 30 s turning only, 30 s the same turning with a push of 20 cm forward and back in 2 s.
Named in docs/evidence/when_new_recordings_arrive.md. usage: e67_sim_push.py <name of the dump to write>, then new_recording.py push <name>"""
import sys
if len(sys.argv)!=2: sys.exit(__doc__)
NAME=sys.argv[1]; sys.argv=["x","none"]
import numpy as np, lab, e65_measures as e
from scipy.spatial.transform import Rotation as Rot
rng=np.random.default_rng(5); d=lab.load("rig1"); cam=e.Camera(d["camera"]); X=np.array(next(p["X"] for p in d["poses"] if len(p["ids"])==144)); X0=(X.max(0)+X.min(0))/2; ids=next(p["ids"] for p in d["poses"] if len(p["ids"])==144)
T=rng.uniform(.9,1.7,(3,3)); A=np.radians([5,5,13])[:,None]*rng.dirichlet([2,2,2],3); f=rng.uniform(0,6.28,(3,3)); L=30.; START=7.
def motion(t):
    q=np.einsum("ij,ijn->in",A,np.sin(2*np.pi*t/T[:,:,None]+f[:,:,None])); on=(((t-START)//L)%2==1)&(t>START); k=np.where(on,np.sin(np.pi*((t-START)%L))*np.clip(np.minimum((t-START)%L,L-(t-START)%L),0,1),0)
    R=Rot.from_euler("yxz",q.T); p=np.c_[.02*np.sin(.8*t),.02*np.sin(1.1*t+1),.1*k+.02*np.sin(.7*t)]; return R,p
Rci=Rot.from_euler("xyz",[92,3,88],degrees=True); tci=np.array([.02,-.06,.05]); W=Rot.from_euler("x",10,degrees=True); g=W.apply([0,9.79,0]); ti=np.arange(0,375,.01); h=1e-3
def imu(t): R,p=motion(t); return R*Rci,p+R.apply(tci)
(a,pa),(b,pb),(c,pc)=imu(ti-h),imu(ti+h),imu(ti); w=(a.inv()*b).as_rotvec()/(2*h)+rng.normal(0,.002,(len(ti),3))+[.001,-.001,.001]; acc=c.inv().apply((pa+pb-2*pc)/h**2-g)+rng.normal(0,.02,(len(ti),3))+[.02,-.01,.02]
tc=np.arange(.5,374,.05); R,p=motion(tc); P=[]
for k in range(len(tc)):
    r=R[k].inv().as_matrix(); V=(X-X0+[0,0,2.0]-p[k])@r.T; x=cam.project(V)[0]; ok=((x>4)&(x<np.array(cam.size)-4)).all(1); ok=np.repeat(ok.reshape(-1,4).all(1),4)
    if ok.sum()<16: continue
    o=x[ok]+rng.normal(0,.3,(ok.sum(),2)); s=cam.pose(X[ok],o)
    if s: P.append(dict(t=float(tc[k]-.012),R_ct=s[0].tolist(),p_tc=(-s[0].T@s[1]).tolist(),ids=[int(i) for i,z in zip(ids,ok) if z],px=o.tolist(),X=X[ok].tolist()))
lab.save(dict(camera=d["camera"],diagnostics={},frame_dt=.05,frame_t=(tc-.012).tolist(),imu=np.c_[ti,w,acc].tolist(),poses=P),NAME); print(len(P),"poses of",len(tc),"whole",np.mean([len(q["ids"])==144 for q in P]).round(2)); print("true camera in the IMU's axes, mm",(-1e3*Rci.inv().apply(tci)).round(1))
