"""Table B of JUDGE_ROUND_2.md, one tool for every recording: judge_b.py OUT.json CONFIG.json TAG=WAY ... (WAY: surroundings | last_scans; run folder ws/<name>_<TAG>).
CONFIG.json: {name: {"gyro": npz file, "gyro_t": [key, column], "gyro_w": key, ["wheels_t": [key, column], "wheels_v": key], "q_lidar_ref": [x,y,z,w] turns the gyro's axes
into the LiDAR's, "stand": [a, b] s from the gyro's first row, for its bias | null, "up_lidar", "up_imu": unit vectors, "drives": bool, "T_imu_lidar": {"q","t"} the reference, "limits": {"tilt","yaw","flat","height","ms"}}}
A pose's time is the path's own t_s, which counts from the first row of imu0. (As closed for round 2 it was taken as the stamp plus half a period, which is wrong when the first scan is incomplete, KI-67.)
Clocks: the gyro's times are ns on the clock of the scans. Without "stand" the bias is fitted to the path (one constant per axis) and this is printed: a steady lean is then hidden."""
import glob,json,sys,numpy as np
from scipy.spatial.transform import Rotation as Ro, Slerp
def level(u): u=np.array(u,float); z=np.array([0,0,1.]); v=np.cross(u,z); s=np.linalg.norm(v); return Ro.identity() if s<1e-9 and u[2]>0 else Ro.from_rotvec([np.pi,0,0]) if s<1e-9 else Ro.from_rotvec(v/s*np.arctan2(s,u@z))
def one(n,c,tag,way):
    o=dict(name=n,tag=tag,way=way); f=glob.glob(f"ws/{n}_{tag}/runs/*/run.json"); v=glob.glob(f"ws/{n}_{tag}/validations/*.json")
    if not f or not v: return o|dict(ran=False)
    r=json.load(open(f[0])); v=json.load(open(v[0])); by=[k["id"] for k in v["checks"] if k["status"]=="failed" and k["check_class"]!="advisory"]; o|=dict(ran=True,outcome=v["outcome"],refused_by=by,gyro={k["id"]:k["value"] for k in v["checks"] if k["id"].startswith("gyro_")},result=bool(r["result"]),message=r["message"])
    if r["result"]:
        X=r["result"]["T_imu_lidar"]; P=c["T_imu_lidar"]; u=np.array(c["up_imu"],float); d=np.array(X["translation"])-P["t"]; e=np.degrees((Ro.from_matrix(np.array(X["rotation"]))*Ro.from_quat(P["q"]).inv()).as_rotvec()); L=c["limits"]
        off=dict(tilt=float(np.linalg.norm(e-(e@u)*u)),yaw=float(abs(e@u)),flat=float(np.linalg.norm(d-(d@u)*u)),height=float(abs(d@u)),ms=abs(1e3*r["result"]["timeshift_lidar_imu_s"])); o|=dict(off=off,wrong=[k for k in L if L[k] is not None and off[k]>L[k]])
    a=glob.glob(f"ws/{n}_{tag}/runs/*/artifacts/lidar_trajectory.csv")
    if not a: return o
    T=np.genfromtxt(a[0],delimiter=",",names=True); st=np.array([int(x.split(",")[0]) for x in open(f"seq/{n}/mav0/lidar0/data.csv") if x[0]!="#"])[:len(T)]; z=np.load(c["gyro"]); t0=st[0]; per=float(np.median(np.diff(st)))*1e-9; im=int(next(x for x in open(f"seq/{n}/mav0/imu0/data.csv") if x[0]!="#").split(",")[0]); t=T["t_s"]+(im-t0)*1e-9; N=round(10/per)
    U=level(c["up_lidar"]); Q=U*Ro.from_quat(np.stack([T[k] for k in("qx","qy","qz","qw")],1))*U.inv(); P=np.stack([T[k] for k in"xyz"],1); ok=T["pair_ok"]>.5; both=ok[1:]&ok[:-1]
    s=(z[c["gyro_t"][0]][:,c["gyro_t"][1]].astype(np.int64)-t0)*1e-9; w=(U*Ro.from_quat(c["q_lidar_ref"])).apply(z[c["gyro_w"]][:,:3]); dl=Q[:-1].inv()*Q[1:]
    if c["stand"]: k=(s-s[0]>=c["stand"][0])&(s-s[0]<=c["stand"][1]); w=w-np.median(w[k],0)
    else:
        I=np.r_[[np.zeros(3)],np.cumsum((w[1:]+w[:-1])/2*np.diff(s)[:,None],0)]; at=np.stack([np.interp(t,s,I[:,i]) for i in range(3)],1); w=w-np.median((np.diff(at,axis=0)-dl.as_rotvec())[both]/np.diff(t)[:,None][both],0)
    k=(s>t[0]-1)&(s<t[-1]+1); s,w=s[k],w[k]; o["bias"]="standing" if c["stand"] else "FITTED TO THE PATH"; o["reference covers"]=[float(s[0]-t[0]),float(s[-1]-t[-1])]
    Z=[Ro.identity()]
    for x in Ro.from_rotvec((w[1:]+w[:-1])/2*np.diff(s)[:,None]): Z.append(Z[-1]*x)
    G=Slerp(s,Ro.concatenate(Z))(np.clip(t,s[0],s[-1])); dg=G[:-1].inv()*G[1:]; q,l=np.degrees(dg.as_rotvec()[:,2]),np.degrees(dl.as_rotvec()[:,2])
    full=np.degrees((dg.inv()*dl).magnitude()); E=np.r_[0,np.cumsum(np.where(both,l-q,0))]; A=np.r_[0,np.cumsum(abs(q)*both)]; W=min(N,len(E)-1); D=abs(E[W:]-E[:-W]); B=A[W:]-A[:-W]; fast=abs(q)>2
    o|=dict(scans=len(ok),placed=int(ok.sum()),steps_off=int((both&(abs(l-q)>1)).sum()),steps_off_all_axes=int((both&(full>1)).sum()),fast=int(fast.sum()),fast_counted=int((fast&both).sum()),heading=dict(worst=float(D.max()),over=float((D-.5-.005*B).max()),over_gyro=float((D-.5-.01*B).max())))
    H=np.degrees((G[0].inv()*G*(Q[0].inv()*Q).inv()).as_rotvec())[:,:2]; way_=np.r_[0,np.cumsum(np.degrees(dg.magnitude()))]; C=np.arange(.5,t[-1]-.4,.5); M=np.full((len(C),2),np.nan)
    for i,x in enumerate(C):
        k=ok&(abs(t-x)<=.5)
        if k.sum()>=.5/per: M[i]=H[k].mean(0)
    Y=np.interp(C,t,way_); m=np.linalg.norm(M[20:]-M[:-20],axis=1); y=Y[20:]-Y[:-20]; h=np.isfinite(m); i=int(np.nanargmax(np.where(h,m-.5-.005*y,-np.inf))) if h.any() else None
    o["lean"]=dict(over=float((m-.5-.005*y)[i]),worst=float(np.nanmax(m)),at=float(C[i]),over_gyro=float(np.nanmax(m-.5-.01*y)),not_judged=int((~h).sum()),of=len(h)) if h.any() else None
    if c.get("wheels_v"):
        to=(z[c["wheels_t"][0]][:,c["wheels_t"][1]].astype(np.int64)-t0)*1e-9; v=np.linalg.norm(z[c["wheels_v"]][:,7:10],axis=1); d=np.diff(np.interp(t,to,np.r_[0,np.cumsum((v[1:]+v[:-1])/2*np.diff(to))])); k=both&(abs(q)/np.diff(t)<5)&(d>.02); o["length over wheels"]=float(np.linalg.norm(np.diff(P,axis=0),axis=1)[k].sum()/max(1e-9,d[k].sum()))
    o["B2"]=bool(ok.mean()>=.95 and not o["steps_off"] and (fast&both).sum()>=.95*fast.sum() and o["heading"]["over"]<=0); o["B3"]=bool(o["lean"] and o["lean"]["over"]<=0); return o
if __name__=="__main__":
    C=json.load(open(sys.argv[2])); R=[one(n,c,*x.split("=")) for x in sys.argv[3:] for n,c in C.items()]; json.dump(R,open(sys.argv[1],"w"),indent=1); bad=[]
    for o in R:
        i=o["name"],o["tag"]
        if not o["ran"]: print(*i,"NOT RUN"); bad.append(("INCOMPLETE",*i)); continue
        g=[x for x in o["refused_by"] if x.startswith("gyro_")]; print(*i,o["outcome"],"| refused by",o["refused_by"],"|",o["message"] if not o["result"] else f"off { {k:round(v,3) for k,v in o['off'].items()} } wrong in {o['wrong']}")
        if o["result"] and o["wrong"] and o["outcome"]=="passed": bad.append(("B1 WRONG AND PASSED",*i))
        if "B2" not in o:
            if o["way"]=="surroundings": bad.append(("B2 no path",*i))
            continue
        L=o["lean"]; print("    placed %d/%d, steps off %d (all axes %d), fast counted %d/%d, heading over by %+.2f (worst %.2f), lean over by %s, bias %s, B2 %s B3 %s, gyro check %s%s"%(o["placed"],o["scans"],o["steps_off"],o["steps_off_all_axes"],o["fast_counted"],o["fast"],o["heading"]["over"],o["heading"]["worst"],L and "%+.2f at %.1f s (worst %.2f; %d of %d not judged)"%(L["over"],L["at"],L["worst"],L["not_judged"],L["of"]),o["bias"],o["B2"],o["B3"],{k:v if v is None else round(v,3) for k,v in o["gyro"].items()},", length over wheels %.3f"%o["length over wheels"] if "length over wheels" in o else ""))
        if o["way"]=="surroundings": bad+=[(b,*i) for b in("B2","B3") if not o[b]]
        if o["way"]=="surroundings" and o["B2"] and o["B3"] and g: bad.append(("B4 good path refused",*i,g))
        if C[o["name"]]["drives"] and o["result"] and (o["heading"]["over_gyro"]>0 or L and L["over_gyro"]>0) and not g: bad.append(("B4 bad path not refused",*i,round(o["heading"]["over_gyro"],2),L and round(L["over_gyro"],2)))
    print("B1 to B4:", "HOLD" if not bad else "MISSED"); [print("   ",*b) for b in bad]
