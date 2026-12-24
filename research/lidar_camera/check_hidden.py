import sys,pathlib; sys.path[:0]=[sys.argv[2],sys.argv[3]]
import cv2,numpy as np,faro,nid,scene as sc; from lift import lift
def report(name,z,keep,ground):
    print(name,"in the picture",len(z),"kept %.0f %%"%(100*keep.mean()),"| ground",int(ground.sum()),"kept %.0f %%"%(100*keep[ground].mean()),"| rest kept %.0f %%"%(100*keep[~ground].mean()))
    for a,b in ((0,5),(5,10),(10,20),(20,40)):
        s=ground&(z>=a)&(z<b)
        if s.sum()>20: print("    ground %d-%d m: %d, kept %.0f %%"%(a,b,s.sum(),100*keep[s].mean()))
P,uv,_=lift(); h=faro.by_hand(P[faro.FIT],uv[faro.FIT]); raw=(pathlib.Path(sys.argv[1])/"map.ply").read_bytes(); X=np.frombuffer(raw,"<f4",offset=raw.index(b"end_header\n")+11).reshape(-1,4).astype(float)
k=faro.K.copy(); k[:2]/=3; k[:2,2]+=.5/3-.5
f=nid.Frame(np.zeros((800,1066),np.uint8),np.c_[X,np.zeros(len(X))],laser_equalised=False); u,v,z,ok=f.project(k,*h,f.P); j=np.flatnonzero(ok); keep=np.isin(j,f.visible(k,*h)); report("FARO",z[j],keep,f.P[j,2]<-1.2)
for rings,fov in ((64,45),(128,45)):
    s=sc.Scene(1,sc.Options(same=.5,rings=rings,fov=fov,kind="full")); c=s.cloud(np.eye(3),np.zeros(3),0); f=nid.Frame(np.zeros((sc.SIZE[1],sc.SIZE[0]),np.uint8),c); u,v,z,ok=f.project(sc.K,sc.R_TRUE,sc.T_TRUE,f.P); j=np.flatnonzero(ok); keep=np.isin(j,f.visible(sc.K,sc.R_TRUE,sc.T_TRUE)); q=f.P[j]@sc.R_TRUE.T+sc.T_TRUE; r=s.rects[0]; g=np.abs((q-r.p)@r.R[:,2])<.05; report(f"synthetic {rings} lines, 600 px",z[j],keep,g)
