import sys,pathlib; sys.path[:0]=[sys.argv[1],sys.argv[2]]
import numpy as np,nid,scene as sc,kitti,rings_synth as rs
def report(name,z,keep,ground):
    print(name,"in the picture",len(z),"kept %.0f %%"%(100*keep.mean()),"| ground",int(ground.sum()),"kept %.0f %%"%(100*keep[ground].mean()),"| rest kept %.0f %%"%(100*keep[~ground].mean()),"|",", ".join("%d-%d m: %d %.0f %%"%(a,b,s.sum(),100*keep[s].mean()) for a,b in ((0,5),(5,10),(10,20),(20,40)) if (s:=ground&(z>=a)&(z<b)).sum()>5))
def one(name,f,K,E,g):
    u,v,z,ok=f.project(K,*E,f.P); j=np.flatnonzero(ok); report(name,z[j],np.isin(j,f.visible(K,*E)),g(j))
sc.K,sc.SIZE=rs.RIG_K,rs.RIG_SIZE
for n,r,fov in rs.LIDARS["os1"]:
    s=sc.Scene(1,sc.Options(same=.5,rings=r,fov=fov,kind="full")); p=rs.places(1,10,1,"all axes")[0]; f=nid.Frame(np.zeros((1200,1920),np.uint8),s.cloud(*p,0)); W=(f.P@rs.KNOWN[0].T+rs.KNOWN[1])@p[0].T+p[1]; w=rs.classes(s,W); one("synthetic, rig camera, "+n,f,sc.K,rs.KNOWN,lambda j:w[j]=="ground")
for no in ("0005","0035"):
    d=kitti.Drive(pathlib.Path(sys.argv[3])/"2011_09_26"/f"2011_09_26_drive_{no}_extract"); i=len(d.forward)//2; f=nid.Frame(d.picture(i,0),d.scan(i,untwist=False)); one("KITTI "+no+" scan "+str(i),f,d.K[0],d.reference[0],lambda j:f.P[j,2]<-1.5)
