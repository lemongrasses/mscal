"""How was the rig really aimed and moved? The direction to the middle of the board, the distance, and what one px of focal length does to the place. docs/evidence/rig_recordings_20261224.md. usage: e86_aim.py"""
import sys
from lab import *
for n in ("new2a","r1_24","r2_24"):
    d=load(n); P=d["poses"]; T=np.array([p["t"] for p in P]); A=np.concatenate([np.array(p["X"]) for p in P[:200]]); mid=np.r_[(A[:,:2].min(0)+A[:,:2].max(0))/2,0]
    R=np.array([p["R_ct"] for p in P]); c=np.array([p["p_tc"] for p in P]); t=np.einsum("nij,nj->ni",R,mid-c); ok=np.array([len(p["ids"])>=48 for p in P])
    ax,ay=np.degrees(np.arctan2(t[:,0],t[:,2])),np.degrees(np.arctan2(t[:,1],t[:,2])); q=lambda v:np.percentile(v[ok],[2.5,50,97.5]).round(1).tolist()
    # tilt of the board seen, and the camera's place around the board
    v=c-mid; pos=v[ok]; tl=np.degrees(np.arccos(np.abs(pos[:,2])/np.linalg.norm(pos,axis=1)))
    print(n,"board's middle beside the view, left-right",q(ax),"up-down",q(ay),"deg | camera's place: spread",(pos.std(0)*100).round(0).tolist(),"cm; distance",np.percentile(t[ok][:,2],[2.5,50,97.5]).round(2).tolist(),"std",round(100*t[ok][:,2].std()),"cm | stands beside the board's normal by",np.percentile(tl,[50,95]).round(0).tolist(),"deg | median z/f mm per px",round(1e3*np.median(t[ok][:,2])/2400,2))
