"""Research only: a public recording made as bad as the rig's. Pictures are lost by turning speed with the shares of
camera_imu_live.md (pairs kept -> one picture: square root), and part of the boards is seen in part. Poses are solved again."""
import numpy as np
from scipy.spatial.transform import Rotation as Rot
import gyroatt as ga
KEEP = {"rig1": [.9, .76, .67, .53, .30, .17, .13, .08, .06, .06], "rig2": [.9, .53, .20, .04, .03, .02, .02, .02, .02, .02],
        "rig3": [.95, .79, .79, .70, .56, .59, .46, .34, .28, .10]}  # share of pairs kept, by 5 deg/s
def make(d, seed, losses="rig1", partial=0.5, noise_px=0.0):
    g = np.random.default_rng(seed); m = np.array(d["imu"]); w = np.degrees(np.linalg.norm(m[:, 1:4] - np.median(m[:, 1:4], 0) * 0, axis=1))
    out = {k: v for k, v in d.items() if k != "poses"}; P = []
    for p in d["poses"]:
        if losses:
            s = np.interp(p["t"], m[:, 0], w); k = KEEP[losses][min(int(s // 5), 9)]
            if g.random() > np.sqrt(k): continue
        X = np.array(p["X"]); sel = np.ones(len(X), bool)
        if g.random() < partial:
            ax = g.integers(2); v = X[:, ax]; lo, hi = v.min(), v.max(); c = g.uniform(.25, .7); 
            sel = v <= lo + c * (hi - lo) if g.random() < .5 else v >= hi - c * (hi - lo)
            if sel.sum() < 12: continue
        px = np.array(p["px"])[sel]; px = px + g.normal(0, noise_px, px.shape) if noise_px else px
        P.append(dict(t=p["t"], R_ct=p["R_ct"], p_tc=p["p_tc"], ids=[i for i, s_ in zip(p["ids"], sel) if s_], px=px.tolist(), X=X[sel].tolist()))
    out["poses"] = P; D = ga.Data(out)
    for i, p in enumerate(P):  # Gauss-Newton on the corners left
        R, q = D.Rtc[i], D.p[i]
        for _ in range(8):
            J, r = D._jac(i, (D.X[i] - q) @ R); dx = -np.linalg.solve(J.T @ J, J.T @ r)
            E = Rot.from_rotvec(dx[:3]).as_matrix(); tc = E @ (-R.T @ q) + dx[3:]; R = (E @ R.T).T; q = -R @ tc
        p["R_ct"], p["p_tc"] = R.T.tolist(), q.tolist()
    return out
