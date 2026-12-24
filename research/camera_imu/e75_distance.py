"""How far away and where in the picture would the board have been whole? The same movement is replayed with the camera further back along its view, and with the board's usual place moved to the middle.
Pictures without a found board take the place between their neighbours (up to 0.5 s). docs/evidence/rig_recordings_20261224.md, part A. usage: e75_distance.py <dump>..."""
import sys
from lab import *
import cv2
from scipy.spatial.transform import Slerp
def look(name, M=10):
    d = load(name); c = d["camera"]; k = c["intrinsics"]; K = np.array([[k["fx"], 0, k["cx"]], [0, k["fy"], k["cy"]], [0, 0, 1.]]); D = np.array(c["distortion"]["coefficients"], float); W_, H_ = c["width"], c["height"]
    P = d["poses"]; T = np.array([p["t"] for p in P]); F = np.array(d["frame_t"]); A = np.concatenate([np.array(p["X"]) for p in P[:200]]); a, b = A[:, :2].min(0), A[:, :2].max(0); Q = np.array([[a[0], a[1], 0], [b[0], a[1], 0], [b[0], b[1], 0], [a[0], b[1], 0]]); mid = np.r_[(a + b) / 2, 0]
    R = Rot.from_matrix([p["R_ct"] for p in P]); t = np.array([-np.array(p["R_ct"]) @ np.array(p["p_tc"]) + np.array(p["R_ct"]) @ mid for p in P]); j = np.clip(np.searchsorted(T, F), 1, len(T) - 1); ok = (T[j] - T[j - 1] < .5) & (F >= T[0]) & (F <= T[-1]); f = F[ok]; RF = Slerp(T, R)(f).as_matrix(); tF = np.stack([np.interp(f, T, t[:, i]) for i in range(3)], 1)
    def box(back, aim):  # the board's outline in the picture; aim: turn the camera so that the board's usual direction is the middle
        o = []
        for r, x in zip(RF, tF): Y = (Q - mid) @ r.T + x + [0, 0, back]; Y = Y @ aim.T; o.append(cv2.projectPoints(Y, np.zeros(3), np.zeros(3), K, D)[0][:, 0] if (Y[:, 2] > .05).all() else np.full((4, 2), 1e6))
        return np.array(o)
    def whole(q): return (q[..., 0].min(1) > M) & (q[..., 1].min(1) > M) & (q[..., 0].max(1) < W_ - M) & (q[..., 1].max(1) < H_ - M)
    I = np.eye(3); g = np.median(tF / tF[:, 2:], 0); g /= np.linalg.norm(g); m0 = np.array([(W_ / 2 - k["cx"]) / k["fx"], (H_ / 2 - k["cy"]) / k["fy"], 1]); m0 /= np.linalg.norm(m0); aim = Rot.align_vectors([m0], [g])[0].as_matrix(); q = box(0, I)
    z = tF[:, 2]; print(f"\n{name}: {len(f)} of {len(F)} pictures placed; distance 5/50/95 %: {np.percentile(z, [5, 50, 95]).round(2)} m; the board's middle lies at {np.median(np.array([cv2.projectPoints(x[None], np.zeros(3), np.zeros(3), K, D)[0][0, 0] for x in tF]), 0).round().astype(int).tolist()} in the picture (its middle is {W_ // 2}, {H_ // 2})")
    out = dict(left=q[..., 0].min(1) <= M, right=q[..., 0].max(1) >= W_ - M, top=q[..., 1].min(1) <= M, bottom=q[..., 1].max(1) >= H_ - M); print("  board over the edge:", ", ".join(f"{s} {v.mean():.0%}" for s, v in out.items()), "| board's size in the picture (px, middle): wide", int(np.median(np.ptp(q[..., 0], 1))), "high", int(np.median(np.ptp(q[..., 1], 1))))
    print("  whole board in view, camera moved back by: " + ", ".join(f"{100 * s:.0f} cm {whole(box(s, I)).mean():.0%}" for s in (0, .1, .2, .3, .4, .6, .8))); print("  the same, and the board's usual place in the middle: " + ", ".join(f"{100 * s:.0f} cm {whole(box(s, aim)).mean():.0%}" for s in (0, .1, .2, .3, .4, .6, .8)))
for n in sys.argv[1:]: look(n)
