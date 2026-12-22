"""Replay: focal length from the AprilGrid pictures of a recording, with a flat board, a board of free shape (z = a x2 + b xy + c y2), and also a free size of the tags
against their distance. And how much the board was tilted. usage: e31_board_shape.py <recording> [pictures in a set] [sets]
A set: pictures at least 0.4 s apart with 100 corners or more, half of them the most tilted ones."""
import sys
from lab import *
import cv2
cv2.setNumThreads(1); n = sys.argv[1]; N = int(sys.argv[2]) if len(sys.argv) > 2 else 36; sets = int(sys.argv[3]) if len(sys.argv) > 3 else 3
d = load(n); c = d["camera"]; k = c["intrinsics"]; K = np.array([[k["fx"], 0, k["cx"]], [0, k["fy"], k["cy"]], [0, 0, 1.]]); D = np.array(c["distortion"]["coefficients"][:4], float); wh = (c["width"], c["height"])
full = max(len(p["ids"]) for p in d["poses"]); P = [p for p in d["poses"] if len(p["ids"]) >= .69 * full]
tilt = np.array([np.degrees(np.arccos(min(1, abs(p["R_ct"][2][2])))) for p in P]); z = np.array([p_[2] for p_ in (np.array(p["R_ct"]) @ (np.array(p["X"]).mean(0) - np.array(p["p_tc"])) for p in P)])
print(f"{n}: {len(P)} pictures with the board nearly whole; tilt middle {np.median(tilt):.0f} deg, 90 % below {np.percentile(tilt, 90):.0f}, most {tilt.max():.0f}; over 25 deg: {(tilt > 25).mean():.0%}; distance {np.percentile(z, 5):.1f} to {np.percentile(z, 95):.1f} m", flush=True)
allX = np.unique(np.vstack([np.array(p["X"]) for p in P]).round(6), axis=0); mid = (allX.max(0) + allX.min(0)) / 2; half = (allX.max(0) - allX.min(0))[0] / 2
xs = np.unique(allX[:, 0].round(5)); tag = xs[1] - xs[0]; pitch = xs[2] - xs[0]
def warp(X, s):  # s: heights at the edge in mm (x, twist, y), tag size change in %
    X = np.array(X, float); q = (X - mid) / half; Y = X.copy()
    if len(s) > 3:
        for a in (0, 1): i = np.floor((X[:, a] - xs[0] + 1e-6) / pitch); m = xs[0] + i * pitch + tag / 2; Y[:, a] = m + (X[:, a] - m) * (1 + s[3] / 100)
    Y[:, 2] += (s[0] * q[:, 0] ** 2 + s[1] * q[:, 0] * q[:, 1] + s[2] * q[:, 1] ** 2) / 1000; return Y
def cal(S, s):
    o = [warp(p["X"], s).astype(np.float32) for p in S]; i = [np.array(p["px"], np.float32) for p in S]
    r, A, B, R, T = cv2.calibrateCamera(o, i, wh, K.copy(), np.r_[D, 0], flags=cv2.CALIB_USE_INTRINSIC_GUESS | cv2.CALIB_FIX_K3)
    e = np.concatenate([(cv2.projectPoints(a, x, t, A, B)[0][:, 0] - b).ravel() for a, b, x, t in zip(o, i, R, T)]); return A, r, e
t = np.array([p["t"] for p in P]); out = []
for s in range(sets):
    g = np.random.default_rng(s); S = []
    for order, m in ((np.argsort(-tilt + g.uniform(0, 6, len(P))), N // 2), (g.permutation(len(P)), N)):
        for j in order:
            if len(S) >= m: break
            if all(abs(t[j] - t[q]) > .4 for q in S): S.append(j)
    S = [P[j] for j in S]; row = []
    for free in (0, 3, 4):
        x = np.zeros(3)
        if free:
            x = np.zeros(free)
            for _ in range(3):  # Gauss-Newton on the shape; the intrinsics and poses are solved inside
                e = cal(S, x)[2]; J = np.stack([(cal(S, x + .5 * np.eye(free)[j])[2] - e) / .5 for j in range(free)], 1); x = x - np.linalg.lstsq(J, e, rcond=None)[0]
        A, r, _ = cal(S, x); row.append((A[0, 0], r, x))
    out.append(row); print(f"{n}   set {s}: flat fx {row[0][0]:.1f} rms {row[0][1]:.3f} | free shape fx {row[1][0]:.1f} rms {row[1][1]:.3f}, edge against middle x, twist, y {row[1][2].round(1)} mm | and tag size fx {row[2][0]:.1f} rms {row[2][1]:.3f} {row[2][2].round(2)}", flush=True)
f = np.array([[q[0] for q in r] for r in out]); print(f"{n}   in use {k['fx']:.1f}; mean: flat {f[:,0].mean():.1f}, free shape {f[:,1].mean():.1f}, and tag size {f[:,2].mean():.1f}")
