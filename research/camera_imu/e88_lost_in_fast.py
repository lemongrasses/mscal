"""When the rig turned fast and the board was not found: was it out of the picture, or in it (blur)? For every picture without a board the camera's attitude is carried over by the gyro from the nearest picture with 48 corners or more
(at most 3 s away), its place is taken between the two neighbours, and the board's outline is drawn into the picture. Three bands by the outline's own error, measured in fast turning; the rule is in the document. docs/evidence/turning_words.md. usage: e88_lost_in_fast.py <dump>..."""
import sys
from lab import *
import cv2
from scipy.spatial.transform import Slerp
def look(name, fast=.52):
    d = load(name); c = d["camera"]; k = c["intrinsics"]; K = np.array([[k["fx"], 0, k["cx"]], [0, k["fy"], k["cy"]], [0, 0, 1.]]); D = np.array(c["distortion"]["coefficients"], float); W_, H_ = c["width"], c["height"]; F = np.array(d["frame_t"]); P = [p for p in d["poses"] if len(p["ids"]) >= 48]; T = np.array([p["t"] for p in P]); all_ = np.array([p["t"] for p in d["poses"]])
    m = np.array(d["imu"]); l = solve(name, threads=2)["linear"]; w = np.interp(F + l["shift_s"], m[:, 0], np.linalg.norm(m[:, 1:4] - l["gyro_bias"], axis=1)); has = np.min(abs(all_[np.clip(np.searchsorted(all_, F)[:, None] + [-1, 0], 0, len(all_) - 1)] - F[:, None]), 1) < 1e-4
    X = np.concatenate([np.array(p["X"]) for p in P[:200]]); a, b = X[:, :2].min(0), X[:, :2].max(0); Q = np.array([[a[0], a[1], 0], [b[0], a[1], 0], [b[0], b[1], 0], [a[0], b[1], 0]]); 
    dt = np.diff(m[:, 0]); G = np.empty((len(m), 3, 3)); G[0] = np.eye(3); inc = Rot.from_rotvec((.5 * (m[1:, 1:4] + m[:-1, 1:4]) - l["gyro_bias"]) * dt[:, None]).as_matrix()
    for i in range(1, len(m)): G[i] = G[i - 1] @ inc[i - 1]
    G = Slerp(m[:, 0], Rot.from_matrix(G)); at = lambda x: G(np.clip(x + l["shift_s"], m[0, 0], m[-1, 0])).as_matrix(); RI = np.array(l["R_ci"]); pos = np.array([p["p_tc"] for p in P])
    def corners(f, skip=0.):  # the outline at the time f, from pictures at least `skip` away
        a, b = np.searchsorted(T, f - skip) - 1, np.searchsorted(T, f + max(skip, 1e-6))
        if a < 0 or b >= len(T) or min(f - T[a], T[b] - f) > 3 or max(f - T[a], T[b] - f) > 6: return None
        n = a if f - T[a] < T[b] - f else b; Rwi = np.array(P[n]["R_ct"]).T @ RI @ at(T[n]).T @ at(f); Rct = RI @ Rwi.T; u = (f - T[a]) / (T[b] - T[a]); Y = (Q - ((1 - u) * pos[a] + u * pos[b])) @ Rct.T
        return cv2.projectPoints(Y, np.zeros(3), np.zeros(3), K, D)[0][:, 0] if (Y[:, 2] > .1).all() else np.full((4, 2), 1e6)
    centre = lambda p: cv2.projectPoints((Q - np.array(p["p_tc"])) @ np.array(p["R_ct"]).T, np.zeros(3), np.zeros(3), K, D)[0][:, 0]
    wp = lambda x: np.interp(x + l["shift_s"], m[:, 0], np.linalg.norm(m[:, 1:4] - l["gyro_bias"], axis=1))
    full = [p for p in P if len(p["ids"]) == 144 and wp(p["t"]) >= fast]; full = full[::max(1, len(full) // 150)]
    miss = [np.linalg.norm(x - centre(p), axis=1).max() for p in full if (x := corners(p["t"], .5)) is not None]; E = float(np.percentile(miss, 90)) if len(miss) >= 20 else np.nan
    band = np.full(len(F), -1); speed = np.full(len(F), np.nan)  # -1 not known, 0 out, 1 undecided, 2 inside
    for i in range(len(F)):
        x = corners(F[i])
        if x is None: continue
        gap = np.minimum(np.minimum(x[:, 0], W_ - x[:, 0]), np.minimum(x[:, 1], H_ - x[:, 1])).min(); band[i] = 2 if gap > E else 0 if gap < -E else 1
        a_, b_ = corners(F[i] - .004), corners(F[i] + .004)
        if a_ is not None and b_ is not None and abs(a_).max() < 1e5 and abs(b_).max() < 1e5: speed[i] = np.linalg.norm(b_ - a_, axis=1).mean() / .008
    q = w >= fast; lost = q & ~has; n = lost.sum(); c = [int(np.sum(lost & (band == k))) for k in (0, 2, 1, -1)]; named = "out of the picture" if 2 * c[0] > n else "inside" if 2 * c[1] > n else "both or not known"
    o = f"{name:7s} fast (over {fast} rad/s) {q.sum()}, lost {n} ({n / max(1, q.sum()):.0%}; the page's rule {'fires' if q.sum() >= 20 and 3 * n >= q.sum() else 'does not fire'}): out {c[0]}, inside {c[1]}, undecided {c[2]}, not known {c[3]} -> {named} | carried over 0.5 s, fast, {len(miss)} pictures: off by {np.median(miss):.0f} px, nine tenths within {E:.0f}"
    g = [(lo, hi, has[z].mean(), int(z.sum())) for lo, hi in ((0, 250), (250, 500), (500, 1000), (1000, 1500), (1500, 2500), (2500, 1e5)) if (z := (band == 2) & (speed >= lo) & (speed < hi)).sum() >= 20]
    r = [x[2] for x in g]; blur = len(r) > 1 and r[0] - r[-1] >= .3 and all(y - x <= .1 for x, y in zip(r, r[1:]))
    return o + "\n        surely inside, found by image speed: " + ", ".join(f"{lo:g}+ px/s {s:.0%} of {k}" for lo, hi, s, k in g) + f" -> blur {'supported' if blur else 'not supported'}"
for n in sys.argv[1:]: print(look(n), flush=True)
