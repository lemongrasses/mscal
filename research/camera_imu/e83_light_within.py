"""Overexposed white and corners inside the tags, within one recording: pictures at the limit against others with like tag size and like turning. docs/evidence/rig_recordings_20261224.md.
usage: e83_light_within.py <dump>=<folder with data.csv and data/> ..."""
import sys
from concurrent.futures import ProcessPoolExecutor
from lab import *
import cv2
from e77_outwards import cal, inwards, pose, split
def edges(im, x):  # white beside the tags' edges, and the edges' width (20 to 80 %) of one picture
    O = []
    for k in range(0, len(x) - 3, 12):
        s = np.linalg.norm(x[k + 1] - x[k]); e = (x[k + 1] - x[k]) / s; q = np.array([-e[1], e[0]]); c = (x[k] + x[k + 1]) / 2; h = .1 * s; t = np.arange(-h, h + .01, .25); u = np.linspace(-.15, .15, 9)[:, None] * s
        f = cv2.remap(im, (c[0] + u * e[0] + t * q[0]).astype(np.float32), (c[1] + u * e[1] + t * q[1]).astype(np.float32), cv2.INTER_LINEAR).mean(0); lo, hi = f.min(), f.max()
        if hi - lo < 30: continue
        g = (f - lo) / (hi - lo); g = g if g[-3:].mean() > g[:3].mean() else g[::-1]; O.append((hi, .25 * (np.argmax(g > .8) - np.argmax(g > .2))))
    return np.median(O, 0) if len(O) >= 6 else (np.nan, np.nan)
def one(a):
    cv2.setNumThreads(1); n, top = a.split("="); d = load(n); K, D = cal(d); rows = [l.strip().split(",")[1] for l in open(top + "/data.csv") if l[0].isdigit()]; ft = np.array(d["frame_t"]); m = np.array(d["imu"]); sp = np.degrees(np.linalg.norm(m[:, 1:4], axis=1)); P = [p for p in d["poses"] if len(p["ids"]) == 144]; P = P[::max(1, len(P) // 900)]; R = []
    for p in P:
        X, x, i, rv, tv = split(p); s = 0.
        for _ in range(4): rv, tv = pose(X, x, i, rv, tv, K, D, s); y, v = inwards(X, i, rv, tv, K, D); s = float(((x - y) * v).sum() / (v * v).sum())
        q = x[np.argsort(i)].reshape(-1, 4, 2); w, e = edges(cv2.imread(f"{top}/data/{rows[int(np.argmin(abs(ft - p['t'])))]}", 0).astype(np.float32), x); R.append((w, e, s, np.linalg.norm(q - np.roll(q, 1, 1), axis=2).mean(), np.interp(p["t"], m[:, 0], sp), p["t"]))
    return n, np.array(R)
if __name__ == "__main__":
    with ProcessPoolExecutor(3) as ex: A = list(ex.map(one, sys.argv[1:]))
    for n, R in A:
        w, e, s, side, sp, t = R.T; hi, lo = np.flatnonzero(w >= 250), np.flatnonzero(w < 240); print(f"\n{n}: {len(R)} whole boards, white {np.nanmedian(w):.0f}, at the limit {np.mean(w >= 250):.0%} | tag side {np.median(side):.0f} px, edge {np.nanmedian(e):.2f} px | inwards {np.median(s):.2f} px = {np.median(s / side):.2%} of the side at each corner, so the tag looks {2 * np.median(s / side):.2%} smaller")
        J = [(i, lo[np.argmin(abs(side[lo] - side[i]) / 3 + abs(sp[lo] - sp[i]) / 5)]) for i in hi] if len(lo) else []; J = [(i, j) for i, j in J if abs(side[i] - side[j]) <= 3 and abs(sp[i] - sp[j]) <= 5]
        if len(J) < 50: print(f"  {len(hi)} at the limit, {len(lo)} not, {len(J)} pairs: does not count"); continue
        i, j = np.array(J).T; g = s[i] - s[j]; B = np.random.default_rng(1); k = (t[i] // 5).astype(int); U = np.unique(k); b = [np.median(np.concatenate([g[k == u] for u in B.choice(U, len(U))])) for _ in range(500)]
        print(f"  {len(hi)} at the limit, {len(lo)} not; {len(J)} pairs with {len(set(j))} others: white {np.median(w[i]):.0f} / {np.median(w[j]):.0f}, side {np.median(side[i]):.0f} / {np.median(side[j]):.0f} px, turning {np.median(sp[i]):.0f} / {np.median(sp[j]):.0f} deg/s, edge {np.median(e[i]):.2f} / {np.median(e[j]):.2f} px | further inwards by {np.median(g):+.3f} +- {np.std(b):.3f} px")
