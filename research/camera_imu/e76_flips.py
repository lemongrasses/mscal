"""What are the wrong poses? A flat board seen nearly from the front has two attitudes that fit almost equally well. For every pose: its error against the gyro (gyro attitude method; the gyro is only the judge here), whether the other
attitude (IPPE's second) would have been right, how much worse it fits, and whether the neighbours in time alone would have chosen right. docs/evidence/rig_recordings_20261224.md. usage: e76_flips.py <dump>..."""
import sys
from concurrent.futures import ProcessPoolExecutor
from lab import *
import cv2
def setup(d):
    c = d["camera"]; k = c["intrinsics"]; return np.array([[k["fx"], 0, k["cx"]], [0, k["fy"], k["cy"]], [0, 0, 1.]]), np.array(c["distortion"]["coefficients"], float)
def rms(X, x, rv, tv, K, D): return float(np.sqrt((np.linalg.norm(cv2.projectPoints(X, rv, tv, K, D)[0][:, 0] - x, axis=1) ** 2).mean()))
def both(p, K, D):  # the two attitudes, each refined by itself; the better fitting one first
    X, x = np.array(p["X"], float), np.array(p["px"], float); out = []
    n, RV, TV, _ = cv2.solvePnPGeneric(X, x, K, D, flags=cv2.SOLVEPNP_IPPE)
    for rv, tv in zip(RV, TV):
        rv, tv = cv2.solvePnPRefineLM(X, x, K, D, rv.copy(), tv.copy()); R = cv2.Rodrigues(rv)[0]; e = rms(X, x, rv, tv, K, D)
        if (R @ [0, 0, 1.])[2] * np.sign((np.array(p["R_ct"]) @ [0, 0, 1.])[2]) < 0 or tv[2, 0] < 0: continue
        if not any(ang(R, q[0]) < .05 for q in out): out.append((R, tv[:, 0], e))
    return sorted(out, key=lambda q: q[2])
def one(name):
    import gyroatt as ga
    cv2.setNumThreads(1); ga.ROT_FLOOR, ga.LEVER_FLOOR = .02, .002; d = load(name); K, D = setup(d); l = solve(name, threads=2)["linear"]; G = ga.Data(d); g = ga.fit_attitude(G, l["R_ci"], l["gyro_bias"], l["shift_s"]); P = d["poses"]; I = g["I"]; keep = [i for i, p in enumerate(P) if len(p["ids"]) >= 12]
    n = np.array([len(P[keep[i]]["ids"]) for i in I]); truth = (g["R"] @ g["R_ci"].T).transpose(0, 2, 1); e = np.array([ang(truth[a], P[keep[i]]["R_ct"]) for a, i in enumerate(I)]); bad = e > 1; alt = np.full(len(I), np.nan); worse = np.full(len(I), np.nan)
    for a, i in enumerate(I):
        q = both(P[keep[i]], K, D); r = [x for x in q if ang(x[0], P[keep[i]]["R_ct"]) > .3]
        if r: alt[a] = min(ang(truth[a], x[0]) for x in r); worse[a] = min(x[2] for x in r) / max(1e-6, rms(np.array(P[keep[i]]["X"], float), np.array(P[keep[i]]["px"], float), cv2.Rodrigues(np.array(P[keep[i]]["R_ct"]))[0], -np.array(P[keep[i]]["R_ct"]) @ np.array(P[keep[i]]["p_tc"]), K, D))
    o = f"\n{name}: {len(I)} poses, off by over 1 deg {bad.mean():.1%}, over 3 deg {np.mean(e > 3):.1%}\n  by corners seen: " + ", ".join(f"{a}-{b}: {bad[k].mean():.0%} of {k.sum()} (over 3 deg {np.mean(e[k] > 3):.0%})" for a, b in ((12, 31), (32, 47), (48, 95), (96, 143), (144, 144)) if (k := (n >= a) & (n <= b)).any())
    fl = bad & (alt < e / 2) & (alt < 1.5); o += f"\n  of the {bad.sum()} wrong ones, the other attitude of the flat board would have been right in {fl.sum()} ({fl.sum() / max(1, bad.sum()):.0%}); its corner error is {np.nanmedian(worse[fl]) if fl.any() else 0:.2f} times as large there; all poses that have a second attitude {np.isfinite(alt).mean():.0%}, within 1.5 times the error {np.mean(worse < 1.5):.0%}"
    tl = np.array([np.degrees(np.arccos(min(1, abs(truth[a][2, 2])))) for a in range(len(I))]); o += f"\n  true tilt of the board: wrong ones {np.median(tl[bad]) if bad.any() else 0:.1f} deg in the middle, right ones {np.median(tl[~bad]):.1f}"
    return o
if __name__ == "__main__":
    with ProcessPoolExecutor(3) as ex: [print(r, flush=True) for r in ex.map(one, sys.argv[1:])]
