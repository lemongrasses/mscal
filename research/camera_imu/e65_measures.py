"""Sturdier correlation measures for KI-42 (docs/evidence/camera_imu_correlation_measure.md). M0 is the program's, written again here.
usage: e65_measures.py check <dump>...   M0 beside the program's own number
       e65_measures.py tables A|B        what must pass, what must fail, the looks
       e65_measures.py rig <dump>...     only after the limits are committed"""
import json, sys, zlib
from concurrent.futures import ProcessPoolExecutor
import cv2, numpy as np
from scipy.spatial.transform import Rotation as Rot
import lab
MEASURES = ("M0", "M1", "M2", "M3"); SHIFTS = np.arange(-100, 101) * 1e-3; LEAVE, NOISE_PX, SPEED = .01, .5, .05
SETS = {"A": ["euroc_ref", "tum_ref", "tum2_ref", "whole:1", "whole:2", "whole:3", "cut:1", "cut:2", "cut:3"], "B": ["tum3_ref", "tum4_ref", "whole:4", "whole:5", "whole:6", "cut:4", "cut:5", "cut:6"]}
seed = lambda *a: np.random.default_rng(zlib.crc32("|".join(map(str, a)).encode()))
class Camera:
    def __init__(s, c):
        i, d = c["intrinsics"], c["distortion"]; s.K = np.array([[i["fx"], 0, i["cx"]], [0, i["fy"], i["cy"]], [0, 0, 1.]]); s.D = np.array(d["coefficients"], float); s.fish = d["model"] == "equidistant"; s.size = c["width"], c["height"]
    def project(s, P):  # points in the camera's axes -> pixels, and their derivative by the point
        z = np.zeros(3); P = np.asarray(P, float)
        if s.fish: x, J = cv2.fisheye.projectPoints(P[:, None], z, z, s.K, s.D); return x[:, 0], J[:, 11:14].reshape(-1, 2, 3)
        x, J = cv2.projectPoints(P, z, z, s.K, s.D); return x[:, 0], J[:, 3:6].reshape(-1, 2, 3)
    def pose(s, X, x):  # as the program: a plain least-squares pose, at most 3 px
        X, x = np.asarray(X, float), np.asarray(x, float)
        if s.fish: K, D, u = np.eye(3), np.zeros(4), cv2.fisheye.undistortPoints(x[:, None], s.K, s.D)[:, 0]
        else: K, D, u = s.K, s.D, x
        ok, r, t = cv2.solvePnP(X, u, K, D, flags=cv2.SOLVEPNP_ITERATIVE)
        if not ok: return None
        R = cv2.Rodrigues(r)[0]; t = t[:, 0]; e = s.project(X @ R.T + t)[0] - x
        return (R, t) if np.sqrt((e ** 2).sum(1).mean()) <= 3 else None
def covariance(cam, R, t, X):  # of the attitude (small turn in the camera's axes), corners at 0.5 px
    q = np.asarray(X, float) @ R.T; A = cam.project(q + t)[1]; S = np.zeros((len(q), 3, 3)); S[:, 0, 1], S[:, 0, 2], S[:, 1, 0], S[:, 1, 2], S[:, 2, 0], S[:, 2, 1] = -q[:, 2], q[:, 1], q[:, 2], -q[:, 0], -q[:, 1], q[:, 0]
    J = np.concatenate([-A @ S, A], 2).reshape(-1, 6); return np.linalg.inv(J.T @ J)[:3, :3] * NOISE_PX ** 2
class Recording:
    def __init__(s, name, cam, dt, t, R, C, imu, poses=None):
        s.name, s.cam, s.dt, s.t, s.R, s.C, s.poses = name, cam, dt, t, R, C, poses; s.T, s.G = imu[:, 0], imu[:, 1:4]
        s.cum = np.r_[np.zeros((1, 3)), np.cumsum(.5 * (s.G[1:] + s.G[:-1]) * np.diff(s.T)[:, None], 0)]; s.gaps = np.flatnonzero(np.diff(s.T) > .05)
    def pairs(s, R=None, C=None, t=None):
        R, C, t = (s.R if R is None else R), (s.C if C is None else C), (s.t if t is None else t); i = np.flatnonzero((np.diff(t) > 0) & (np.diff(t) <= 1.6 * s.dt)); d = t[i + 1] - t[i]
        v = Rot.from_matrix(R[i] @ R[i + 1].transpose(0, 2, 1)).as_rotvec(); u = v / np.maximum(np.linalg.norm(v, axis=1), 1e-12)[:, None]
        return t[i], t[i + 1], v / d[:, None], np.sqrt(np.einsum("ni,nij,nj->n", u, C[i] + C[i + 1], u)) / d
    def mean(s, a, b):  # mean gyro; not a number where it does not cover
        def I(q):
            i = np.clip(np.searchsorted(s.T, q, "right") - 1, 0, len(s.T) - 2); u = q - s.T[i]; return s.cum[i] + s.G[i] * u[:, None] + (s.G[i + 1] - s.G[i]) / (s.T[i + 1] - s.T[i])[:, None] * (.5 * u ** 2)[:, None]
        g = (I(b) - I(a)) / (b - a)[:, None]; bad = (a < s.T[0]) | (b > s.T[-1])
        for k in s.gaps: bad |= (s.T[k] < b) & (s.T[k + 1] > a)
        g[bad] = np.nan; return g
def best(S, x, w, use):  # the correlation's top over the shifts: S speeds of the gyro (shift, pair)
    c = np.full(len(S), -1.)
    for k, y in enumerate(S):
        m = use & np.isfinite(y)
        if m.sum() < 10: continue
        W = w[m] / w[m].sum(); a, b = x[m] - W @ x[m], y[m] - W @ y[m]; q = (W @ a ** 2) * (W @ b ** 2)
        if q > 0: c[k] = W @ (a * b) / np.sqrt(q)
    k = int(np.argmax(c)); s = SHIFTS[k]
    if 0 < k < len(c) - 1 and c[k - 1] - 2 * c[k] + c[k + 1] < 0: s += .5e-3 * (c[k - 1] - c[k + 1]) / (c[k - 1] - 2 * c[k] + c[k + 1])
    return float(c[k]), float(s)
def rotation_residuals(w, g):  # the program's solve: residual and what it leaves out
    on = np.ones(len(w), bool); b = np.zeros(3)
    for _ in range(8):
        a = g[on] - b; U, _, Vt = np.linalg.svd(a.T @ w[on]); V = Vt.T; R = V @ np.diag([1, 1, -1. if np.linalg.det(V @ U.T) < 0 else 1.]) @ U.T
        b = (g[on] - w[on] @ R).mean(0); r = np.linalg.norm(w - (g - b) @ R.T, axis=1); on = r < max(3 * np.sort(r)[len(r) // 2], .02)
        if on.sum() < 3: break
    return r, ~on
def measure(rec, P=None, offset=0., gyro=None):
    a, b, w, s = P if P is not None else rec.pairs(); gyro = gyro or rec; x = np.linalg.norm(w, axis=1); n = len(x)
    if n < 10: return {m: np.nan for m in MEASURES} | {"shift": np.nan, "pairs": n, "left": 0}
    S = np.stack([np.linalg.norm(gyro.mean(a + offset + e, b + offset + e), axis=1) for e in SHIFTS]); one, all_ = np.ones(n), np.ones(n, bool); W = 1 / (1 + (s / SPEED) ** 2)
    m0, sh = best(S, x, one, all_); g = gyro.mean(a + offset + sh, b + offset + sh); ok = np.flatnonzero(np.isfinite(g[:, 0])); keep = all_.copy()
    if len(ok) >= 10:
        r, out = rotation_residuals(w[ok], g[ok]); o = np.argsort(-r); o = o[out[o]][:int(LEAVE * len(ok))]; keep[ok[o]] = False
    return {"M0": m0, "M1": best(S, x, one, keep)[0], "M2": best(S, x, W, all_)[0], "M3": best(S, x, W, keep)[0], "shift": sh, "pairs": n, "left": int((~keep).sum())}
def dumped(name):
    d = lab.load(name); cam = Camera(d["camera"]); P = d["poses"]; R = np.array([p["R_ct"] for p in P]); t = np.array([p["t"] for p in P])
    return Recording(name, cam, d["frame_dt"], t, R, np.array([covariance(cam, r, np.array(p["p_tc"]), p["X"]) for r, p in zip(R, P)]) if P else None, np.array(d["imu"]), P)
def simulated(kind, n, turning=1., seconds=120):  # the camera's own axes; every seed another motion, sums of strokes whose periods do not fit into each other
    rng = seed(kind, n, turning); board = lab.load("rig1"); cam = Camera(board["camera"]); X = np.array(next(p["X"] for p in board["poses"] if len(p["ids"]) == 144)); X = X - (X.max(0) + X.min(0)) / 2
    T = rng.uniform(.7, 1.7, (6, 3)); T[3:] *= 2; A = np.radians([6, 6, 13, 0, 0, 0])[:, None] * rng.dirichlet([2, 2, 2], 6); A[3:] = np.array([.05, .05, .1])[:, None] * rng.dirichlet([2, 2, 2], 3); f = rng.uniform(0, 2 * np.pi, (6, 3)); z = 1.9 if kind == "whole" else 1.5; slow = rng.uniform(0, 6, 2)
    def motion(t):
        q = np.einsum("ij,ijn->in", A, np.sin(2 * np.pi * t / T[:, :, None] + f[:, :, None])) * turning; aim = np.radians([[13], [9]]) * (np.stack([np.sin(2 * np.pi * t / 23.7 + slow[0]), np.sin(2 * np.pi * t / 31.3 + slow[1])]) if kind == "cut" else np.zeros((2, len(t)))) * turning
        return Rot.from_euler("yxz", np.c_[q[0] + aim[0], q[1] + aim[1], q[2]]), q[3:].T
    ti = np.arange(0, seconds, .01); h = 1e-3; R_ci = Rot.from_euler("xyz", [92, 3, 88], degrees=True); w = (motion(ti - h)[0].inv() * motion(ti + h)[0]).as_rotvec() / (2 * h); G = R_ci.inv().apply(w) + rng.normal(0, .002, (len(ti), 3)) + [.001, -.001, .001]
    tc = np.arange(.5, seconds - .5, .05); Q, p = motion(tc); lim = np.array(cam.size) - 8; O = []
    for k in range(len(tc)):  # board -> camera; whole tags only, at least four, as many as the program keeps at the least
        r = Q[k].inv().as_matrix(); V = (X + [0, 0, z] - p[k]) @ r.T; x = cam.project(V)[0]; ok = ((x > 8) & (x < lim)).all(1) & (np.hypot(V[:, 0], V[:, 1]) / V[:, 2] < .55); ok = np.repeat(ok.reshape(-1, 4).all(1), 4)
        if ok.sum() < 16: continue
        o = x[ok] + rng.normal(0, .3, (ok.sum(), 2)); s = cam.pose(X[ok], o)
        if s: O.append((tc[k] - .012, s[0], s[1], X[ok], o))
    return Recording(f"{kind}:{n}" + (" still" if turning < 1 else ""), cam, .05, np.array([o[0] for o in O]), np.array([o[1] for o in O]), np.array([covariance(cam, *o[1:4]) for o in O]), np.c_[ti, G], [dict(X=o[3], px=o[4]) for o in O])
def get(name): return simulated(*(lambda k, n: (k, int(n)))(*name.split(":"))) if ":" in name else dumped(name)
def spoil(r, k, lo, hi, rng):  # the attitude of pictures k turned about a random axis
    R = r.R.copy(); u = rng.normal(size=(len(k), 3)); u /= np.linalg.norm(u, axis=1)[:, None]; R[k] = Rot.from_rotvec(u * np.radians(rng.uniform(lo, hi, len(k)))[:, None]).as_matrix() @ R[k]; return R
def excitation(P, r, o):  # the other mandatory check: turning in the smallest direction
    g = r.mean(P[0] + o, P[1] + o); g = g[np.isfinite(g[:, 0])]; return float(np.sqrt(np.linalg.eigvalsh(np.cov(g.T, bias=True))[0]))
def swap(r, k, rng):  # KI-36: one tag read with the number of another
    X = np.array(r.poses[k]["X"], float); n = len(X) // 4; i, j = rng.choice(n, 2, False); X[4 * i:4 * i + 4] = X[4 * j:4 * j + 4]; return r.cam.pose(X, r.poses[k]["px"])
def one(a):  # everything for one recording
    name, other = a; r, q, rng = get(name), get(other), seed("bad", name); P = r.pairs(); n = len(r.t); m = measure(r, P); sh = m["shift"]; out = {"name": name, "pictures": n, "corners, median": int(np.median([len(p["X"]) for p in r.poses])), "good": m, "turning": excitation(P, r, sh), "must fail": {}, "look": {}}
    F, L = out["must fail"], out["look"]
    F["F1 other gyro (" + other + ")"] = measure(r, (P[0] - r.t[0] + q.T[0] + .5, P[1] - r.t[0] + q.T[0] + .5, *P[2:]), gyro=q)
    for e in (.3, 1, 3): F[f"F2 beside by {e} s"] = measure(r, P, sh + e)
    jump = lambda e: measure(r, (P[0] + e * (P[0] > np.median(P[0])), P[1] + e * (P[0] > np.median(P[0])), *P[2:]))
    for e in (.1, .2): F[f"F3 jump {e} s"] = jump(e)
    quiet = min(((excitation([p[(P[0] >= s) & (P[1] <= s + 10)] for p in P], r, sh), s) for s in np.arange(P[0][0], P[1][-1] - 10, 1) if ((P[0] >= s) & (P[1] <= s + 10)).sum() >= 50), default=(9, 0))
    if quiet[0] < .2: k = (P[0] >= quiet[1]) & (P[1] <= quiet[1] + 10); F[f"F4 quietest 10 s ({quiet[0]:.2f} rad/s)"] = measure(r, [p[k] for p in P])
    else: L[f"F4 not applicable, quietest 10 s turn {quiet[0]:.2f} rad/s"] = None
    if ":" in name:
        kind, i = name.split(":"); v = simulated(kind, int(i), .05); Q = v.pairs(); F[f"F4 held nearly still ({excitation(Q, v, .012):.3f} rad/s)"] = measure(v, Q)
    some = lambda f: r.pairs(spoil(r, rng.choice(n, max(1, round(f * n)), False), 10, 60, rng)); F["F5 10 % wrong poses"] = measure(r, some(.1))
    for f in (.001, .0025, .005, .01, .02, .05): L[f"{100 * f:g} % wrong poses"] = measure(r, some(f))
    one30 = [measure(r, r.pairs(spoil(r, [k], 30, 30, rng))) for k in rng.choice(np.arange(1, n - 1), 21, False)]; L["one picture turned 30 deg (middle of 21 draws)"] = {k: float(np.median([o[k] for o in one30])) for k in one30[0]}
    for e in (5, 10, 20, 50, 100, 200, 300): L[f"jump {e} ms"] = jump(e / 1e3); L[f"beside by 100+{e} ms"] = measure(r, P, sh + .1 + e / 1e3)
    axis = Rot.from_matrix(r.R); g = r.mean(P[0] + sh, P[1] + sh); u = np.linalg.eigh(np.cov(g[np.isfinite(g[:, 0])].T))[1][:, 2]; k = np.abs(g @ u) >= .98 * np.linalg.norm(g, axis=1)
    if k.sum() >= 50: L[f"one axis only, {k.sum()} pairs (other check reads {np.sqrt(max(0, np.linalg.eigvalsh(np.cov(g[k].T, bias=True))[0])):.3f} rad/s)"] = measure(r, [p[k] for p in P])
    for f in (0, .1):
        K = rng.choice(n, max(1, round(f * n)), False); R, C, on = r.R.copy(), r.C.copy(), np.ones(n, bool)
        for i in K:
            s = swap(r, i, rng) if len(r.poses[i]["X"]) >= 8 else None
            if s: R[i] = s[0]
            else: on[i] = False
        L[f"KI-36 in {len(K)} pictures, the 3 px gate takes out {(~on).sum()}"] = measure(r, r.pairs(R[on], C[on], r.t[on]))
    return out
line = lambda m: "  ".join(f"{m[k]:6.3f}" for k in MEASURES)
def limit(rows, k, L=.9): return max([L] + [np.floor(100 * m[k] + 1e-9) / 100 + .01 for r in rows for m in r["must fail"].values() if m["M0"] < .9 and np.isfinite(m[k])])
if __name__ == "__main__":
    cv2.setNumThreads(1)
    if sys.argv[1] == "check":
        for n in sys.argv[2:]: m = measure(dumped(n)); print(n, "here", round(m["M0"], 5), round(m["shift"], 5), "| the program", {k: round(v, 5) for k, v in lab.solve(n, threads=4)["linear"].items() if k in ("correlation", "shift_s")})
    elif sys.argv[1] == "rig":
        for n in sys.argv[2:]: m = measure(dumped(n)); print(f"{n:10s} {line(m)}   {m['pairs']} pairs, {m['left']} left out", flush=True)
    else:
        N = SETS[sys.argv[2]]; real, sim = [n for n in N if ":" not in n], [n for n in N if ":" in n]; J = [(n, g[(i + 1) % len(g)]) for g in (real, sim) for i, n in enumerate(g)]
        with ProcessPoolExecutor(8) as ex: rows = list(ex.map(one, J))
        json.dump(rows, open(f"build/steps/measures_{sys.argv[2]}.json", "w")); print(f"{'':62s} {'      '.join(MEASURES)}")
        for r in rows:
            print(f"\n{r['name']}: {r['pictures']} pictures, {r['corners, median']} corners in the middle, turning {r['turning']:.2f} rad/s\n  {'as it is':60s} {line(r['good'])}")
            for t in ("must fail", "look"): print(f"  -- {t}"); [print(f"  {k:60s} {line(m) if m else ''}") for k, m in r[t].items()]
        print("\nthe limit by the rule, from this set:", {k: round(limit(rows, k), 2) for k in MEASURES})
