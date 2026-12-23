"""Focal length with the corners' inward shift as an unknown. Plan and limits: docs/evidence/camera_focal_inwards.md.
usage: e53_focal.py still | control | real      (run records of the two calibrations in build/runs/new_intr, corners in build/research/dump)"""
import sys
from concurrent.futures import ProcessPoolExecutor
from lab import *
import cv2
cv2.setNumThreads(1); REC = ("170211", "165905"); CEN = 0.5 * (5 * .086 + .066)
def rows(P):  # one flat set of arrays; per corner: picture, tag, corner
    return dict(X=np.concatenate([p["X"] for p in P]), x=np.concatenate([p["x"] for p in P]), v=np.concatenate([np.full(len(p["ids"]), i) for i, p in enumerate(P)]), ids=np.concatenate([p["ids"] for p in P]))
SGN = np.array([[1., 1.], [-1, 1], [-1, -1], [1, -1]])  # inwards, along the board's x and y, for corners 0..3
def bend(X): q = (X[:, :2] - CEN) / CEN; return np.stack([q[:, 0] ** 2, q[:, 1] ** 2], 1)  # height at the edges for a unit: metres
def model(c, rv, tv, X, ids, s, h):
    X = X.copy(); b = bend(X); X[:, 2] += b @ h; K = np.array([[c[0], 0, c[2]], [0, c[1], c[3]], [0, 0, 1.]]); x, J = cv2.projectPoints(X, rv, tv, K, c[4:8]); x = x[:, 0]
    R = cv2.Rodrigues(rv)[0]; e = np.concatenate([X + 5e-4 * R0 for R0 in np.eye(3)[:2]]); y = cv2.projectPoints(e, rv, tv, K, c[4:8])[0][:, 0].reshape(2, -1, 2); d = y - x; d /= np.linalg.norm(d, axis=2, keepdims=True)
    ins = d[0] * SGN[ids % 4, :1] + d[1] * SGN[ids % 4, 1:]; z = (cv2.projectPoints(X + [0, 0, 5e-4], rv, tv, K, c[4:8])[0][:, 0] - x) / 5e-4
    return x + s * ins, J, ins, z[:, :, None] * b[:, None, :]
def solve(P, c, kind, iters=25, huber=1.0):
    """kind 0: plain, 1: inward shift, 2: shift and bend. Damped Gauss-Newton; pictures' poses eliminated."""
    c = np.array(c, float); s, h = 0.0, np.zeros(2); RV, TV = [p["rv"].copy() for p in P], [p["tv"].copy() for p in P]; ng = 8 + (kind > 0) + 2 * (kind > 1); lam = 1e-6
    def build(c, s, h, RV, TV, jac=True):
        cost, H, g, B = 0.0, np.zeros((ng, ng)), np.zeros(ng), []
        for p, rv, tv in zip(P, RV, TV):
            y, J, ins, hz = model(c, rv, tv, p["X"], p["ids"], s, h); e = y - p["x"]; n = np.linalg.norm(e, axis=1); w = np.minimum(1, huber * 1.5 / np.maximum(n, 1e-9)); cost += np.where(n < huber * 1.5, n * n, 2 * huber * 1.5 * n - (huber * 1.5) ** 2).sum()
            if not jac: continue
            q = np.repeat(np.sqrt(w), 2); Jp = J[:, :6] * q[:, None]; G = [J[:, 6:14]]
            if kind > 0: G.append(ins.reshape(-1, 1))
            if kind > 1: G.append(hz.reshape(-1, 2))
            Jg = np.concatenate(G, 1) * q[:, None]; r = e.reshape(-1) * q; A = np.linalg.inv(Jp.T @ Jp * (1 + lam)); W = Jg.T @ Jp; H += Jg.T @ Jg - W @ A @ W.T; g += Jg.T @ r - W @ A @ (Jp.T @ r); B.append((A, W, Jp.T @ r))
        return cost, H, g, B
    cost, H, g, B = build(c, s, h, RV, TV)
    for _ in range(iters):
        D = np.diag(H).copy(); d = -np.linalg.solve(H + lam * np.diag(D), g); c2 = c + d[:8]; s2 = s + (d[8] if kind > 0 else 0); h2 = h + (d[9:11] if kind > 1 else 0); R2, T2 = [], []
        for (A, W, r), rv, tv in zip(B, RV, TV): q = -A @ (r + W.T @ d); R2.append(rv + q[:3, None]); T2.append(tv + q[3:, None])
        new = build(c2, s2, h2, R2, T2)
        if new[0] < cost:
            done = cost - new[0] < 1e-7 * cost; c, s, h, RV, TV = c2, s2, h2, R2, T2; cost, H, g, B = new; lam = max(lam / 5, 1e-9)
            if done: break
        else:
            lam *= 20
            if lam > 1e6: break
    n = np.concatenate([np.linalg.norm(model(c, rv, tv, p["X"], p["ids"], s, h)[0] - p["x"], axis=1) for p, rv, tv in zip(P, RV, TV)])
    return dict(c=c, s=float(s), h=h, rms=float(np.sqrt((n ** 2).mean())), RV=RV, TV=TV)
def read(x):
    d = load("i" + x); k = d["camera"]["intrinsics"]; c = np.r_[k["fx"], k["fy"], k["cx"], k["cy"], d["camera"]["distortion"]["coefficients"]]; ft = np.array(d["frame_t"]); P = []
    for p in d["poses"]: R = np.array(p["R_ct"]); P.append(dict(X=np.array(p["X"], float), x=np.array(p["px"], float), ids=np.array(p["ids"]), rv=cv2.Rodrigues(R)[0], tv=(-R @ np.array(p["p_tc"])).reshape(3, 1), f=int(np.argmin(abs(ft - p["t"]))), t=p["t"]))
    run = json.load(open(f"{W}/build/runs/new_intr/{x}_file.json"))["run"]; s = run["selection"]; by = {p["f"]: p for p in P}
    return P, c, [by[i] for i in s["calibration_frames"] if i in by], [by[i] for i in s["calibration_frames"] + s["holdout_frames"] if i in by], run["result"]["intrinsics"]["fx"], len(s["calibration_frames"])
def movement(P):
    by = {p["f"]: p for p in P}; out = np.full(len(P), np.nan)
    for i, p in enumerate(P):
        v = []
        for q in (by.get(p["f"] - 1), by.get(p["f"] + 1)):
            if q is None or abs(q["t"] - p["t"]) > .08: continue
            _, a, b = np.intersect1d(p["ids"], q["ids"], return_indices=True)
            if len(a) >= 12: v.append(np.median(np.linalg.norm(p["x"][a] - q["x"][b], axis=1)))
        if v: out[i] = min(v)
    return out
def posture(p): R = cv2.Rodrigues(p["rv"])[0]; n = R[:, 2]; return np.degrees([np.arctan2(n[0], abs(n[2])), np.arctan2(n[1], abs(n[2]))]), float((R @ np.array([CEN, CEN, 0]) + p["tv"][:, 0])[2]), p["x"].mean(0)
def spread(P, n=70):  # like the program: pictures far apart in tilt, distance and place
    F = np.array([np.r_[a / 5, z / .15, m / 200] for a, z, m in map(posture, P)]); k = [0]; d = np.linalg.norm(F - F[0], axis=1)
    while len(k) < min(n, len(P)): j = int(d.argmax()); k.append(j); d = np.minimum(d, np.linalg.norm(F - F[j], axis=1))
    return k
def still(x):
    P, c, *_ = read(x); m = movement(P); big = np.array([len(p["ids"]) >= 48 for p in P]); ok = np.isfinite(m) & big; print(f"{x}: {len(P)} pictures, movement known {ok.sum()}; middle {np.median(m[ok]):.1f} px, still (up to 2) {(m[ok] <= 2).sum()}, moving (6 and more) {(m[ok] >= 6).sum()}")
    lim = 2.0
    if (ok & (m <= 2)).sum() < 40: lim = np.quantile(m[ok], .25); print(f"  too few still ones: the stillest quarter, up to {lim:.1f} px")
    A, B = np.flatnonzero(ok & (m <= lim)), np.flatnonzero(ok & (m >= 6)); f = {i: posture(P[i]) for i in np.r_[A, B]}; free = set(B); pairs = []
    for i in A[spread([P[i] for i in A], len(A))]:
        L = [(np.linalg.norm(f[i][0] - f[j][0]) / 5 + abs(np.log(f[i][1] / f[j][1])) / .15 + np.linalg.norm(f[i][2] - f[j][2]) / 300, j) for j in free if np.linalg.norm(f[i][0] - f[j][0]) <= 5 and abs(f[i][1] / f[j][1] - 1) <= .15]
        if L: j = min(L)[1]; free.discard(j); pairs.append((i, j))
        if len(pairs) == 70: break
    print(f"  pairs {len(pairs)}; tilt spread of the still ones {np.std([f[i][0] for i, _ in pairs], 0).round(1)}, of the moving {np.std([f[j][0] for _, j in pairs], 0).round(1)} deg")
    G = np.quantile(m[ok], [0, .2, .4, .6, .8, 1])
    for a, b in zip(G, G[1:]):
        I = np.flatnonzero(ok & (m >= a) & (m <= b)); I = I[np.linspace(0, len(I) - 1, 60).astype(int)]; s = np.median([one_shift(P[i], c) for i in I]); print(f"  movement {a:.1f} to {b:.1f} px: inwards {s:.2f} px")
    if len(pairs) < 30: print("  test 1 not possible"); return
    r = [solve([P[i] for i, _ in pairs], c, 0), solve([P[j] for _, j in pairs], c, 0)]; g = np.random.default_rng(1); D = []
    for _ in range(100): k = g.integers(0, len(pairs), len(pairs)); a, b = (solve([P[pairs[q][z]] for q in k], r[z]["c"], 0, 12)["c"][0] for z in (0, 1)); D.append(a - b)
    q = np.percentile(D, [2.5, 97.5]); print(f"  fx still {r[0]['c'][0]:.0f} (error {r[0]['rms']:.2f} px), moving {r[1]['c'][0]:.0f} ({r[1]['rms']:.2f}); difference {r[0]['c'][0] - r[1]['c'][0]:+.0f} px, 95 % range {q[0]:+.0f} to {q[1]:+.0f}", flush=True)
def one_shift(p, c):  # the shift of one picture, camera held
    rv, tv, s = p["rv"], p["tv"], 0.0
    for _ in range(5): y, J, ins, _ = model(c, rv, tv, p["X"], p["ids"], s, np.zeros(2)); A = np.c_[J[:, :6], ins.reshape(-1)]; d = np.linalg.lstsq(A, (p["x"] - y).reshape(-1), rcond=None)[0]; rv, tv, s = rv + d[:3, None], tv + d[3:6, None], s + d[6]
    return s
def linked(P, c):  # covariance of a tag's 8 errors with the shift taken out: chance only
    S = []
    for p in P:
        s = one_shift(p, c); rv, tv = p["rv"], p["tv"]
        for _ in range(3): y, J, *_ = model(c, rv, tv, p["X"], p["ids"], s, np.zeros(2)); d = np.linalg.lstsq(J[:, :6], (p["x"] - y).reshape(-1), rcond=None)[0]; rv, tv = rv + d[:3, None], tv + d[3:, None]
        e = p["x"] - model(c, rv, tv, p["X"], p["ids"], s, np.zeros(2))[0]
        for g in set(p["ids"] // 4):
            m = np.flatnonzero(p["ids"] // 4 == g)
            if len(m) == 4: v = e[m[np.argsort(p["ids"][m])]].reshape(-1); S.append(v) if abs(v).max() < 4 else None
    S = np.array(S) - np.mean(S, 0); return S.T @ S / len(S)
TRUE = np.array([2400., 2405, 945, 600, -.087, .27, 0, 0])
def draw(a):
    x, s, up, kind, seed = a; P = read(x)[3]; C = linked(P, read(x)[1]); L = np.linalg.cholesky(C + 1e-9 * np.eye(8)); g = np.random.default_rng(seed); Q = []; h = np.full(2, up / 2)  # up: how far the corners lie behind the middle, half of it across and half along
    for p in P:
        y = model(TRUE, p["rv"], p["tv"], p["X"], p["ids"], s, h)[0]; e = np.zeros_like(y)
        for t in set(p["ids"] // 4): m = np.flatnonzero(p["ids"] // 4 == t); e[m] = (L @ g.standard_normal(8)).reshape(4, 2)[p["ids"][m] % 4]
        Q.append(dict(p, x=y + e))
    r = solve(Q, TRUE, kind); return r["c"][0] - TRUE[0], r["s"] - s
def control(ex):
    for x in REC:
        for kind in (0, 1, 2):
            for up in (0.0, .004):
                for s in (0.0, .35, .7): D = np.array(list(ex.map(draw, [(x, s, up, kind, q) for q in range(20)]))); print(f"{x} M{kind} board {'flat' if up == 0 else 'middle 2 mm high'}, shift {s}: fx {D[:, 0].mean():+.1f} on average, 95 % within {np.percentile(abs(D[:, 0]), 95):.1f} px; shift {D[:, 1].mean():+.3f} px", flush=True)
def leave(a): x, kind, k = a; P, c, S, *_ = read(x); r = solve([p for i, p in enumerate(S) if i % 5 != k], c, kind); return r["c"][0], r["s"], *r["h"]
def real(ex):
    for x in REC:
        P, c, S, A, fx, n = read(x); t = [posture(p)[0] for p in S]; print(f"{x}: {len(S)} of the {n} pictures of the program's solve; tilt spread {np.std(t, 0).round(1)} deg; program fx {fx:.1f}")
        for kind in (0, 1, 2): r = solve(S, c, kind); F = np.array(list(ex.map(leave, [(x, kind, k) for k in range(5)]))); print(f"  M{kind}: fx {r['c'][0]:.1f} fy {r['c'][1]:.1f} (fifths left out: {F[:, 0].min():.0f} to {F[:, 0].max():.0f}), inwards {r['s']:.2f} px, edges behind the middle across/along {(1e3 * r['h']).round(1)} mm (sign as solved), error {r['rms']:.3f} px", flush=True)
if __name__ == "__main__":
    with ProcessPoolExecutor(8) as ex:
        if sys.argv[1] == "still": list(map(still, REC))
        if sys.argv[1] == "control": control(ex)
        if sys.argv[1] == "real": real(ex)
