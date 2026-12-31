"""Research only (docs/evidence/bend_place_rule.md): one common lens and TWO bends of the checkerboard, for two halves of the pictures with like tilts. Does what looks like a bend go with the board, or with the place in the picture (or the distance)?
usage: place.py size <recording>                what each made-up fault must be to look like the bend found
       place.py least <recording>               added after the rule: the same with the least misfit left over
       place.py made <recording> <place|distance>  ten draws of each fault, the answer is known
       place.py real <recording or run folder> <place|distance>        (OWN_CALIB set)"""
import os, sys; sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from bend import *
L_ = sys.modules["lens"]; one = L_.moves; YES, NO, SURE = .25, .15, .15; BINS = list(range(0, 61, 5)) + [90]
s_, t_ = GRID.T; Q_ = np.stack([s_**2, s_ * t_ * .879, t_**2 * .879**2], 1); P_ = np.c_[np.ones(81), GRID]; Q_ = Q_ - P_ @ np.linalg.lstsq(P_, Q_, rcond=None)[0]; M = Q_.T @ Q_ / 81
size = lambda d: float(np.sqrt(d @ M @ d))  # of a bend, over the board, tilt taken off [mm]

def two(q, g):  # g: per picture, which half. -> bends (2 x 3), their covariance, lens, misfit px
    w = np.repeat(g, q.n).astype(float)[:, None, None]
    def both(X): D = one(X); return np.concatenate([D * (1 - w), D * w], 2)
    L_.moves = both; cols = [6, 7, 8, 17, 18, 19]
    try: o, s, C, _, it = solve(q, F4, cols, at=np.zeros(22), size=1e9, most=80)
    finally: L_.moves = one
    o.X = q.X + both(q.X) @ s; return s[cols].reshape(2, 3), C[8:, 8:], o.cam, float(np.sqrt((rows(o, o.cam)[0]**2).mean())), it
def verdict(b, C):
    J = np.c_[-np.eye(3), np.eye(3)]; e = [float(np.sqrt(np.trace(M @ C[i:i + 3, i:i + 3]))) for i in (0, 3)]; d = size(b[1] - b[0])
    return "open" if max(e) > SURE else "different" if d >= YES else "alike" if d <= NO else "open", d, e, float(np.sqrt(np.trace(M @ J @ C @ J.T)))

def middle(r): c = r.X[:r.n[0]].mean(0); return np.einsum("nij,nj->ni", r.R, c - r.p)
def halves(r, by, wh=(1920, 1200)):  # which pictures, and which half each is in: split at the median, then the larger of each pair of tilt bins thinned evenly in time
    Y = middle(r); v = np.linalg.norm(project(r.cam, Y) - np.array(wh) / 2, axis=1) if by == "place" else np.linalg.norm(Y, axis=1); g = v > np.median(v); b = np.digitize(tilt(r), BINS); K = []
    for i in np.unique(b):
        a = [np.where((b == i) & (g == h))[0] for h in (False, True)]; m = min(map(len, a))
        if m: K += [x[np.linspace(0, len(x) - 1, m).round().astype(int)] for x in a]
    k = np.sort(np.concatenate(K)); return k, g[k], v

def board(where):  # one bend solved, the worst fitting pictures left out as the program does, solved again
    r = with_held_out(where) if os.path.isdir(where) else poses(Rec(where), 4); r.cam = r.cam.copy(); r.cam[8] = 0; X = as_measured(r.X, SIDES["checker"]); r.p = r.p + X.mean(0) - r.X.mean(0); r.X = X; return poses(r, 6)
def start(where):
    r = board(where); q, s, _, _ = fit(fit(r)[0], Z); q, s, C, _ = fit(part(q, keep(q, s)), Z, s); return q, s

# ---- faults, each a list of unit effects in px on every corner; flat board, the recording's poses and lens
def cam_points(q, X=None): k = np.repeat(np.arange(len(q.n)), q.n); return np.einsum("nij,nj->ni", q.R[k], (q.X if X is None else X) - q.p[k])
def faults(q):
    Y = cam_points(q); a, b = Y[:, 0] / Y[:, 2], Y[:, 1] / Y[:, 2]; rr = a * a + b * b; f = q.cam[:2].mean(); u = project(q.cam, Y); o = np.zeros_like(a); x = lambda v: f * np.stack([v, o], 1); y = lambda v: f * np.stack([o, v], 1)
    F = {"a askew": [x(rr), y(rr), x(rr**2), y(rr**2), x(a * a), x(a * b), y(a * b), y(b * b)]}
    F["a2 any smooth lens error"] = [g(a**i * b**(n - i)) for n in (2, 3, 4) for i in range(n + 1) for g in (x, y)]
    F["b not one point"] = [project(q.cam, Y - np.stack([o, o, 1e-3 * v], 1)) - u for v in (rr, rr**2)]  # mm at 45 degrees
    F["c distortion by distance"] = [np.stack([a, b], 1) * (f * v * (1 / Y[:, 2] - .5))[:, None] for v in (rr, rr**2)]
    # the window: pulled along the change of scale over the window. half: the program's, 0.4 of the smallest spacing, 2 to 11 px
    U = u.reshape(-1, 8, 9, 2); sp = np.minimum(np.linalg.norm(np.diff(U, axis=2), axis=3).min((1, 2)), np.linalg.norm(np.diff(U, axis=1), axis=3).min((1, 2))); h = np.repeat(np.clip((.4 * sp).astype(int), 2, 11), 72)
    n = np.repeat(q.R[:, :, 2], q.n, 0); d = (n * Y).sum(1); G = -1.5 * n[:, :2] / (f * d[:, None]) * Y[:, 2:3]; F["e window"] = [G * (h * h)[:, None]]  # 1/depth is linear in the picture; d log(scale)/d px
    m, H = edge(q.X); s, t = ((q.X - m) / H)[:, :2].T; F["f uneven print"] = [project(q.cam, cam_points(q, q.X + 1e-3 * np.stack([v, o, o] if i == 0 else [o, v, o], 1))) - u for i in (0, 1) for v in (s**3, s * s * t, s * t * t, t**3)]
    D = one(q.X); F["g a real bend"] = [project(q.cam, cam_points(q, q.X + D[:, :, c])) - u for c in Z]; return u, F
def with_px(q, px): o = copy.copy(q); o.px = px + np.random.default_rng(3).normal(0, 1e-6, px.shape); return o  # a millionth of a pixel: a misfit of exactly 0 gives a picture no weight and the solve stops
def least(q, s):  # added AFTER the rule was closed: of each fault not the smallest mix but the one that leaves the least misfit while its bend is within 0.25 mm of the one found, by the linear answer; then solved with it
    found = s[6:9]; p = part(q, np.arange(0, len(q.n), 4)); u, F = faults(p); eps = .2
    def go(px): o, z, _, it = fit(with_px(p, px), Z); return z[6:9], rows(shaped(o, z), o.cam)[0].ravel(), o.cam[:2].mean(), it
    for name, E in F.items():
        W = [np.sqrt((e**2).mean()) for e in E]; E = [e / w for e, w in zip(E, W)]; G = [(go(u + eps * e), go(u - eps * e)) for e in E]; R = np.stack([(a[0] - b[0]) / 2 / eps for a, b in G], 1); K = np.stack([(a[1] - b[1]) / 2 / eps for a, b in G], 1); B = np.stack([e.ravel() for e in E], 1)
        for reg in (1e-4, 1e-6, 1e-8):  # how much a large fault itself counts against the misfit it leaves; large faults leave the range where the linear answer holds
            N = K.T @ K / len(K) + reg * B.T @ B / len(B) + 1e-12 * np.eye(len(E)); lo, hi = -12., 12.
            for _ in range(60):  # as little weight on the bend as still brings it within the rule's 0.25 mm
                w = (lo + hi) / 2; a = np.linalg.solve(N + 10**w * R.T @ M @ R, 10**w * R.T @ M @ found); lo, hi = (lo, w) if size(R @ a - found) <= .249 else (w, hi)
            a = np.linalg.solve(N + 10**hi * R.T @ M @ R, 10**hi * R.T @ M @ found); o_ = size(R @ a - found); lin = f"  {name:26s} {reg:.0e}: linear {(R @ a).round(2)} off by {o_:.2f} mm leaves {np.sqrt(((K @ a)**2).mean()):.3f} px; the fault is {np.sqrt(((B @ a)**2).mean()):.2f} px"
            try: got, left, f, it = go(u + (B @ a).reshape(u.shape))
            except np.linalg.LinAlgError: print(lin + "; SOLVE BROKE DOWN", flush=True); continue
            print(lin + f"; solved {got.round(2)} off by {size(got - found):.2f} mm leaves {np.sqrt((left**2).mean()):.3f} px, f {f - p.cam[:2].mean():+.1f}, rounds {it}", flush=True)
def sized(q, s):  # for each fault the smallest one (px, root mean square) that gives the bend found; then solved once at that size: its bend and what it leaves over
    found = s[6:9]; p = part(q, np.arange(0, len(q.n), 4)); u, F = faults(p); L = np.linalg.cholesky(M); out = {}
    for name, E in F.items():
        W = np.array([np.sqrt((e**2).mean()) for e in E]); E = [e / w for e, w in zip(E, W)]; eps = .2; R = np.stack([(fit(with_px(p, u + eps * e), Z)[1][6:9] - fit(with_px(p, u - eps * e), Z)[1][6:9]) / 2 / eps for e in E], 1); B = np.stack([e.ravel() for e in E], 1); N = np.linalg.cholesky(B.T @ B / len(B) + 1e-6 * np.eye(len(E)))
        a = np.linalg.solve(N.T, np.linalg.pinv(L.T @ R @ np.linalg.inv(N.T), rcond=1e-3) @ (L.T @ found)); o, z, _, _ = fit(with_px(p, u + (B @ a).reshape(u.shape)), Z); got = z[6:9]; out[name] = (a / W, got, size(got - found), float(np.sqrt(((B @ a)**2).mean())), float(np.sqrt((rows(shaped(o, z), o.cam)[0]**2).mean())))
    return out

if __name__ == "__main__":
    what, where = sys.argv[1:3]
    if what == "test":  # two different bends put in, no noise
        r = board(where); k, g, _ = halves(r, "place"); p = part(r, k); w = np.repeat(g, p.n)[:, None]; D = one(p.X); A, B = np.zeros(11), np.zeros(11); A[6:9] = -1, .5, .8; B[6:9] = .4, 1.1, -.3
        px = project(p.cam, cam_points(p, p.X + np.where(w, D @ B, D @ A))); b, C, cam, m, it = two(with_px(p, px), g); print("put in", A[6:9], B[6:9], "found", b.round(4), f"f off by {cam[:2].mean() - p.cam[:2].mean():.4f} px, left {m:.6f} px, rounds {it}"); sys.exit()
    q, s = start(where); found = s[6:9]; print(f"{where}: {len(q.n)} pictures, one bend {found.round(2)}, size {size(found):.2f} mm, f {q.cam[:2].mean():.1f}, left over {np.sqrt((rows(shaped(q, s), q.cam)[0]**2).mean()):.3f} px", flush=True)
    if what == "least": least(q, s)
    elif what == "size":
        m = float(np.sqrt((rows(shaped(q, s), q.cam)[0]**2).mean()))
        for n, (a, got, off, px, rest) in sized(q, s).items(): print(f"  {n:26s} bend {got.round(2)} off by {off:.2f} mm, leaves {rest:.3f} px: {'LOOKS LIKE IT' if off <= .25 and rest <= m else 'cannot look like it'}; the fault is {px:.2f} px; numbers {np.array2string(a, precision=3)}", flush=True)
    else:
        by = sys.argv[3]; k, g, v = halves(q, by); p = part(q, k); print(f"  by {by}: {len(k)} pictures, median {np.median(v):.2f}, group medians {np.median(v[k][~g]):.2f} {np.median(v[k][g]):.2f}; tilts {np.histogram(tilt(p)[~g], BINS)[0]} {np.histogram(tilt(p)[g], BINS)[0]}; over 25 degrees {[(int((x > 25).sum()), round(float(np.median(x[x > 25])), 1)) if (x > 25).any() else 0 for x in (tilt(p)[~g], tilt(p)[g])]}", flush=True)
        say = lambda n, r: (lambda w: print(f"  {n:26s} {w[0]:9s} apart {w[1]:.2f} +- {w[3]:.2f} mm; near {r[0][0].round(2)} +- {w[2][0]:.2f}, far {r[0][1].round(2)} +- {w[2][1]:.2f}; f {r[2][:2].mean():.1f}, px {r[3]:.4f}", flush=True) or w[0])(verdict(*r[:2]))
        if what == "real": say("REAL", two(p, g)); sys.exit()
        A = sized(q, s); u, F = faults(p); left = rows(shaped(p, s), p.cam)[0]; B = ((p.t - p.t[0]) // 10).astype(int)  # noise: what the one-bend solve leaves over, each 10 s with a sign by chance
        for n, E in {"no fault": [], **F}.items():
            px = u + (sum(a * e for a, e in zip(A[n][0], E)) if E else 0); say(n + ", no noise", two(with_px(p, px), g)); V = []
            for i in range(10): sg = np.random.default_rng([i, 7]).choice([-1, 1], B.max() + 1)[B]; r = two(with_px(p, px + left.reshape(px.shape) * np.repeat(sg, p.n)[:, None]), g); V.append((verdict(*r[:2])[0], verdict(*r[:2])[1], max(verdict(*r[:2])[2])))
            print(f"  {n:26s} ten draws: " + ", ".join(f"{sum(x[0] == w for x in V)} {w}" for w in ("different", "alike", "open")) + f"; apart {np.median([x[1] for x in V]):.2f} ({min(x[1] for x in V):.2f} to {max(x[1] for x in V):.2f}), larger block error {np.median([x[2] for x in V]):.2f} mm", flush=True)
