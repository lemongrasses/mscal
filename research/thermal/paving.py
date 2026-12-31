"""Research only (docs/evidence/thermal_intrinsics_plan.md), way B: the focal length from the point where the paving lines meet, as the heading changes. Way C: from two such points in one picture.
usage: paving.py real <file> <k1> | made <file> <seed> [name=value ...]"""
import sys, os, json, numpy as np; sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from multiprocessing import Pool
from turning import *

def meeting(a, k1f2, c=C0, xs=np.arange(-140, 301, 4.), ys=np.arange(44, 76, 4.)):
    """The point where the lines on the ground meet: seen from there every line has its own direction, so the brightness, averaged along each direction, varies most. k1f2: k1 / f2, all of the lens that straight lines need.
    -> x, y, how much stronger the best is than the usual, the picture's own scatter of the score"""
    h, w = a.shape; v, u = np.mgrid[78:h - 2, 3:w - 3]; g = gaussian_filter(a, (.5, 0)); g = g - gaussian_filter(g, (0, 4)); s = np.sqrt(gaussian_filter(g * g, 12)) + 2; g = np.clip(g / s, -3, 3)[78:h - 2, 3:w - 3].ravel(); d = np.c_[u.ravel(), v.ravel()] - c; r = np.linalg.norm(d, axis=1); q = r.copy()
    for _ in range(12): q = np.clip(q - (q * (1 + k1f2 * q * q) - r) / np.maximum(1 + 3 * k1f2 * q * q, .2), 0, 5 * 150)
    ok = 1 + 3 * k1f2 * q * q > .15; d, q, r, g = d[ok], q[ok], r[ok], g[ok]  # past the fold a pixel has no direction
    U = c + d * (q / np.maximum(r, 1e-9))[:, None]
    def score(x, y): e = np.degrees(np.arctan2(U[:, 0] - x, U[:, 1] - y)); b = ((e % 180) / .7).astype(int); n = np.bincount(b, minlength=260); m = np.bincount(b, g, 260); k = n > 12; return ((m[k]**2 / n[k]).sum() / k.sum())  # 1 if there is nothing but noise
    M = np.array([[score(x, y) for x in xs] for y in ys]); j, i = np.unravel_index(M.argmax(), M.shape); x, y = xs[i], ys[j]; m = M.max(); st = 2.
    while st > .2:
        T = [(score(x + p * st, y + o * st), x + p * st, y + o * st) for p in (-1, 0, 1) for o in (-1, 0, 1)]; T.sort(); 
        if T[-1][0] <= m + 1e-12: st /= 2
        else: m, x, y = T[-1]
    far = np.abs(xs - x) > 40; return x, y, m, float(m / np.median(M)), float(m / M[:, far].max())

def cam_yaw(path, t): m = path.att(t).as_matrix(); return np.unwrap(np.arctan2(m[:, 1, 0], m[:, 0, 0]))
def collect(im, t, path, k1f2, c=C0, every=3):
    w = np.abs(np.degrees(path.rate(t))); a, _ = cleaned(im, t, w > 8); still = np.linalg.norm(path.speed(t), axis=1) < .1; B = np.cumsum(np.r_[0, (np.diff(still.astype(int)) != 0) | (np.diff(t) > .4)]); use = []
    for b in np.unique(B):
        k = np.where(B == b)[0]
        if still[k[0]]:
            if len(k) > 20: use.append((k[len(k) // 2], a[k].mean(0), len(k)))  # one picture for a whole still stretch
        else: use += [(i, a[i], 1) for i in k[::every]]
    with Pool(4) as P: M = P.starmap(meeting, [(p, k1f2, c) for _, p, _ in use], 8)
    return np.array([(t[i], *m, n) for (i, _, n), m in zip(use, M)])

def heading_fit(O, path, c, say=print, sd=2.5, drift=1.):
    """x = c + f tan(heading - direction of the paving), the paving's two families 90 deg apart; the direction may drift slowly (gyro): one value in 60 s, tied to the next by `drift` deg. -> f, time offset, rest"""
    t = O[:, 0]; kn = np.arange(t.min(), t.max() + 60, 60.); best = None
    def split(p, tau): psi = np.interp(t + tau, TT, YY); e = psi - np.interp(t, kn, p); return e - np.round(e / (np.pi / 2)) * np.pi / 2
    TT = np.arange(t.min() - 1, t.max() + 1, .01); YY = cam_yaw(path, TT)
    def rest_of(v): e = split(v[3:], v[1] / 20); x = c[0] - v[0] * 50 * np.tan(np.clip(e, -1.2, 1.2)) + v[2] * 0; return np.r_[(O[:, 1] - x) / sd * np.sqrt(np.minimum(O[:, 6] ** .0, 1)), np.diff(v[3:]) / np.radians(drift)]
    for f in (90, 130, 180, 250):
        for p0 in np.radians(np.arange(0, 90, 7.5)):
            v = np.r_[f / 50, 0, 0, np.full(len(kn), p0)]; q = np.log1p(rest_of(v)[:len(t)]**2 / 4).sum()
            if best is None or q < best[0]: best = (q, v)
    R = []
    for f in (90, 130, 180, 250):
        L = sorted(((np.log1p(rest_of(np.r_[f / 50, 0, 0, np.full(len(kn), p)])[:len(t)]**2 / 4).sum(), p) for p in np.radians(np.arange(0, 90, 3.))))[:3]
        for _, p in L: s = least_squares(rest_of, np.r_[f / 50, 0, 0, np.full(len(kn), p)], loss="cauchy", f_scale=1.5, max_nfev=80); R.append((s.cost, s.x))
    s = min(R, key=lambda q: q[0])[1]; r = rest_of(s)[:len(t)] * sd; e = np.degrees(split(s[3:], s[1] / 20)); return s[0] * 50, s[1] / 20, r, e

def chosen(O): return O[(O[:, 4] > 3) & (O[:, 5] > 1.12) & (O[:, 1] > -100) & (O[:, 1] < 260) & (O[:, 2] > 45) & (O[:, 2] < 75)]
def way_b(im, t, path, k1, say=print, f0=150., c=C0):
    F = []
    for s0 in (110., 150., 200.):  # a few pictures are enough to choose the start: the one that explains most
        O = collect(im, t, path, k1 / s0**2, c, 12); Q = chosen(O)
        if len(Q) > 12: f, _, r, _ = heading_fit(Q, path, c); F.append(((np.abs(r) < 4).sum(), f))
    if not F: say("   too few pictures with lines that meet: no result"); return dict(f=np.nan)
    f0 = max(F)[1]
    for it in range(4):  # the lens's bend is k1 / f2: with f found, once more
        O = collect(im, t, path, k1 / f0**2, c); Q = chosen(O); f, tau, r, e = heading_fit(Q, path, c); say(f"   k1 {k1:+.2f} given f {f0:.0f}: {len(Q)} of {len(O)} pictures, f {f:.1f}, {100 * (np.abs(r) < 6).mean():.0f} % within 6 px, time {1e3 * tau:.0f} ms, middle row of the meeting point {np.median(Q[:, 2]):.1f}, headings used {np.percentile(e, [5, 50, 95]).round(0)}")
        if abs(f / f0 - 1) < .01: break
        f0 = f
    g = np.abs(r) < 6; b = (Q[:, 0] // 15).astype(int); u = [q for q in np.unique(b) if ((b == q) & g).sum() > 8]; J = np.array([heading_fit(Q[b != q], path, c)[0] for q in u]) if len(u) > 3 else np.array([f, np.nan]); n = len(J); se = float(np.sqrt((n - 1) / n * ((J - J.mean())**2).sum())); say(f"   f {f:.1f} +- {se:.1f} ({n} blocks)"); return dict(f=f, f_block=se, k1=k1, fit=float(g.mean()), pictures=len(Q), row=float(np.median(Q[g, 2])))

def floor(z, path, seed, f=150., k1=-.2, height=.6, tile=.12, pattern=12., noise=8., tau=.03, middle=(5., -4.), blur=.7, tilt=0., direction=.4, line=90.):  # invented ground: tiles with bright joints, blotches, and a wall with vertical edges behind it
    g = np.random.default_rng(seed); h, w = 120, 160; c = C0 + middle; v, u = np.mgrid[0:h, 0:w]; R = rays(np.c_[u.ravel(), v.ravel()].astype(float), f, k1, c) @ (Ro.from_rotvec([tilt + .02, -.03, .015]).as_matrix() @ CAM); t = z["t"]; tt = np.arange(path.t[0], path.t[-1], .01); pos = np.cumsum(path.att(tt).apply(path.speed(tt)) * .01, 0); F = pattern * (.8 * g.standard_normal((1, w)) + .6 * g.standard_normal((h, w))); im = np.zeros((len(t), h, w), np.float32); Z = gaussian_filter(g.standard_normal((512, 512)), 3, mode="wrap") * 10 * 15; W = gaussian_filter(g.standard_normal(3600), 6, mode="wrap") * 300; co, si = np.cos(direction), np.sin(direction)
    for i in range(len(t)):
        d = path.att(np.array([t[i] + tau])).apply(R); p = np.array([np.interp(t[i] + tau, tt, pos[:, j]) for j in range(3)]); down = d[:, 2] > .012; s = height / np.maximum(d[:, 2], .012); X, Y = p[0] + d[:, 0] * s, p[1] + d[:, 1] * s; A, B = (X * co + Y * si) / tile, (-X * si + Y * co) / tile; foot = np.maximum(s * np.linalg.norm(d, axis=1) / f / tile, .02); soft = lambda q, a: np.minimum(.12 / np.maximum(a, .12), 1) * np.exp(-.5 * ((q - np.round(q)) / np.maximum(.1, a * .4))**2) * (a < .8)
        fa = s / f / tile; val = line * (soft(A, fa) + .3 * soft(B, fa)) + 70 * ((A % 24 < 2) | (B % 24 < 2)) + map_coordinates(Z, [(A * 9) % 512, (B * 9) % 512], order=1, mode="wrap") * np.minimum(1, .05 / fa) - 20; wall = 60 + W[((np.arctan2(d[:, 1], d[:, 0]) % (2 * np.pi)) * 1800 / np.pi).astype(int) % 3600]; im[i] = gaussian_filter(np.where(down, val, wall).reshape(h, w), blur) + F + g.normal(0, noise, (h, w))
    return np.clip(29000 + im, 0, 65535).astype(np.uint16)

if __name__ == "__main__":
    z = dict(np.load(sys.argv[2])); path = Path(z); t = z["t"]
    if sys.argv[1] == "real": print(sys.argv[2].split("/")[-1]); print(json.dumps(way_b(z["im"], t, path, float(sys.argv[3])), default=float))
    else: kw = {a.split("=")[0]: float(a.split("=")[1]) for a in sys.argv[4:]}; f, k1 = kw.get("f", 150.), kw.get("k1", -.2); im = floor(z, path, int(sys.argv[3]), **{k: v for k, v in kw.items() if k not in ("gyro", "bias")}); path = faulty(z, **kw); print("made", sys.argv[3], kw, "true f", f); o = way_b(im, t, path, k1); print(f"  OFF: {100 * (o['f'] / f - 1):+.1f} %")
