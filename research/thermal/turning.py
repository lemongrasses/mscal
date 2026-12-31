"""Research only (docs/evidence/thermal_intrinsics_plan.md), way A: the focal length of a camera without a board, from points above the horizon followed while the platform turns, against the gyro.
Recording: .npz with t, im (n x h x w, 16 bit), imu (time, receive, gyro xyz, acc xyz), nav (time, receive, place, quaternion xyzw, velocity in the map, ...), all in s, m, rad. IMU axes: x forward, y right, z down.
usage: turning.py real <file> | made <file> <seed> [name=value ...]     made: the same movement in an invented scene, with a known answer"""
import sys, json, numpy as np, cv2
from scipy.spatial.transform import Rotation as Ro
from scipy.optimize import least_squares
from scipy.ndimage import gaussian_filter, map_coordinates
CAM = np.array([[0, 1, 0], [0, 0, 1], [1, 0, 0.]])  # IMU axes -> camera axes (x right, y down, z ahead) if the camera looks straight ahead

class Path:  # attitude by the gyro, speed by the navigation (map axes turned into the IMU's)
    def __init__(s, z):
        I = z["imu"]; s.t = I[:, 0]; still = np.linalg.norm(I[:, 2:5] - np.median(I[:, 2:5], 0), axis=1) < .02; w = I[:, 2:5].copy(); k = np.where(still)[0]; run = np.convolve(still, np.ones(400), "same") >= 399; k = np.where(run)[0]
        sec = (s.t[k] // 5).astype(int); u = np.unique(sec); tb = np.array([s.t[k][sec == q].mean() for q in u]); b = np.array([w[k][sec == q].mean(0) for q in u]); s.bias = lambda t: np.stack([np.interp(t, tb, b[:, j]) for j in range(3)], 1)  # from the still stretches, straight lines between
        w -= s.bias(s.t); s.w = w; q = [np.array([0, 0, 0, 1.])]; d = Ro.from_rotvec((w[1:] + w[:-1]) / 2 * np.diff(s.t)[:, None]).as_quat()
        for e in d: a = q[-1]; q.append(np.r_[a[3] * e[:3] + e[3] * a[:3] + np.cross(a[:3], e[:3]), a[3] * e[3] - a[:3] @ e[:3]])
        s.q = np.array(q); N = z["nav"]; v = Ro.from_quat(N[:, 5:9]).inv().apply(N[:, 9:12]); v[:, 2] = 0; s.tn, s.v = N[:, 0], np.stack([np.convolve(v[:, j], np.ones(19) / 19, "same") for j in range(3)], 1)
    def att(s, t): k = np.clip(np.searchsorted(s.t, t) - 1, 0, len(s.t) - 2); return Ro.from_quat(s.q[k]) * Ro.from_rotvec((s.w[k] + s.w[k + 1]) / 2 * (t - s.t[k])[:, None])
    def rate(s, t): return np.interp(t, s.t, np.convolve(s.w[:, 2], np.ones(26) / 26, "same"))
    def speed(s, t): return np.stack([np.interp(t, s.tn, s.v[:, j]) for j in range(3)], 1)

def stretches(t): return np.split(np.arange(len(t)), np.where(np.diff(t) > .4)[0] + 1)
def cleaned(im, t, turning, take=True):  # the sensor's fixed pattern off: what stands still in the picture while the camera turns, fine structure only
    a = im.astype(np.float32); a -= np.median(a, (1, 2), keepdims=True); amount = []
    for S in stretches(t):
        k = S[turning[S]]
        if len(k) >= 40 and take: h = np.stack([x - gaussian_filter(x, 2.5) for x in a[k]]); f = np.median(h, 0); a[S] -= f; amount.append(float(f.std()))
    return a, amount
def eight(x): s = gaussian_filter(x, 10); d = x - s; g = np.sqrt(gaussian_filter(d * d, 10)) + 2; return np.clip(128 + 45 * d / g, 0, 255).astype(np.uint8)

UP = 3
def follow(a, t, turning, rows=(4, 56), steps=2):
    """-> one line for every point followed over `steps` pictures: first and last picture, x y in both, contrast around it"""
    lk = dict(winSize=(27, 27), maxLevel=3, criteria=(3, 40, .003)); L = []; big = {}; h, w = a.shape[1:]
    def pic(i):
        if i not in big: big[i] = cv2.resize(eight(a[i]), None, fx=UP, fy=UP, interpolation=cv2.INTER_CUBIC)
        return big[i]
    mask = np.zeros((h * UP, w * UP), np.uint8); mask[rows[0] * UP:rows[1] * UP, 5 * UP:-5 * UP] = 255; gone = 0
    for S in stretches(t):
        for i in S[:-steps]:
            if not turning[i:i + steps + 1].all(): continue
            p = cv2.goodFeaturesToTrack(pic(i), 60, .03, 6 * UP, mask=mask, blockSize=13)
            if p is None: continue
            q = p; ok = np.ones(len(p), bool)
            for j in range(i, i + steps): q, s, _ = cv2.calcOpticalFlowPyrLK(pic(j), pic(j + 1), q, None, **lk); ok &= s[:, 0] > 0
            b = q
            for j in range(i + steps, i, -1): b, s, _ = cv2.calcOpticalFlowPyrLK(pic(j), pic(j - 1), b, None, **lk); ok &= s[:, 0] > 0
            P, Q, B = (x[:, 0] / UP - (UP - 1) / 2 / UP for x in (p, q, b)); ok &= np.linalg.norm(P - B, axis=1) < .25; ok &= (Q > 4).all(1) & (Q[:, 0] < w - 5) & (Q[:, 1] < h - 5)
            for x, y in zip(P[ok], Q[ok]): r, c = int(x[1]), int(x[0]); L.append((i, i + steps, *x, *y, a[i][max(0, r - 4):r + 5, max(0, c - 4):c + 5].std()))
            for j in [j for j in big if j < i]: del big[j]
    return np.array(L)

def rays(u, f, k1, c):  # picture -> direction; distortion as r (1 + k1 r2) in the plane at distance 1
    d = (u - c) / f; r = np.linalg.norm(d, axis=1); x = r.copy()
    for _ in range(12): x = np.clip(x - (x * (1 + k1 * x * x) - r) / np.maximum(1 + 3 * k1 * x * x, .2), 0, 5)
    return np.c_[d * (x / np.maximum(r, 1e-9))[:, None], np.ones(len(u))]
def pixels(P, f, k1, c): d = P[:, :2] / P[:, 2:]; return c + f * d * (1 + k1 * (d**2).sum(1))[:, None]
NEAR, NEAR_SD, SIG = .03, .03, .35  # one over the distance (1/m), and a point's own error (px)
def predicted(x, L, t, path, c, lever, rho):
    f, k1, tau, slow = x[0], x[1], x[5], x[6]; Rc = Ro.from_rotvec(x[2:5]).as_matrix() @ CAM; ti, tj = t[L[:, 0].astype(int)], t[L[:, 1].astype(int)]; a = path.att(ti + tau + slow * (L[:, 3] / 120 - .5)); b = path.att(tj + tau + slow * (L[:, 5] / 120 - .5)); m = path.att((ti + tj) / 2 + tau)
    move = m.apply(path.speed((ti + tj) / 2 + tau)) * (tj - ti)[:, None] + b.apply(np.tile(lever, (len(L), 1))) - a.apply(np.tile(lever, (len(L), 1))); r = rays(L[:, 2:4], f, k1, c) @ Rc; r /= np.linalg.norm(r, axis=1)[:, None]; return pixels(b.inv().apply(a.apply(r) - rho * move) @ Rc.T, f, k1, c)
def rest(x, L, t, path, c, lever):  # what no distance explains counts fully, the rest little
    p = predicted(x, L, t, path, c, lever, NEAR); g = (predicted(x, L, t, path, c, lever, NEAR + .01) - p) / .01 * NEAR_SD; e = L[:, 4:6] - p; n = np.linalg.norm(g, axis=1) + 1e-12; g = g / n[:, None]; a = (e * g).sum(1); s = np.sqrt(SIG**2 + n**2); return np.stack([a / s, (e[:, 1] * g[:, 0] - e[:, 0] * g[:, 1]) / SIG], 1)
X0 = np.array([150, -.1, 0, 0, 0, 0., 0.]); SC = np.array([50, .3, .1, .1, .1, .05, .05]); C0 = np.array([79.5, 59.5])
def fit(L, t, path, c=C0, lever=np.zeros(3), k1=None, start=None):
    free = [0] + ([1] if k1 is None else []) + [2, 3, 4, 5, 6]; x = (X0 if start is None else start).copy(); x[1] = x[1] if k1 is None else k1
    def go(v): y = x.copy(); y[free] = v * SC[free]; return rest(y, L, t, path, c, lever).ravel()
    lo = np.array([40, -2, -.6, -.6, -.6, -.2, -.13])[free] / SC[free]; hi = np.array([500, 1, .6, .6, .6, .2, .13])[free] / SC[free]; s = least_squares(go, x[free] / SC[free], bounds=(lo, hi), loss="cauchy", f_scale=1.5, max_nfev=60); y = x.copy(); y[free] = s.x * SC[free]; return y
def view(f, k1, c=C0, w=160): r = rays(np.array([[-.5, c[1]], [w - .5, c[1]]]), f, k1, c); return float(np.degrees(np.arctan(r[1, 0]) - np.arctan(r[0, 0])))

def whole(im, t, path, say=print, take=True, shares=True):
    turning = np.abs(np.degrees(path.rate(t))) > 8; a, amount = cleaned(im, t, turning, take); L = follow(a, t, turning); base = min((fit(L, t, path, start=np.r_[f, X0[1:]]) for f in (110., 180.)), key=lambda x: np.log1p(rest(x, L, t, path, C0, np.zeros(3))**2 / 2).sum()); r = rest(base, L, t, path, C0, np.zeros(3)); good = np.abs(r).max(1) < 4; o = dict(points=len(L), good=float(good.mean()), x=base.round(4).tolist(), f=base[0], k1=base[1], view=view(*base[:2]), pattern=amount, px=float(np.median(np.abs(r[good, 1]) * SIG)))
    say(f"  {len(L)} points, {100 * good.mean():.0f} % fit, middle rest {o['px']:.2f} px, pattern {np.round(amount, 1)}\n  f {base[0]:.1f} px, k1 {base[1]:.3f}, view across {o['view']:.1f} deg, camera to IMU {np.degrees(base[2:5]).round(1)} deg, time {1e3 * base[5]:.0f} ms, top to bottom {1e3 * base[6]:.0f} ms")
    if not shares: return o
    G = L[good]; ti = t[G[:, 0].astype(int)]; B = (ti // 15).astype(int); u = [q for q in np.unique(B) if (B == q).sum() > 150]; jack = [fit(G[B != q], t, path, start=base) for q in u]; n = len(u); J = np.array([[x[0], view(*x[:2]), x[1]] for x in jack]); se = np.sqrt((n - 1) / n * ((J - J.mean(0))**2).sum(0)); o.update(blocks=n, f_block=se[0], view_block=se[1], k1_block=se[2]); b2 = fit(G, t, path, start=base); o["f_good"] = b2[0]
    sh = {}
    for name, kw in (("middle x +8", dict(c=C0 + [8, 0])), ("middle x -8", dict(c=C0 - [8, 0])), ("middle y +8", dict(c=C0 + [0, 8])), ("middle y -8", dict(c=C0 - [0, 8])), ("lever +0.5", dict(lever=np.array([.5, 0, 0]))), ("lever -0.5", dict(lever=np.array([-.5, 0, 0]))), ("k1 = 0", dict(k1=0.)), ("k1 = -0.5", dict(k1=-.5))): y = fit(G, t, path, start=b2, **kw); sh[name] = (y[0] - b2[0], view(y[0], y[1], kw.get("c", C0)) - view(*b2[:2]), y[1])
    o["shares"] = sh; s = lambda j, names: np.sqrt(sum(max(abs(sh[a][j]), abs(sh[b][j]))**2 for a, b in names)); P = (("middle x +8", "middle x -8"), ("middle y +8", "middle y -8"), ("lever +0.5", "lever -0.5")); o["f_lens"], o["view_lens"] = s(0, P), s(1, P)
    say(f"  blocks ({n}): f +-{se[0]:.1f}, view +-{se[1]:.2f}, k1 +-{se[2]:.3f}; lens share f {o['f_lens']:.1f}, view {o['view_lens']:.2f}\n  moves: " + ", ".join(f"{k}: f {v[0]:+.1f} view {v[1]:+.1f}" for k, v in sh.items())); w = np.abs(np.degrees(path.rate(ti))); sp = np.linalg.norm(path.speed(ti), axis=1)
    for name, v in (("contrast", G[:, 6]), ("turn rate", w), ("row", G[:, 3]), ("speed", sp), ("left/right", path.rate(ti)), ("column", G[:, 2])):
        m = np.percentile(v, [0, 33, 67, 100]) if name != "left/right" else [-9, 0, 9]; T = [(fit(G[k], t, path, start=b2, k1=b2[1])[0], np.median(v[k])) for k in ((v >= m[j]) & (v <= m[j + 1]) for j in range(len(m) - 1)) if k.sum() > 200]; o["by " + name] = T; say(f"  by {name}: " + ", ".join(f"{q[1]:.2f}: {q[0]:.1f}" for q in T))
    return o

def faulty(z, bias=0., gyro=1., **_):  # the recording with a worse gyro about z: scale, and a bias that comes and goes (the still stretches would take off a constant one), deg/s
    y = dict(z); I = z["imu"].copy(); I[:, 4] = I[:, 4] * gyro + np.radians(bias) * np.sin(2 * np.pi * (I[:, 0] - I[0, 0]) / 40); y["imu"] = I; return Path(y)
def made(z, path, seed, f=150., k1=-.2, lever=.4, pattern=12., noise=8., tau=.03, slow=.02, middle=(5., -4.), blur=.7, smear=.02, bias=.0, gyro=1.):
    """An invented scene: a wall all around at distances from 6 to 80 m that change with direction, with texture of every size and vertical edges. The faults: see the arguments (px, m, s, hundredths of a kelvin)."""
    g = np.random.default_rng(seed); W, H = 3600, 1000; T = sum(gaussian_filter(g.standard_normal((H, W)), (s, s), mode="wrap") * s * a for s, a in ((3, 60), (8, 90), (25, 120))); B = np.zeros((H, W))
    for _ in range(140): x, y, a, b = g.integers(0, W), g.integers(0, H), g.integers(12, 120), g.integers(12, 200); B[y:y + b, x:min(W, x + a)] += g.normal(0, 70)
    T = (T + B).astype(np.float32); D = np.exp(gaussian_filter(g.standard_normal(W), 60, mode="wrap") * 14); D = np.clip(20 * D, 6, 80); t = z["t"]; n = len(t); c = C0 + middle; h, w = 120, 160; v, u = np.mgrid[0:h, 0:w]; R = rays(np.c_[u.ravel(), v.ravel()].astype(float), f, k1, c); Rc = Ro.from_rotvec([.02, -.03, .015]).as_matrix() @ CAM; R = R @ Rc; R /= np.linalg.norm(R, axis=1)[:, None]
    F = pattern * (.8 * g.standard_normal((1, w)) + .6 * g.standard_normal((h, w))); turn = np.abs(np.degrees(path.rate(t))) > 7; im = np.zeros((n, h, w), np.float32); tt = np.arange(path.t[0], path.t[-1], .01); vm = path.att(tt).apply(path.speed(tt)); pos = np.cumsum(vm * .01, 0)
    for i in np.where(turn)[0]:
        acc = 0
        for o in (-1, 0, 1):
            tr = np.repeat(t[i] + tau + slow * (np.arange(h) / 120 - .5), w) + o * smear / 2; a = path.att(tr); d = a.apply(R); p = np.stack([np.interp(tr, tt, pos[:, j]) for j in range(3)], 1); p = p - np.array([np.interp(round(t[i] / 6) * 6, tt, pos[:, j]) for j in range(3)]) + a.apply(np.tile([lever, 0, 0.], (h * w, 1)))  # the scene is set up anew every 6 s around the platform, so that it never drives through the wall
            az = np.arctan2(d[:, 1], d[:, 0]); s = 1.
            for _ in range(4): dist = np.interp(az % (2 * np.pi), np.linspace(0, 2 * np.pi, W, endpoint=False), D, period=2 * np.pi); hx = np.hypot(d[:, 0], d[:, 1]); s = dist / hx; q = p + d * s[:, None]; al = np.arctan2(q[:, 1], q[:, 0]); s = s * dist / np.maximum(np.hypot(q[:, 0], q[:, 1]), 1); q = p + d * s[:, None]; al = np.arctan2(q[:, 1], q[:, 0]); az = al
            el = q[:, 2] / np.interp(al % (2 * np.pi), np.linspace(0, 2 * np.pi, W, endpoint=False), D, period=2 * np.pi); acc = acc + map_coordinates(T, [H / 2 + el * W / 2 / np.pi, (al % (2 * np.pi)) * W / 2 / np.pi], order=1, mode="wrap").reshape(h, w) / 3
        im[i] = gaussian_filter(acc, blur) + F + g.normal(0, noise, (h, w))
    return np.clip(29000 + im, 0, 65535).astype(np.uint16), F

if __name__ == "__main__":
    z = dict(np.load(sys.argv[2])); path = Path(z); t = z["t"]
    if sys.argv[1] == "real": print(sys.argv[2].split("/")[-1]); o = whole(z["im"], t, path)
    else:
        kw = {a.split("=")[0]: float(a.split("=")[1]) for a in sys.argv[4:]}; im, F = made(z, path, int(sys.argv[3]), **kw); path = faulty(z, **kw); f, k1 = kw.get("f", 150.), kw.get("k1", -.2); print("made", sys.argv[3], kw, f"true f {f} k1 {k1} view {view(f, k1, C0 + (5, -4)):.1f}"); o = whole(im, t, path, shares=False); o2 = whole(im, t, path, take=False, shares=False); print(f"  OFF: f {100 * (o['f'] / f - 1):+.1f} %, view {o['view'] - view(f, k1, C0 + (5, -4)):+.1f} deg; without taking the pattern off: {100 * (o2['f'] / f - 1):+.1f} %")
        if len(sys.argv) > 9 or "save" in sys.argv: np.save("/dev/shm/made.npy", im)
    print(json.dumps(o, default=float))
