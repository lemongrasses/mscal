"""Trial only (ADR-0010): LiDAR intensity against picture brightness, normalised information distance (NID).
Written from Pandey et al. 2012 and Koide et al. 2023 (papers only, no code of theirs)."""
import cv2
import numpy as np
from scipy.optimize import minimize
from scipy.spatial.transform import Rotation as Rot

BINS = 16


def ranks(v):
    """Equalised to 0..1: equal shares of points in every step of brightness."""
    s = np.sort(v)
    return (np.searchsorted(s, v, "left") + np.searchsorted(s, v, "right")) / (2 * len(v))


def per_laser(intensity, laser):
    """Equalised within each laser, so a laser's own gain does not matter."""
    out = np.zeros(len(intensity))
    for k in np.unique(laser):
        s = laser == k
        out[s] = ranks(intensity[s])
    return out


def bilinear(img, u, v):
    """cv2.remap takes at most 32767 points in a row, so by hand."""
    x, y = u.astype(int), v.astype(int)
    a, b = u - x, v - y
    return (img[y, x] * (1 - a) + img[y, x + 1] * a) * (1 - b) + (img[y + 1, x] * (1 - a) + img[y + 1, x + 1] * a) * b


def apply(x, R, t):
    """R, t changed by x = (turn [rad], shift [m]) in camera axes."""
    D = Rot.from_rotvec(x[:3]).as_matrix()
    return D @ R, D @ t + x[3:]


class Frame:
    def __init__(self, img, cloud, laser_equalised=True):
        self.P = cloud[:, :3]
        self.I = per_laser(cloud[:, 3], cloud[:, 4].astype(int)) if laser_equalised else ranks(cloud[:, 3])
        h = np.cumsum(np.bincount(img.ravel(), minlength=256)) / img.size
        self.img = h[img].astype(np.float32)
        self.size = (img.shape[1], img.shape[0])
        self.levels = {}

    def level(self, blur):
        if blur not in self.levels:
            self.levels[blur] = cv2.GaussianBlur(self.img, (0, 0), blur) if blur else self.img
        return self.levels[blur]

    def project(self, K, R, t, P):
        q = P @ R.T + t
        z = np.where(q[:, 2] > .3, q[:, 2], np.nan)
        u = K[0, 0] * q[:, 0] / z + K[0, 2]; v = K[1, 1] * q[:, 1] / z + K[1, 2]
        with np.errstate(invalid="ignore"):
            ok = (u >= 1) & (v >= 1) & (u < self.size[0] - 2) & (v < self.size[1] - 2)
        return u, v, z, ok

    def visible(self, K, R, t, cell=8, margin=.03):
        """Points the camera sees: not clearly behind the nearest point in the 3 x 3 cells around it."""
        u, v, z, ok = self.project(K, R, t, self.P)
        j = np.flatnonzero(ok)
        a, b = (v[j] / cell).astype(int), (u[j] / cell).astype(int)
        near = np.full((self.size[1] // cell + 2, self.size[0] // cell + 2), 1e6, np.float32)
        np.minimum.at(near, (a, b), z[j].astype(np.float32))
        near = cv2.erode(near, np.ones((3, 3), np.uint8))
        return j[z[j] <= near[a, b] * (1 + margin) + .1]


def nid(frames, sel, K, R, t, blur=0):
    """One joint histogram over all frames, points shared between neighbouring bins. Returns (nid, share of points still in the picture)."""
    H = np.zeros((BINS, BINS)); used = total = 0
    for f, s in zip(frames, sel):
        u, v, _, ok = f.project(K, R, t, f.P[s])
        total += len(s); used += int(ok.sum())
        if not ok.any():
            continue
        g = bilinear(f.level(blur), u[ok], v[ok])
        a = np.clip(f.I[s][ok], 0, 1) * (BINS - 1); b = np.clip(g, 0, 1) * (BINS - 1)
        ia, ib = np.minimum(a.astype(int), BINS - 2), np.minimum(b.astype(int), BINS - 2)
        fa, fb = a - ia, b - ib
        for da, wa in ((0, 1 - fa), (1, fa)):
            for db, wb in ((0, 1 - fb), (1, fb)):
                H += np.bincount((ia + da) * BINS + ib + db, wa * wb, BINS * BINS).reshape(BINS, BINS)
    if used < 200:
        return 1.0, 0.0
    p = H / H.sum()
    e = lambda q: -(q[q > 0] * np.log(q[q > 0])).sum()
    hx, hy, hxy = e(p.sum(1)), e(p.sum(0)), e(p)
    return (2 * hxy - hx - hy) / hxy, used / total


STEP = np.array([.01, .01, .01, .05, .05, .05])  # one unit of the search: 0.57 deg, 5 cm


def solve(frames, K, R, t, blurs=(6, 2, 0), rounds=3, free=(0, 1, 2, 3, 4, 5), depth=(0, np.inf), most=None):
    """Improves a start value. Visible points are chosen again in every round.
    free: which of turn x y z, shift x y z may change; depth: only points at this distance from the camera [m];
    most: at most so many points per place at blur 0, half at blur 2, a quarter above (README.md)."""
    free = np.array(free); n = len(free)
    info = []
    for blur in blurs:
        for _ in range(rounds):
            sel = [f.visible(K, R, t) for f in frames]
            if depth != (0, np.inf):
                z = [(f.P[s] @ R.T + t)[:, 2] for f, s in zip(frames, sel)]
                sel = [s[(q >= depth[0]) & (q < depth[1])] for s, q in zip(sel, z)]

            if most:
                m = most if blur == 0 else most // 2 if blur <= 2 else most // 4
                sel = [s if len(s) <= m else np.sort(np.random.default_rng([7, i]).choice(s, m, replace=False)) for i, s in enumerate(sel)]

            def full(x):
                y = np.zeros(6); y[free] = x
                return y * STEP

            def cost(x):
                c, share = nid(frames, sel, K, *apply(full(x), R, t), blur)
                return c + max(0.0, .8 - share)  # points must not escape from the picture

            simplex = np.vstack([np.zeros(n), np.eye(n) * (1.0 if blur else .4)])
            r = minimize(cost, np.zeros(n), method="Nelder-Mead", options=dict(initial_simplex=simplex, xatol=2e-3, fatol=1e-7, maxiter=500))
            R, t = apply(full(r.x), R, t)
            info.append((blur, float(r.fun), int(r.nfev)))
            if np.linalg.norm(r.x) < .02:
                break
    return R, t, info


def error(R, t, R0, t0):
    """(degrees, metres) from the known answer or the reference."""
    return np.degrees(Rot.from_matrix(R @ R0.T).magnitude()), float(np.linalg.norm(t - t0))
