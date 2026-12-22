"""Was the focus the same on two days? Width (10 to 90 %) of straight black-white edges in the stillest pictures.
usage: e27_sharpness.py <name> <folder with pictures> [every nth]. Edges are wider in near pictures: days can be compared only at one distance, see e29.
Thin lens: a focal length larger by e at the same aperture blurs what was sharp by e x (diameter of the aperture / pixel size) px."""
import glob, sys
import numpy as np, cv2
from concurrent.futures import ThreadPoolExecutor
cv2.setNumThreads(1); F = sorted(glob.glob(sys.argv[2] + "/*.png"))[::int(sys.argv[3]) if len(sys.argv) > 3 else 10]
def one(f):
    g = cv2.imread(f, 0)
    if g is None: return None
    g = g.astype(np.float32); s = cv2.GaussianBlur(g, (0, 0), 1.5); gx, gy = cv2.Sobel(s, 5, 1, 0) / 8, cv2.Sobel(s, 5, 0, 1) / 8; m = np.hypot(gx, gy)
    y, x = np.where((m > .5 * np.percentile(m, 99.8)) & (m == cv2.dilate(m, np.ones((5, 5)))))
    k = (x > 30) & (x < g.shape[1] - 30) & (y > 30) & (y < g.shape[0] - 30); x, y = x[k], y[k]
    if len(x) < 60: return None
    if len(x) > 500: q = np.random.default_rng(0).choice(len(x), 500, replace=False); x, y = x[q], y[q]
    n = np.stack([gx[y, x], gy[y, x]], 1) / m[y, x][:, None]; u = np.arange(-9, 9.01, .1, np.float32); W = []; T = np.stack([-n[:, 1], n[:, 0]], 1)
    P = np.mean([cv2.remap(g, (x[:, None] + n[:, :1] * u + T[:, :1] * q).astype(np.float32), (y[:, None] + n[:, 1:] * u + T[:, 1:] * q).astype(np.float32), cv2.INTER_LINEAR) for q in (-2, -1, 0, 1, 2)], 0)
    lo, hi = P[:, :30].mean(1), P[:, -30:].mean(1); flat = (P[:, :30].std(1) < .06 * (hi - lo)) & (P[:, -30:].std(1) < .06 * (hi - lo)) & (hi - lo > 50) & (hi < 250)
    for p, a, b in zip(P[flat], lo[flat], hi[flat]):
        v = (p - a) / (b - a); i, j = np.argmax(v > .1), len(v) - 1 - np.argmax(v[::-1] < .9); W.append((j - i) * .1)
    return (np.median(W), len(W), f) if len(W) >= 40 else None
with ThreadPoolExecutor(4) as ex: R = sorted(r for r in ex.map(one, F) if r)
w = np.array([r[0] for r in R]) if R else np.array([])
print(f"{sys.argv[1]:26s} {len(F)} pictures, {len(R)} with enough edges" + (f": edge width px, sharpest {w[0]:.2f}, 5 % {np.percentile(w, 5):.2f}, 20 % {np.percentile(w, 20):.2f}, middle {np.median(w):.2f}" if R else ""), flush=True)
