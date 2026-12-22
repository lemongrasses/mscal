"""Which focal length do the pictures of a camera-IMU recording prefer by themselves? Poses solved freely for several values; the
squared error against the value is a parabola. Uncertainty: 10 s blocks drawn again. usage: e15_focal.py <recording> <every nth picture>"""
import copy, sys
from lab import *
import gyroatt as ga, degrade
n, ev = sys.argv[1], int(sys.argv[2]); d = load(n); d["poses"] = d["poses"][::ev]; X = [-1.0, 0.0, 1.0]; E = []
for x in X:
    q = dict(d); q["camera"] = copy.deepcopy(d["camera"]); K = q["camera"]["intrinsics"]; K["fx"] *= 1 + x / 100; K["fy"] *= 1 + x / 100
    D = ga.Data(degrade.make(q, 0, None, 0)); E.append((D.rms ** 2) * 2 * D.n / (1 + x / 100) ** 2)
E = np.array(E); lim = 9 * np.median(E[1] / D.n); ok = (E / D.n).max(0) < lim; t = D.t[ok]; E = E[:, ok]; k = ((t - t[0]) // 10).astype(int)
def best(e): a, b = (e[0] + e[2] - 2 * e[1]) / 2, (e[2] - e[0]) / 2; return -b / (2 * a) if a > 0 else np.nan
G = np.array([E[:, k == j].sum(1) for j in np.unique(k)]); rng = np.random.default_rng(0)
bs = [best(G[rng.integers(len(G), size=len(G))].sum(0)) for _ in range(500)]
h = len(G) // 2
print(f"{n}: {ok.sum()} pictures, focal length preferred {best(E.sum(1)):+.2f} % +- {np.nanstd(bs):.2f} of the intrinsics in use; halves {best(G[:h].sum(0)):+.2f} / {best(G[h:].sum(0)):+.2f} %; tilt of the board: {np.degrees(np.arccos(np.abs(D.Rtc[:, 2, 2]))).round(0)[::max(1, len(D.t) // 8)]}", flush=True)
