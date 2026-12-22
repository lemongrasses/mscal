"""Edge width of single AprilGrid tags by their size in the picture, so that days are compared at the same distance. Outer black-white edges only.
usage: e29_sharpness_distance.py <name> <folder> [every nth] ; also says how strongly neighbouring pixels alternate (a trace of the colour filter)"""
import glob, sys
import numpy as np, cv2
from concurrent.futures import ThreadPoolExecutor
cv2.setNumThreads(1); A = cv2.aruco; dic = A.Dictionary_get(A.DICT_APRILTAG_36h11); par = A.DetectorParameters_create(); par.markerBorderBits = 2
F = sorted(glob.glob(sys.argv[2] + "/*.png"))[::int(sys.argv[3])]; u = np.arange(-7, 7.01, .1, np.float32)
def one(f):
    g = cv2.imread(f, 0); c, i, _ = A.detectMarkers(g, dic, parameters=par); out = []; g = g.astype(np.float32)
    for q in c:
        q = q[0]; size = np.mean([np.linalg.norm(q[k] - q[(k + 1) % 4]) for k in range(4)]); W = []
        for k in range(4):
            a, b = q[k], q[(k + 1) % 4]; d = (b - a) / np.linalg.norm(b - a); n = np.array([d[1], -d[0]]); s = np.linspace(.25, .75, 15)[:, None]; P = a + (b - a) * s
            v = cv2.remap(g, (P[:, :1] + n[0] * u).astype(np.float32), (P[:, 1:] + n[1] * u).astype(np.float32), cv2.INTER_LINEAR)
            # each line of pixels centred on its own middle crossing, so a corner that is off does not widen the edge
            for l in v:
                lo, hi = l[:20].mean(), l[-20:].mean()
                if hi - lo < 40 or hi > 250: continue
                z = (l - lo) / (hi - lo); W.append((len(z) - 1 - np.argmax(z[::-1] < .9) - np.argmax(z > .1)) * .1)
        if len(W) > 30: out.append((size, np.median(W)))
    h = g[1:-1, 1:-1] - (g[1:-1, :-2] + g[1:-1, 2:]) / 2; yy, xx = np.mgrid[:h.shape[0], :h.shape[1]]; par_ = [np.mean(h[(yy % 2 == a) & (xx % 2 == b)]) for a in (0, 1) for b in (0, 1)]
    return out, max(par_) - min(par_)
with ThreadPoolExecutor(4) as ex: R = list(ex.map(one, F))
T = np.array([x for r in R for x in r[0]]); print(f"{sys.argv[1]:22s} {len(F)} pictures, {len(T)} tags, colour filter trace {np.median([r[1] for r in R]):.2f} grey levels")
for lo, hi in ((30, 45), (45, 60), (60, 75), (75, 90), (90, 110), (110, 140)):
    w = T[(T[:, 0] >= lo) & (T[:, 0] < hi), 1] if len(T) else []
    if len(w) > 60: print(f"{sys.argv[1]:22s}   tag {lo:3d}-{hi:3d} px (about {2424*.066/((lo+hi)/2):.1f} m): {len(w):5d} tags, edge width sharpest 5 % {np.percentile(w, 5):.2f}, 20 % {np.percentile(w, 20):.2f}, middle {np.median(w):.2f}")
