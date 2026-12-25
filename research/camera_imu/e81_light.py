"""Do overexposed pictures go with corners found too far inside the tags? White and black beside the tags' edges, the edge's width, and the inward shift measured on whole boards (e77). docs/evidence/rig_recordings_20261224.md.
usage: e81_light.py <dump>=<folder with data.csv and data/> ..."""
import sys
from lab import *
import cv2
from e77_outwards import amount
cv2.setNumThreads(1)
for a in sys.argv[1:]:
    n, top = a.split("="); d = load(n); rows = [l.strip().split(",")[1] for l in open(top + "/data.csv") if l[0].isdigit()]; ft = np.array(d["frame_t"]); P = [p for p in d["poses"] if len(p["ids"]) >= 96]; T = np.array([p["t"] for p in P]); m = np.array(d["imu"]); sp = np.interp(T, m[:, 0], np.linalg.norm(m[:, 1:4], axis=1)); P = [P[i] for i in np.argsort(sp)[:len(P) // 5]]; P = P[::max(1, len(P) // 16)]; O = []
    for p in P:
        im = cv2.imread(f"{top}/data/{rows[int(np.argmin(abs(ft - p['t'])))]}", 0).astype(np.float32); x = np.array(p["px"], float)
        for k in range(0, len(x) - 3, 12):
            s = np.linalg.norm(x[k + 1] - x[k]); e = (x[k + 1] - x[k]) / s; q = np.array([-e[1], e[0]]); c = (x[k] + x[k + 1]) / 2; h = .1 * s; t = np.arange(-h, h + .01, .25); u = np.linspace(-.15, .15, 9)[:, None] * s
            f = cv2.remap(im, (c[0] + u * e[0] + t * q[0]).astype(np.float32), (c[1] + u * e[1] + t * q[1]).astype(np.float32), cv2.INTER_LINEAR).mean(0); lo, hi = f.min(), f.max()
            if hi - lo < 30: continue
            g = (f - lo) / (hi - lo); g = g if g[-3:].mean() > g[:3].mean() else g[::-1]; O.append((hi, lo, .25 * (np.argmax(g > .8) - np.argmax(g > .2)), s))
    O = np.array(O); print(f"{n:10s} white {np.median(O[:, 0]):.0f} (at 250 and more: {np.mean(O[:, 0] >= 250):.0%} of the edges), black {np.median(O[:, 1]):.0f}, edge 20-80 % {np.median(O[:, 2]):.2f} px, tag {np.median(O[:, 3]):.0f} px | corners inwards {amount(d):.2f} px", flush=True)
