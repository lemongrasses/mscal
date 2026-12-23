"""Short self-check: is the known answer a minimum of the cost, and does one start value get there? Not a result."""
import sys
import time

import cv2
import numpy as np

import nid
import scene as sc

cv2.setNumThreads(1)
t0 = time.time()
S = sc.Scene(1, sc.Options(lifts=(0, .05, .1), fov=26.8, step=.17))
F = S.frames(3)
if len(sys.argv) > 1:  # a picture to look at
    f = nid.Frame(*F[0]); s = f.visible(sc.K, sc.R_TRUE, sc.T_TRUE)
    u, v, _, _ = f.project(sc.K, sc.R_TRUE, sc.T_TRUE, f.P[s])
    b = cv2.cvtColor(F[0][0], cv2.COLOR_GRAY2BGR); c = b.copy()
    for x, y, i in zip(u, v, cv2.applyColorMap((f.I[s] * 255).astype(np.uint8), cv2.COLORMAP_TURBO)[:, 0]):
        cv2.circle(c, (int(x), int(y)), 1, i.tolist(), -1)
    cv2.imwrite(sys.argv[1], np.vstack([b, c]))
fr = [nid.Frame(*f) for f in F]
print("scene %.1f s, points %s" % (time.time() - t0, [len(f.P) for f in fr]))
sel = [f.visible(sc.K, sc.R_TRUE, sc.T_TRUE) for f in fr]
print("visible", [len(s) for s in sel])
for name, i, steps in (("turn x deg", 0, (-1, -.3, 0, .3, 1)), ("turn y deg", 1, (-1, -.3, 0, .3, 1)), ("shift x m", 3, (-.2, -.05, 0, .05, .2)), ("shift z m", 5, (-.2, -.05, 0, .05, .2))):
    row = []
    for s in steps:
        x = np.zeros(6); x[i] = np.radians(s) if i < 3 else s
        row.append("%.5f" % nid.nid(fr, sel, sc.K, *nid.apply(x, sc.R_TRUE, sc.T_TRUE))[0])
    print(name, dict(zip(steps, row)))
t1 = time.time()
x = np.array([np.radians(1), np.radians(-1), np.radians(1), .05, -.05, .05])
R, t, info = nid.solve(fr, sc.K, *nid.apply(x, sc.R_TRUE, sc.T_TRUE))
print("start %.2f deg %.3f m" % nid.error(*nid.apply(x, sc.R_TRUE, sc.T_TRUE), sc.R_TRUE, sc.T_TRUE), "-> end %.3f deg %.3f m" % nid.error(R, t, sc.R_TRUE, sc.T_TRUE), "%.1f s" % (time.time() - t1), info)
