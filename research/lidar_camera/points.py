"""Trial only: how many points the cost needs (rule in README.md). python3 points.py SCENE SEED"""
import sys
import time

import cv2
import numpy as np

import nid
import scene as sc

cv2.setNumThreads(1)
name, seed = sys.argv[1], int(sys.argv[2])
F = [nid.Frame(*f) for f in sc.Scene(seed, sc.Options(lifts=(0, .05, .1), fov=26.8, step=.17, same={"easy": .7, "little": .3}[name])).frames(3)]
g = np.random.default_rng(seed); a, b = g.standard_normal(3), g.standard_normal(3)
x = np.r_[np.radians(2) * a / np.linalg.norm(a), .1 * b / np.linalg.norm(b)]
ans = {}
for N in (None, 20000, 10000, 5000):
    t0 = time.time(); R, t, info = nid.solve(F, sc.K, *nid.apply(x, sc.R_TRUE, sc.T_TRUE), most=N); ans[N] = (R, t)
    print(name, seed, "N", N or "all", "%.0f s, %d evaluations," % (time.time() - t0, sum(i[2] for i in info)), "from all points: %.4f deg %.2f cm" % (lambda e: (e[0], 100 * e[1]))(nid.error(R, t, *ans[None])),
          "| from the known answer: %.4f deg %.2f cm" % (lambda e: (e[0], 100 * e[1]))(nid.error(R, t, sc.R_TRUE, sc.T_TRUE)), flush=True)
