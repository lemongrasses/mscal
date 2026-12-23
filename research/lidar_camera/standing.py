"""Trial only (ADR-0010): how a standing rig would have to be recorded, by STANDING.md.  python3 standing.py a|b OUT.jsonl [--part I N]"""
import argparse
import time

import cv2
import numpy as np
from scipy.spatial.transform import Rotation as Rot

import nid
import scene as sc
import surface as sf
from common import diff, finished, first_start, over, write

LEVELS = ((0, 0), (.02, .5), (.05, 1), (.1, 4), (.2, 8))  # degrees, cm between two places


def places(seed, n, apart, axes):
    g = np.random.default_rng([seed, 3]); out = []
    for i in range(n):  # as Scene.frames
        a = g.uniform(-1, 1, 3) * [12, 3, 3] * (i > 0) * ([1, 1, 1] if axes == "all axes" else [1, 0, 0])
        out.append((Rot.from_euler("yxz", a, degrees=True).as_matrix(), g.uniform(-1, 1, 3) * [.8, .2, .5] * (i > 0) * apart))
    return out


def record(seed, rings, P):
    """Views and all pairs, registered as in surface_synth.py."""
    known = (sc.R_TRUE, sc.T_TRUE); s = sc.Scene(seed, sc.Options(same=.5, rings=rings)); W = [sf.mul(p, known) for p in P]
    raw = [(s.picture(*p, i), s.cloud(*p, i)) for i, p in enumerate(P)]; F = [nid.Frame(*f) for f in raw]
    feat = [sf.features(f[0]) for f in raw]; target = [sf.Target(f.P) for f in F]; g = np.random.default_rng([seed, 77]); pairs, reg = [], []
    for j in range(len(F)):
        for i in range(j):
            T = sf.mul(sf.inv(W[j]), W[i]); w = g.normal(0, .01, 3); v = g.normal(0, .05, 3)
            M, _ = sf.register(target[j], F[i].P, sf.mul((Rot.from_rotvec(w).as_matrix(), v), T)); reg.append(diff(M, T))
            pairs.append((i, j, M, *sf.matches(feat[i], feat[j], sc.K)))
    return F, pairs, reg


def judge(F, pairs, n, s0):
    known = (sc.R_TRUE, sc.T_TRUE); cut = n // 2; use = [p for p in pairs if p[1] < n]
    fit = lambda q: sf.solve(F, q, sc.K, *s0) if sum(len(p[3]) for p in q) >= 30 else (*s0, dict(used=0, median_px=None, sd=None))
    R, t, info = fit(use); h = [fit(q) for q in ([p for p in use if p[1] < cut], [p for p in use if p[0] >= cut])]
    d = diff(h[0][:2], h[1][:2]); none = any(x["median_px"] is None for x in (info, h[0][2], h[1][2]))
    return dict(error=diff((R, t), known), halves=d, half_errors=[diff(x[:2], known) for x in h], used=info["used"], median_px=info["median_px"], refused=bool(none or over(d, .3, 5)))


def main():
    a = argparse.ArgumentParser(); a.add_argument("run", choices="ab"); a.add_argument("out"); a.add_argument("--part", nargs=2, type=int, default=(0, 1)); a = a.parse_args(); done = finished(a.out)
    jobs = [(r, s) for r in (64, 32) for s in range(1, 11)] if a.run == "a" else [(ax, m, s) for ax in ("all axes", "vertical only") for m in (0, .25, 1) for s in range(1, 11)]
    for k, job in enumerate(jobs):
        if k % a.part[1] != a.part[0]:
            continue
        seed = job[-1]; s0 = first_start(seed)
        keys = [(*job, x) for x in ((5, 8, 10, 15, 20) if a.run == "a" else range(len(LEVELS)))]
        if all(q in done for q in keys):
            continue
        F, pairs, reg = record(seed, job[0], places(seed, 20, 1, "all axes")) if a.run == "a" else record(seed, 64, places(seed, 10, job[1], job[0]))
        for key in keys:
            if key in done:
                continue
            t0 = time.time(); q, n = pairs, key[-1]
            if a.run == "b":
                deg, cm = LEVELS[key[-1]]; n = 10; g = np.random.default_rng([seed, 88]); e = []
                for _ in range(n):  # one error per place; the same directions at every level
                    u, v = g.standard_normal(3), g.standard_normal(3)
                    e.append((Rot.from_rotvec(np.radians(deg) / np.sqrt(2) * u / np.linalg.norm(u)).as_matrix(), cm / 100 / np.sqrt(2) * v / np.linalg.norm(v)))
                q = [(i, j, sf.mul(sf.inv(e[j]), sf.mul(M, e[i])), x, y) for i, j, M, x, y in pairs]
            r = dict(key=list(key), **judge(F, q, n, s0), registration=np.median(reg, axis=0).tolist(), registration_worst=np.max(reg, axis=0).tolist()); r["s"] = round(time.time() - t0, 1)
            write(a.out, a.part, r)


if __name__ == "__main__":
    cv2.setNumThreads(1)
    main()
