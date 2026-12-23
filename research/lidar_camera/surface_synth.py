"""Trial only (ADR-0010, stage C): picture points on surfaces, synthetic, by part 1 of PICTURE_POINTS.md.  python3 surface_synth.py OUT.jsonl [--part I N]"""
import argparse
import time

import cv2
import numpy as np
from scipy.spatial.transform import Rotation as Rot

import nid
import scene as sc
import surface as sf
from common import diff, finished, first_start, over, write

RUNS = {"places, 32 lines": (dict(rings=32), 1), "places, 64 lines": (dict(), 1), "places, 128 lines": (dict(rings=128), 1), "places, 64 lines, 90 deg": (dict(fov=90), 1),
        "moving, 32 lines": (dict(rings=32), None), "moving, 64 lines": (dict(), None)}
RUNS.update({f"places, distances x {m}": (dict(), m) for m in (0, .1, .25, .5)})
RUNS.update({k: (dict(kind=k), 1) for k in ("one_plane", "one_depth", "far", "no_texture")})


def poses(seed, apart):
    """Camera poses (R, p) in the world. apart: factor on the distances between the standing places; None = moving."""
    if apart is None:
        return [(Rot.from_euler("yxz", [6 * np.sin(.8 * i), .5 * np.sin(1.7 * i), .5 * np.sin(2.3 * i)], degrees=True).as_matrix(), np.array([.1 * np.sin(.8 * i), .02 * np.sin(i), .22 * i])) for i in range(9)]
    g = np.random.default_rng([seed, 3]); out = []
    for i in range(5):  # as Scene.frames
        R = Rot.from_euler("yxz", g.uniform(-1, 1, 3) * [12, 3, 3] * (i > 0), degrees=True).as_matrix()
        out.append((R, g.uniform(-1, 1, 3) * [.8, .2, .5] * (i > 0) * apart))
    return out


def off(seed, deg, cm, about):
    g = np.random.default_rng(seed); u, v = g.standard_normal(3), g.standard_normal(3)
    return nid.apply(np.r_[np.radians(deg) * u / np.linalg.norm(u), cm / 100 * v / np.linalg.norm(v)], *about)


def near_far(frames, pairs, K, E, split=10.0):
    """How many usable picture points lie nearer and farther than split."""
    n = f = 0
    for i, j, T, a, b in pairs:
        for k, p in ((i, a), (j, b)):
            if len(p) >= 8:
                c, _, ok = sf.planes(frames[k], K, E, p); z = (c[ok] @ E[0].T + E[1])[:, 2]; n += int((z < split).sum()); f += int((z >= split).sum())
    return n, f


def main():
    a = argparse.ArgumentParser(); a.add_argument("out"); a.add_argument("--part", nargs=2, type=int, default=(0, 1)); a = a.parse_args()
    done = finished(a.out); known = (sc.R_TRUE, sc.T_TRUE)
    for k, (name, seed) in enumerate((n, s) for n in RUNS for s in (1, 2, 3, 4)):
        if k % a.part[1] != a.part[0] or (name, seed) in done:
            continue
        t0 = time.time(); opt, apart = RUNS[name]
        s = sc.Scene(seed, sc.Options(**{"same": .5, **opt})); P = poses(seed, apart); W = [sf.mul(p, known) for p in P]
        raw = [(s.picture(*p, i), s.cloud(*p, i)) for i, p in enumerate(P)]; F = [nid.Frame(*f) for f in raw]
        feat = [sf.features(f[0]) for f in raw]; target = [sf.Target(f.P) for f in F]; g = np.random.default_rng([seed, 77]); pairs, reg = [], []
        for i in range(len(F)):
            for j in range(i + 1, len(F)):
                if apart is None and j - i not in (2, 4, 8):
                    continue
                T = sf.mul(sf.inv(W[j]), W[i]); w = g.normal(0, .01, 3); v = g.normal(0, .05, 3)
                M, _ = sf.register(target[j], F[i].P, sf.mul((Rot.from_rotvec(w).as_matrix(), v), T)); reg.append(diff(M, T))
                pairs.append((i, j, M, *sf.matches(feat[i], feat[j], sc.K)))
        cut = 2 if apart is not None else 4; half = [[p for p in pairs if p[1] < cut], [p for p in pairs if p[0] >= cut]]
        s0 = first_start(seed); fit = lambda q, e: sf.solve(F, q, sc.K, *e) if sum(len(p[3]) for p in q) >= 30 else (*e, dict(used=0, median_px=None, sd=None))
        R, t, info = fit(pairs, s0); E = (R, t); h = [fit(q, s0) for q in half]; o = [fit(pairs, off([seed, 5, n], 2, 10, E)) for n in range(4)]
        far = [fit(pairs, off([seed, 6, n], 5, 20, known)) for n in range(5)]; nf = near_far(F, pairs, sc.K, E)
        r = dict(key=[name, seed], error=diff(E, known), info=info, matches=[len(p[3]) for p in pairs], registration=[max(x[0] for x in reg), max(x[1] for x in reg)], halves=diff(h[0][:2], h[1][:2]),
                 halves_used=[x[2]["used"] for x in h], starts=[diff(x[:2], E) for x in o], far_starts=[diff(x[:2], known) for x in far], near_far=nf)
        r["refused_by"] = [n for n, bad in (("too little", any(x["median_px"] is None for x in [info] + [y[2] for y in h])), ("halves", over(r["halves"], .3, 5)), ("starts", any(over(d, .3, 5) for d in r["starts"])),
                                            ("near/far: not known", min(nf) < 200)) if bad]
        r["s"] = round(time.time() - t0, 1)
        write(a.out, a.part, r)


if __name__ == "__main__":
    cv2.setNumThreads(1)
    main()
