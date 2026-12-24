"""Trial only (ADR-0010, stage C): picture points version 1 and 2 on a standing rig with the rig's camera, synthetic, by RINGS.md.
  python3 rings_synth.py os1|os0|refuse|old OUT.jsonl CACHE_FOLDER [--part I N] [--seeds 1 2 ...]"""
import argparse
import pathlib
import sys
import time

import cv2
import numpy as np
from scipy.spatial.transform import Rotation as Rot

import nid
import scene as sc
import surface as sf
import surface_rings as sr
import surface_synth as ss
from common import diff, finished, first_start, over, write
from standing import LEVELS, places

RIG_K, RIG_SIZE = np.array([[2400.0, 0, 960], [0, 2400.0, 600], [0, 0, 1]]), (1920, 1200)
LIDARS = {"os1": [("OS1-32", 32, 45), ("OS1-64", 64, 45), ("OS1-128", 128, 45)], "os0": [("OS0-32", 32, 90), ("OS0-64", 64, 90), ("OS0-128", 128, 90)]}
WORSE = ("one_plane", "one_depth", "far", "no_texture")
KNOWN = (sc.R_TRUE, sc.T_TRUE)
ONLY = {"ground only": ["ground"], "no ground": ["wall", "things"], "no walls": ["ground", "things"], "things only": ["things"]}  # which surfaces may carry the answer, for information


def pictures(s, P, kind, seed, folder):
    """Pictures and matches of all pairs; the same for every LiDAR, so kept."""
    f = pathlib.Path(folder) / f"{kind}_{seed}.npz"
    if not f.exists():
        I = [s.picture(*p, i) for i, p in enumerate(P)]; F = [sf.features(i) for i in I]; out = {f"i{i}": x for i, x in enumerate(I)}
        for j in range(len(P)):
            for i in range(j):
                out[f"a{i}_{j}"], out[f"b{i}_{j}"] = sf.matches(F[i], F[j], sc.K)
        tmp = f.with_name(f"{f.stem}_{time.time_ns()}.npz"); np.savez(tmp, **out); tmp.replace(f)
    z = np.load(f)
    return [z[f"i{i}"] for i in range(len(P))], {(i, j): (z[f"a{i}_{j}"], z[f"b{i}_{j}"]) for j in range(len(P)) for i in range(j)}


def classes(s, X):
    """What each point of the world lies on: ground, wall or things."""
    best, who = np.full(len(X), np.inf), np.full(len(X), -1)
    for i, r in enumerate(s.rects):
        q = (X - r.p) @ r.R; d = np.where((np.abs(q[:, 0]) < r.half[0] + .05) & (np.abs(q[:, 1]) < r.half[1] + .05), np.abs(q[:, 2]), np.inf); k = d < best; best[k], who[k] = d[k], i
    return np.array(["ground", "wall", "wall", "things"])[np.clip(who, 0, 3)] if s.opt.kind == "full" else np.full(len(X), "things")


def usable(F, pairs, E, s, P):
    """Usable picture points at the answer: distance, what they lie on, and in how many rings per place."""
    z, w, rings = [], [], [set() for _ in F]
    for i, j, _, a, b in pairs:
        for k, p in ((i, a), (j, b)):
            if len(p) >= 8:
                c, _, ok = sf.planes(F[k], sc.K, E, p); q = c[ok] @ E[0].T + E[1]; z.append(q[:, 2]); w.append(classes(s, (c[ok] @ KNOWN[0].T + KNOWN[1]) @ P[k][0].T + P[k][1])); rings[k] |= set(getattr(F[k], "used", ()))
    z, w = np.concatenate(z or [np.zeros(0)]), np.concatenate(w or [np.zeros(0, "U6")])
    return dict(near_far=[int((z < 10).sum()), int((z >= 10).sum())], depth=np.percentile(z, [5, 25, 50, 75, 95]).round(1).tolist() if len(z) else None, on={k: int((w == k).sum()) for k in ("ground", "wall", "things")}, rings=[len(r) for r in rings])


def run(kind, name, rings, fov, seed, folder):
    s = sc.Scene(seed, sc.Options(same=.5, rings=rings, fov=fov, kind=kind)); P = places(seed, 10, 1, "all axes"); W = [sf.mul(p, KNOWN) for p in P]
    I, M = pictures(s, P, kind, seed, folder); F = [sr.RingFrame(I[i], s.cloud(*p, i)) for i, p in enumerate(P)]; target = [sf.Target(f.P) for f in F]; g = np.random.default_rng([seed, 77]); pairs, reg, lost = [], [], 0
    for j in range(len(F)):
        for i in range(j):  # as standing.py
            T = sf.mul(sf.inv(W[j]), W[i]); w = g.normal(0, .01, 3); v = g.normal(0, .05, 3)
            try:
                R, _ = sf.register(target[j], F[i].P, sf.mul((Rot.from_rotvec(w).as_matrix(), v), T))
            except np.linalg.LinAlgError:  # nothing in the scans to hold on to: this pair of places is not used
                lost += 1; continue
            reg.append(diff(R, T)); pairs.append((i, j, R, *M[i, j]))
    seen = [len([k for k, n in zip(*np.unique(f.L[f.visible(sc.K, *KNOWN)], return_counts=True)) if n >= 4]) for f in F]
    for f, p in zip(F, P):
        f.cls = classes(s, (f.P @ KNOWN[0].T + KNOWN[1]) @ p[0].T + p[1])
    s0 = first_start(seed); fit = lambda q, e: sf.solve(F, q, sc.K, *e) if sum(len(p[3]) for p in q) >= 30 else (*e, dict(used=0, median_px=None, sd=None))
    for version, level in ((1, 0), (2, 0), (2, 1), (2, 2)) if kind == "full" else ((2, 0),):
        t0 = time.time(); sr.use(version); deg, cm = LEVELS[level]; q = pairs
        if level:
            g = np.random.default_rng([seed, 88]); e = []
            for _ in P:  # one error per place, as standing.py
                u, v = g.standard_normal(3), g.standard_normal(3); e.append((Rot.from_rotvec(np.radians(deg) / np.sqrt(2) * u / np.linalg.norm(u)).as_matrix(), cm / 100 / np.sqrt(2) * v / np.linalg.norm(v)))
            q = [(i, j, sf.mul(sf.inv(e[j]), sf.mul(R, e[i])), x, y) for i, j, R, x, y in pairs]
        R, t, info = fit(q, s0); E = (R, t); r = dict(key=[kind, name, seed, version, level], error=diff(E, KNOWN), used=info["used"], median_px=info["median_px"], fit_s=round(time.time() - t0, 1))
        h = [fit(x, s0) for x in ([p for p in q if p[1] < 5], [p for p in q if p[0] >= 5])]; o = [fit(q, ss.off([seed, 5, n], 2, 10, E)) for n in range(4)]; u = usable(F, q, E, s, P)
        r.update(halves=diff(h[0][:2], h[1][:2]), halves_used=[x[2]["used"] for x in h], starts=[diff(x[:2], E) for x in o], usable=u, rings_seen=seen, registration=np.median(reg or [[0, 0]], axis=0).tolist(), registration_worst=np.max(reg or [[0, 0]], axis=0).tolist(), pairs_lost=lost)
        r["refused_by"] = [n for n, bad in (("too little", any(x["median_px"] is None for x in [info] + [y[2] for y in h])), ("halves", over(r["halves"], .3, 5)), ("starts", any(over(d, .3, 5) for d in r["starts"])), ("near/far: not known", min(u["near_far"]) < 200)) if bad]
        if kind == "full" and (version, level) == (2, 0):
            r["only"] = {}
            for n, allow in ONLY.items():
                for f in F:
                    f.allow = allow
                x = fit(q, s0); r["only"][n] = dict(error=diff(x[:2], KNOWN), used=x[2]["used"], answer=x[2]["median_px"] is not None)
            for f in F:
                f.allow = None
        r["s"] = round(time.time() - t0, 1); yield r


def main():
    a = argparse.ArgumentParser(); a.add_argument("run", choices=("os1", "os0", "refuse", "old")); a.add_argument("out"); a.add_argument("cache"); a.add_argument("--part", nargs=2, type=int, default=(0, 1)); a.add_argument("--seeds", nargs="+", type=int); a = a.parse_args()
    if a.run == "old":  # surface_synth.py as it is, 600 px, version 2
        nid.Frame = sr.RingFrame; sr.use(2); ss.RUNS = {k: v for k, v in list(ss.RUNS.items())[:6]}; sys.argv = [sys.argv[0], a.out, "--part", *map(str, a.part)]
        return ss.main()
    sc.K, sc.SIZE = RIG_K, RIG_SIZE; done = finished(a.out)
    if a.run == "refuse":
        jobs = [(k, *l, s) for k in WORSE for s in a.seeds or range(1, 5) for l in (LIDARS["os0"][0], LIDARS["os1"][2])]
    else:
        jobs = [("full", *l, s) for s in a.seeds or range(1, 11) for l in LIDARS[a.run]]
    for k, job in enumerate(jobs):
        if k % a.part[1] != a.part[0] or (job[0], job[1], job[4], 2, 2 if job[0] == "full" else 0) in done:
            continue
        for r in run(*job, a.cache):
            if tuple(r["key"]) not in done:
                write(a.out, a.part, r)


if __name__ == "__main__":
    cv2.setNumThreads(1)
    main()
