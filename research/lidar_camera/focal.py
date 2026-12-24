"""Trial only (ADR-0011, simulation S1): can a standing LiDAR settle the camera's focal length? Synthetic, by FOCAL.md. Picture points version 2 with the focal length held, or as one more unknown.
  python3 focal.py run OUT.jsonl CACHE_FOLDER [--part I N] [--seeds 101 ...]    python3 focal.py same CACHE_FOLDER    python3 focal.py table OUT.jsonl"""
import argparse
import json
import pathlib
import time

import cv2
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation as Rot

import nid
import scene as sc
import surface as sf
import surface_rings as sr
from common import diff, finished, first_start, over, write
from rings_synth import LIDARS, RIG_K, RIG_SIZE
from standing import LEVELS, places

KNOWN = (sc.R_TRUE, sc.T_TRUE)
GIVEN = 1.02  # the focal length that the program is told, over the true one


def scaled(K, m):
    return np.diag([m, m, 1.0]) @ K + (1 - m) * np.array([[0, 0, K[0, 2]], [0, 0, K[1, 2]], [0, 0, 0]])


def solve(frames, pairs, K, R, t, free, scales=(16, 16, 8, 8, 4, 4, 2, 2, 1, 1, 1)):
    """surface.solve, step for step, and with free the focal length (one for both directions) as a seventh unknown. Returns R, t, K, info."""
    E = (R, t); info = dict(used=0, median_px=None, sd=None); step = np.r_[nid.STEP, .01]
    if sum(len(p[3]) for p in pairs) < 30:
        return *E, K, info
    for scale in scales:
        data = []
        for i, j, T, a, b in pairs:
            for f, M, p, q in ((frames[i], T, a, b), (frames[j], sf.inv(T), b, a)):
                if len(p) < 8:
                    continue
                c, n, ok = sf.planes(f, K, E, p)
                data.append((np.column_stack([p, np.ones(len(p))])[ok], q[ok], c[ok], n[ok], np.broadcast_to(M[0], (ok.sum(), 3, 3)), np.broadcast_to(M[1], (ok.sum(), 3))))
        pix, q, c, n, MR, Mt = (np.concatenate(x) for x in zip(*data))

        def res(x, s=slice(None)):
            L = scaled(K, np.exp(x[6])) if free else K; ray = pix[s] @ np.linalg.inv(L).T
            Rx, tx = nid.apply(x[:6], *E); o = -Rx.T @ tx; d = ray @ Rx
            l = np.einsum("ij,ij->i", n[s], c[s] - o) / np.einsum("ij,ij->i", n[s], d)
            X = np.einsum("nij,nj->ni", MR[s], o + l[:, None] * d) + Mt[s]
            Y = X @ Rx.T + tx; z = np.maximum(Y[:, 2], .1)
            return np.column_stack([L[0, 0] * Y[:, 0] / z + L[0, 2], L[1, 1] * Y[:, 1] / z + L[1, 2]]) - q[s]

        m = 7 if free else 6; keep = np.linalg.norm(res(np.zeros(m)), axis=1) < 6 * scale
        if keep.sum() < 30:
            return *E, K, dict(used=int(keep.sum()), median_px=None, sd=None)
        g = least_squares(lambda x: res(x, keep).ravel(), np.zeros(m), loss="cauchy", f_scale=scale, x_scale=step[:m])
        r = np.linalg.norm(res(g.x, keep), axis=1); E = nid.apply(g.x[:6], *E); K = scaled(K, np.exp(g.x[6])) if free else K
        C = np.linalg.pinv(g.jac.T @ g.jac) * np.median(r) ** 2
        info = dict(used=int(keep.sum()), median_px=float(np.median(r)), sd=(np.sqrt(np.diag(C)) * np.r_[np.degrees([1, 1, 1]), 100, 100, 100, 100][:m]).tolist())
    return *E, K, info


def along(E):
    """Error of the camera's place seen from the LiDAR, along the way the camera looks [mm]; + is forward."""
    return float(1000 * KNOWN[0][2] @ (-E[0].T @ E[1] + KNOWN[0].T @ KNOWN[1]))


def record(rings, fov, seed, folder, told):
    """Scans, matches made with the focal length that the program is told, and the LiDAR's own motion, as rings_synth.py."""
    s = sc.Scene(seed, sc.Options(same=.5, rings=rings, fov=fov)); P = places(seed, 10, 1, "all axes"); W = [sf.mul(p, KNOWN) for p in P]
    f = pathlib.Path(folder) / f"focal_{seed}_{told}.npz"
    if not f.exists():
        I = [s.picture(*p, i) for i, p in enumerate(P)]; F = [sf.features(i) for i in I]; out = {f"i{i}": x for i, x in enumerate(I)}
        for j in range(len(P)):
            for i in range(j):
                out[f"a{i}_{j}"], out[f"b{i}_{j}"] = sf.matches(F[i], F[j], scaled(sc.K, told))
        tmp = f.with_name(f"{f.stem}_{time.time_ns()}.npz"); np.savez(tmp, **out); tmp.replace(f)
    z = np.load(f); F = [sr.RingFrame(z[f"i{i}"], s.cloud(*p, i)) for i, p in enumerate(P)]; target = [sf.Target(f.P) for f in F]; g = np.random.default_rng([seed, 77]); pairs, lost = [], 0
    for j in range(len(F)):
        for i in range(j):
            T = sf.mul(sf.inv(W[j]), W[i]); w = g.normal(0, .01, 3); v = g.normal(0, .05, 3)
            try:
                M, _ = sf.register(target[j], F[i].P, sf.mul((Rot.from_rotvec(w).as_matrix(), v), T))
            except np.linalg.LinAlgError:
                lost += 1; continue
            pairs.append((i, j, M, z[f"a{i}_{j}"], z[f"b{i}_{j}"]))
    return F, pairs, lost


def moved(pairs, seed, level):
    """One error of the LiDAR's motion per place, as rings_synth.py."""
    if not level:
        return pairs
    deg, cm = LEVELS[level]; g = np.random.default_rng([seed, 88]); e = []
    for _ in range(10):
        u, v = g.standard_normal(3), g.standard_normal(3); e.append((Rot.from_rotvec(np.radians(deg) / np.sqrt(2) * u / np.linalg.norm(u)).as_matrix(), cm / 100 / np.sqrt(2) * v / np.linalg.norm(v)))
    return [(i, j, sf.mul(sf.inv(e[j]), sf.mul(M, e[i])), a, b) for i, j, M, a, b in pairs]


def run(name, rings, fov, seed, folder):
    for told in (GIVEN, 1.0):
        F, pairs, lost = record(rings, fov, seed, folder, told); s0 = first_start(seed); K0 = scaled(sc.K, told)
        for level in (0, 1):
            q = moved(pairs, seed, level); half = ([p for p in q if p[1] < 5], [p for p in q if p[0] >= 5])
            for free in (False, True) if told != 1 else (False,):
                t0 = time.time(); fits = [solve(F, x, K0, *s0, free) for x in (q, *half)]; R, t, K, info = fits[0]
                r = dict(key=[name, seed, level, "true f, held" if told == 1 else "2 % long, unknown" if free else "2 % long, held"], answer=info["median_px"] is not None, along_mm=along((R, t)), error=diff((R, t), KNOWN),
                         focal=float(K[0, 0] / sc.K[0, 0] - 1), info=info, halves=diff(fits[1][:2], fits[2][:2]), halves_focal=[float(x[2][0, 0] / sc.K[0, 0] - 1) for x in fits[1:]], halves_along=[along(x[:2]) for x in fits[1:]], pairs_lost=lost)
                r["halves_refuse"] = bool(any(x[3]["median_px"] is None for x in fits) or over(r["halves"], .3, 5)); r["s"] = round(time.time() - t0, 1); yield r


def table(name):
    rows = {}
    for f in sorted(pathlib.Path(name).parent.glob(pathlib.Path(name).name + "*")):
        for l in f.read_text().split("\n"):
            if l.strip():
                r = json.loads(l); rows[tuple(r["key"])] = r
    print(len(rows), "rows of 180")
    for lidar, *_ in LIDARS["os1"]:
        for level in (0, 1):
            for arm in ("true f, held", "2 % long, held", "2 % long, unknown"):
                q = [r for k, r in rows.items() if (k[0], k[2], k[3]) == (lidar, level, arm)]
                if not q:
                    continue
                a = np.array([r["along_mm"] for r in q]); f = 100 * np.array([r["focal"] for r in q]); ans = np.array([r["answer"] for r in q])
                p, o = ans & (np.abs(a) <= 10), ans & (np.abs(f) <= .3); med = np.median([r["error"] for r in q], axis=0)
                print(f"{lidar:8}{LEVELS[level]}  {arm:18} n {len(q):2} answers {ans.sum():2} | along the view: median of |.| {np.median(np.abs(a)):6.1f}, middle {np.median(a):+6.1f}, {a.min():+6.1f} to {a.max():+6.1f} mm | f {np.median(f):+.3f} %, {f.min():+.3f} to {f.max():+.3f}"
                      f" | place {p.sum():2} f {o.sum():2} BOTH {(p & o).sum():2} | all {med[0]:.3f} deg {med[1]:.2f} cm | halves refuse {sum(r['halves_refuse'] for r in q)}")


def main():
    a = argparse.ArgumentParser(); a.add_argument("run", choices=("run", "same", "table")); a.add_argument("out"); a.add_argument("cache", nargs="?"); a.add_argument("--part", nargs=2, type=int, default=(0, 1)); a.add_argument("--seeds", nargs="+", type=int, default=range(101, 111)); a = a.parse_args()
    if a.run == "table":
        return table(a.out)
    sc.K, sc.SIZE = RIG_K, RIG_SIZE; sr.use(2)
    if a.run == "same":  # held at the true focal length this must be surface.solve, to the last digit
        F, pairs, _ = record(64, 45, 11, a.out, 1.0); s0 = first_start(11); x, y = solve(F, pairs, sc.K, *s0, False), sf.solve(F, pairs, sc.K, *s0)
        return print("same as surface.solve:", np.array_equal(x[0], y[0]) and np.array_equal(x[1], y[1]), np.abs(x[1] - y[1]).max())
    done = finished(a.out)
    for k, job in enumerate((*l, s) for s in a.seeds for l in LIDARS["os1"]):
        if k % a.part[1] != a.part[0] or (job[0], job[3], 1, "true f, held") in done:
            continue
        for r in run(*job, a.cache):
            if tuple(r["key"]) not in done:
                write(a.out, a.part, r)


if __name__ == "__main__":
    cv2.setNumThreads(1)
    main()
