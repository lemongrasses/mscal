"""Trial only (ADR-0010): the turn between two places from the pictures alone, as a check of the LiDAR's turn; the rule is TURN_CHECK.md.
  python3 turn_check.py OUT.jsonl CACHE_FOLDER --seeds 21 22 ... [--part I N]"""
import argparse
import pathlib
import time

import cv2
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation as Rot

import rings_synth as rs
import scene as sc
import surface as sf
import surface_rings as sr
from common import diff, finished, first_start, write
from standing import places

LEVELS = ((0, 0), (.02, .5), (.05, 1), (.1, 4))  # degrees, cm between two places


def camera_turn(a, b, K):
    """R of p_b = R p_a + t from matched pixels alone, refined on the distances to the epipolar lines, and its largest calculated standard deviation [deg]."""
    if len(a) < 30:
        return None
    cv2.setRNGSeed(1); E, ok = cv2.findEssentialMat(a, b, K, cv2.RANSAC, .9999, 1.0)
    if E is None or E.shape != (3, 3):
        return None
    _, R, t, _ = cv2.recoverPose(E, a, b, K, mask=ok.copy()); t = t.ravel(); s = ok.ravel() > 0; Ki = np.linalg.inv(K)
    x, y = (np.column_stack([p[s], np.ones(s.sum())]) @ Ki.T for p in (a, b)); side = np.linalg.svd(t[None])[2][1:]  # two directions across t

    def res(q):
        M = Rot.from_rotvec(q[:3]).as_matrix() @ R; v = t + q[3] * side[0] + q[4] * side[1]; v = v / np.linalg.norm(v)
        F = np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]]) @ M; l, m = x @ F.T, y @ F
        return K[0, 0] * np.einsum("ij,ij->i", y, l) / np.sqrt((l[:, :2] ** 2).sum(1) + (m[:, :2] ** 2).sum(1))  # Sampson, pixels

    g = least_squares(res, np.zeros(5), loss="cauchy", f_scale=.5, x_scale=[.001, .001, .001, .05, .05]); r = res(g.x)
    C = np.linalg.pinv(g.jac.T @ g.jac)[:3, :3] * (1.48 * np.median(np.abs(r))) ** 2
    return Rot.from_rotvec(g.x[:3]).as_matrix() @ R, float(np.degrees(np.sqrt(np.linalg.eigvalsh(C)[-1])))


def compare(turns):
    """turns: (camera turn, its standard deviation, LiDAR turn). The one mounting turn X that fits R_cam X = X R_lidar best, what is left per pair [deg], and the difference in size [deg]."""
    A = np.array([Rot.from_matrix(c).as_rotvec() for c, _, _ in turns]); L = np.array([Rot.from_matrix(l).as_rotvec() for _, _, l in turns]); w = 1 / np.array([s for _, s, _ in turns])
    U, _, V = np.linalg.svd((A * w[:, None] ** 2).T @ L); X = U @ np.diag([1, 1, np.linalg.det(U @ V)]) @ V
    left = lambda Y: np.degrees(np.array([Rot.from_matrix(c.T @ Y @ l @ Y.T).as_rotvec() for c, _, l in turns]))
    g = least_squares(lambda q: (left(Rot.from_rotvec(q).as_matrix() @ X) * w[:, None]).ravel(), np.zeros(3), loss="cauchy", f_scale=2.0, x_scale=.001); X = Rot.from_rotvec(g.x).as_matrix() @ X
    return X, np.linalg.norm(left(X), axis=1), np.degrees(np.abs(np.linalg.norm(A, axis=1) - np.linalg.norm(L, axis=1)))


def run(seed, folder):
    P = places(seed, 10, 1, "all axes"); W = [sf.mul(p, rs.KNOWN) for p in P]; cams = None
    for name, rings, fov in rs.LIDARS["os1"]:
        s = sc.Scene(seed, sc.Options(same=.5, rings=rings, fov=fov, kind="full")); I, M = rs.pictures(s, P, "full", seed, folder)
        if cams is None:
            cams = {k: camera_turn(*m, sc.K) for k, m in M.items()}
        F = [sr.RingFrame(I[i], s.cloud(*p, i)) for i, p in enumerate(P)]; target = [sf.Target(f.P) for f in F]; g = np.random.default_rng([seed, 77]); reg = {}
        for j in range(10):
            for i in range(j):  # as rings_synth.py
                T = sf.mul(sf.inv(W[j]), W[i]); w = g.normal(0, .01, 3); v = g.normal(0, .05, 3); reg[i, j] = sf.register(target[j], F[i].P, sf.mul((Rot.from_rotvec(w).as_matrix(), v), T))[0]
        for level, (deg, cm) in enumerate(LEVELS):
            t0 = time.time(); g = np.random.default_rng([seed, 88]); e = []
            for _ in P:  # one error per place, as standing.py
                u, v = g.standard_normal(3), g.standard_normal(3); e.append((Rot.from_rotvec(np.radians(deg) / np.sqrt(2) * u / np.linalg.norm(u)).as_matrix(), cm / 100 / np.sqrt(2) * v / np.linalg.norm(v)))
            T = {(i, j): sf.mul(sf.inv(e[j]), sf.mul(R, e[i])) for (i, j), R in reg.items()}; keys = [k for k in T if cams[k] is not None]
            X, left, size = compare([(*cams[k], T[k][0]) for k in keys])
            sr.use(2); R, t, info = sf.solve(F, [(*k, T[k], *M[k]) for k in T], sc.K, *first_start(seed))
            true = {k: sf.mul(sf.inv(P[k[1]]), P[k[0]])[0] for k in keys}; z = np.zeros(3)
            write_row = dict(key=[name, seed, level], pairs=[list(map(int, k)) for k in keys], matches=[len(M[k][0]) for k in keys], left=left.tolist(), size=size.tolist(), sd=[cams[k][1] for k in keys],
                             camera_error=[diff((cams[k][0], z), (true[k], z))[0] for k in keys], lidar_error=[diff((T[k][0], z), (sf.mul(sf.inv(W[k[1]]), W[k[0]])[0], z))[0] for k in keys],
                             turn=[float(np.degrees(Rot.from_matrix(true[k]).magnitude())) for k in keys], mounting_error=diff((X, z), (sc.R_TRUE, z))[0], mounting_against_answer=diff((X, z), (R, z))[0], answer=info["median_px"] is not None, error=diff((R, t), rs.KNOWN), s=round(time.time() - t0, 1))
            yield write_row


def main():
    a = argparse.ArgumentParser(); a.add_argument("out"); a.add_argument("cache", type=pathlib.Path); a.add_argument("--seeds", nargs="+", type=int, required=True); a.add_argument("--part", nargs=2, type=int, default=(0, 1)); a = a.parse_args()
    sc.K, sc.SIZE = rs.RIG_K, rs.RIG_SIZE; done = finished(a.out)
    for seed in a.seeds[a.part[0]::a.part[1]]:
        if ("OS1-128", seed, len(LEVELS) - 1) not in done:
            for r in run(seed, a.cache):
                if tuple(r["key"]) not in done:
                    write(a.out, a.part, r)


if __name__ == "__main__":
    cv2.setNumThreads(1)
    main()
