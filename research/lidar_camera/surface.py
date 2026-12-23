"""Trial only (ADR-0010, second method): picture points held to the LiDAR's surfaces. No intensity is used.
Written from the ideas of Park et al. 2020 and SceneCalib 2023 (papers only, no code of theirs).

A point seen in picture i is put on the surface that scan i measured there, moved to view j by the LiDAR's own motion (scan against scan), and compared with where picture j shows it.
Needs: two or more views that see the same things from places some way apart. One view alone, or views that only turn, say nothing about the shift."""
import cv2
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation as Rot

import nid


def inv(T):
    return T[0].T, -T[0].T @ T[1]


def mul(A, B):
    return A[0] @ B[0], A[0] @ B[1] + A[1]


def thin(P, cell):
    """One point (the mean) per cube."""
    _, k, n = np.unique(np.floor(P / cell).astype(int), axis=0, return_inverse=True, return_counts=True)
    return np.stack([np.bincount(k, P[:, a]) / n for a in range(3)], 1)


class Target:
    """A scan with normals, for register()."""
    def __init__(self, P, cell=.15, k=12, reach=60.0):
        P = thin(P[np.linalg.norm(P, axis=1) < reach], cell); self.tree = cKDTree(P)
        d, i = self.tree.query(P, k); q = P[i] - P[i].mean(1, keepdims=True)
        _, s, V = np.linalg.svd(q, full_matrices=False)
        self.P, self.n = P, V[:, 2]
        self.good = (s[:, 2] < .15 * s[:, 1]) & (s[:, 1] > .1 * s[:, 0]) & (d[:, -1] < 2.0)


def register(target, source, T, rounds=30, cell=.3):
    """T such that p_target = T p_source: point to plane, from the start value T. Returns T and the median distance to the planes [m]."""
    S = thin(source[np.linalg.norm(source, axis=1) < 60], cell); R, t = T; far = 1.0
    for _ in range(rounds):
        q = S @ R.T + t; d, i = target.tree.query(q, distance_upper_bound=far); ok = np.isfinite(d); ok[ok] = target.good[i[ok]]
        n, e = target.n[i[ok]], np.einsum("ij,ij->i", target.n[i[ok]], q[ok] - target.P[i[ok]])
        s = max(1.5 * np.median(np.abs(e)), .01); w = 1 / (1 + (e / s) ** 2)
        J = np.hstack([np.cross(q[ok], n), n]); x = np.linalg.solve((J * w[:, None]).T @ J, -(J * w[:, None]).T @ e)
        D = Rot.from_rotvec(x[:3]).as_matrix(); R, t = D @ R, D @ t + x[3:]; far = max(far * .8, .25)
        if np.linalg.norm(x) < 1e-5:
            break
    return (R, t), float(np.median(np.abs(e)))


def features(img):
    return cv2.SIFT_create(4000, contrastThreshold=.02).detectAndCompute(img, None)


def matches(fa, fb, K):
    """Pixels in a and b of the same thing: nearest in both directions, clearly better than the second, and one common motion of the camera (nothing of the calibration asked for enters)."""
    (ka, da), (kb, db) = fa, fb
    if da is None or db is None or min(len(da), len(db)) < 50:
        return np.zeros((0, 2)), np.zeros((0, 2))
    m = cv2.BFMatcher(cv2.NORM_L2); back = {q.queryIdx: q.trainIdx for q, in m.knnMatch(db, da, 1)}
    good = [p for p, q in m.knnMatch(da, db, 2) if p.distance < .75 * q.distance and back.get(p.trainIdx) == p.queryIdx]
    a, b = np.float64([ka[g.queryIdx].pt for g in good]).reshape(-1, 2), np.float64([kb[g.trainIdx].pt for g in good]).reshape(-1, 2)
    if len(a) < 20:
        return a[:0], b[:0]
    cv2.setRNGSeed(1); _, ok = cv2.findEssentialMat(a, b, K, cv2.RANSAC, .9999, 1.0)
    ok = ok.ravel() > 0
    return a[ok], b[ok]


def planes(frame, K, E, u, near=25.0, k=8):
    """The surface under each pixel: a plane through the k visible LiDAR points nearest to it in the picture. Returns (point, normal) in LiDAR axes and which are usable."""
    s = frame.visible(K, *E)
    if not len(s):  # the pose has run away: nothing left in the picture
        return np.zeros((len(u), 3)), np.zeros((len(u), 3)), np.zeros(len(u), bool)
    a, b, _, _ = frame.project(K, *E, frame.P[s]); tree = cKDTree(np.column_stack([a, b]))
    d, i = tree.query(u, k); ok = d[:, -1] < near; i = np.where(ok[:, None], i, 0)
    P = frame.P[s][i]; c = P.mean(1); _, sv, V = np.linalg.svd(P - c[:, None], full_matrices=False); n = V[:, 2]
    r = np.linalg.norm(c, axis=1)
    ok &= (sv[:, 2] / np.sqrt(k) < .02 + .002 * r) & (sv[:, 1] > .05 * sv[:, 0]) & (np.abs((n * c).sum(1)) > .1 * r)  # flat, not one ring only, not seen edge-on
    return c, n, ok


def solve(frames, pairs, K, R, t, scales=(16, 16, 8, 8, 4, 4, 2, 2, 1, 1, 1)):
    """frames: nid.Frame list; pairs: (i, j, T_lidar_j_from_i, pixels in i, pixels in j). Improves the start value.
    Returns R, t and a dict: residuals used, their median [px], standard deviations by direction (calculated, advisory)."""
    E = (R, t); Ki = np.linalg.inv(K); info = {}
    for scale in scales:
        data = []
        for i, j, T, a, b in pairs:
            for f, M, p, q in ((frames[i], T, a, b), (frames[j], inv(T), b, a)):  # both ways: each picture's points on its own scan
                if len(p) < 8:
                    continue
                c, n, ok = planes(f, K, E, p)
                data.append((np.column_stack([p, np.ones(len(p))])[ok] @ Ki.T, q[ok], c[ok], n[ok], np.broadcast_to(M[0], (ok.sum(), 3, 3)), np.broadcast_to(M[1], (ok.sum(), 3))))
        ray, q, c, n, MR, Mt = (np.concatenate(x) for x in zip(*data))

        def res(x, s=slice(None)):
            Rx, tx = nid.apply(x, *E); o = -Rx.T @ tx; d = ray[s] @ Rx
            l = np.einsum("ij,ij->i", n[s], c[s] - o) / np.einsum("ij,ij->i", n[s], d)
            X = np.einsum("nij,nj->ni", MR[s], o + l[:, None] * d) + Mt[s]
            Y = X @ Rx.T + tx; z = np.maximum(Y[:, 2], .1)
            return np.column_stack([K[0, 0] * Y[:, 0] / z + K[0, 2], K[1, 1] * Y[:, 1] / z + K[1, 2]]) - q[s]

        keep = np.linalg.norm(res(np.zeros(6)), axis=1) < 6 * scale
        if keep.sum() < 30:
            return *E, dict(used=int(keep.sum()), median_px=None, sd=None)
        g = least_squares(lambda x: res(x, keep).ravel(), np.zeros(6), loss="cauchy", f_scale=scale, x_scale=nid.STEP)
        E = nid.apply(g.x, *E); r = np.linalg.norm(res(g.x, keep), axis=1)
        C = np.linalg.pinv(g.jac.T @ g.jac) * np.median(r) ** 2
        info = dict(used=int(keep.sum()), median_px=float(np.median(r)), sd=(np.sqrt(np.diag(C)) * np.r_[np.degrees([1, 1, 1]), 100, 100, 100]).tolist())
    return *E, info
