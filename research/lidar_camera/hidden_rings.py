"""Trial only (ADR-0010, KI-45): a point is hidden when a surface of the LiDAR's own neighbouring returns lies in front of it, by HIDDEN.md.
nid.Frame.visible() is the old test and stays as it is. hidden_rings.use("old") or use("new") chooses for frames of the class Frame."""
import numpy as np
from scipy.spatial import cKDTree

import surface_rings as sr

JUMP = np.radians(2.0)  # neighbours are not joined when the line between them runs closer than this to the beam
WHICH = "new"


def joined(P, a, b):
    """Are the points a and b neighbours on one surface?"""
    d = P[b] - P[a]; m = P[b] + P[a]; c = np.abs(np.einsum("ij,ij->i", d, m)) / np.maximum(np.linalg.norm(d, axis=1) * np.linalg.norm(m, axis=1), 1e-12)
    return c < np.cos(JUMP)


def mesh(P, row, col, close):
    """Triangles between neighbouring returns. row, col: place of every point in the LiDAR's grid; close: the last column is next to the first."""
    G = np.full((row.max() + 1, col.max() + 1), -1); r = np.linalg.norm(P, axis=1); o = np.argsort(-r); G[row[o], col[o]] = o  # the nearest if several share a place
    H = np.roll(G, -1, 1); G2 = np.where(H >= 0, H, np.roll(G, -2, 1))  # next return on the ring, one empty column allowed
    if not close:
        G2[:, -1] = -1; G2[:, -2] = H[:, -2]
    a, b, c, d = (x.ravel() for x in (G[:-1], G2[:-1], G[1:], G2[1:])); out = []
    full = (a >= 0) & (b >= 0) & (c >= 0) & (d >= 0)

    def add(s, x, y, z):
        s = np.flatnonzero(s & (x >= 0) & (y >= 0) & (z >= 0)); x, y, z = x[s], y[s], z[s]; k = joined(P, x, y) & joined(P, y, z) & joined(P, z, x)
        out.append(np.column_stack([x, y, z])[k]); done = np.zeros(len(a), bool); done[s[k]] = True
        return done

    one, two = add(full, a, b, c), add(full, b, d, c); rest = full & ~one & ~two  # the other diagonal only where the first gave nothing
    add(rest, a, b, d); add(rest, a, d, c)
    for x, y, z in ((a, b, c), (b, d, c), (a, b, d), (a, d, c)):  # one corner has no return
        add(~full, x, y, z)
    return np.concatenate(out)


def rims(P, row, col, close, height, step):
    """At a jump the surface in front goes on for one ring spacing (one column sideways): its true edge lies somewhere in that gap.
    height: elevation of every ring [rad], step: one column [rad]. Returns the added vertices and triangles; vertex numbers go on after those of P."""
    r = np.linalg.norm(P, axis=1); n = len(P); G = np.full((row.max() + 1, col.max() + 1), -1); o = np.argsort(-r); G[row[o], col[o]] = o; r = np.r_[r, np.inf]  # r[-1]: no return
    rows, cols = G.shape; a = G.ravel(); at = np.flatnonzero(a >= 0); a = a[at]; y, x = np.divmod(at, cols); az = np.arctan2(P[a, 1], P[a, 0]); el = np.arctan2(P[a, 2], np.hypot(P[a, 0], P[a, 1])); place = np.full(rows * cols, -1); place[at] = np.arange(len(a))

    def neighbour(dy, dx):
        yy, xx = y + dy, x + dx; inside = (yy >= 0) & (yy < rows) & (close | (xx >= 0) & (xx < cols)); return np.where(inside, G[np.clip(yy, 0, rows - 1), xx % cols], -2)  # -1: no return, -2: outside

    def step_to(dy, dx):
        q = neighbour(dy, dx)
        if dx:  # one empty column allowed, as in mesh()
            q = np.where(q == -1, neighbour(dy, 2 * dx), q)
        ok = q >= 0; ok[ok] = joined(P, a[ok], q[ok])
        return q, ok

    sides = ((1, 0), (-1, 0), (0, 1), (0, -1)); N = {d: step_to(*d) for d in sides}; new, V, inv = [], {}, 1 / r[a]
    def along(d):  # which way 1/range goes on, from the joined neighbour on the other side; the same range if there is none
        q, ok = N[-d[0], -d[1]]; return np.where(ok, inv - 1 / r[np.where(ok, q, 0)], 0)

    def vertex(s, el, az, f):
        w = 1 / np.clip(f, .5 / r[a[s]], 2 / r[a[s]])[:, None] * np.column_stack([np.cos(el) * np.cos(az), np.cos(el) * np.sin(az), np.sin(el)]); k = n + sum(map(len, new)); new.append(w); out = np.full(len(a), -1); out[s] = np.arange(k, k + len(s)); return out

    level = lambda s, dy: height[np.clip(y[s] + dy, 0, rows - 1)] if dy else el[s]
    for d in sides:
        q, ok = N[d]; s = np.flatnonzero(~ok & (q != -2) & (r[q] > r[a])); V[d] = vertex(s, level(s, d[0]), az[s] + d[1] * step, inv[s] + along(d)[s])
    T = []; take = lambda *c: T.append(np.column_stack(c)[np.all([k >= 0 for k in c], 0)])
    for d in sides:  # between two joined neighbours along the rim
        for e in (((0, 1),) if d[0] else ((1, 0),)):
            q, ok = N[e]; m = np.where(ok, place[np.where(ok, row[np.where(ok, q, 0)] * cols + col[np.where(ok, q, 0)], 0)], -1); good = m >= 0; b = np.where(good, a[np.where(good, m, 0)], -1); w = np.where(good, V[d][np.where(good, m, 0)], -1); v = V[d]
            take(a, v, b); take(np.where(v >= 0, v, -1), w, b); take(np.where(v < 0, a, -1), w, b)
    for dy in (1, -1):  # corners
        for dx in (1, -1):
            v, w = V[dy, 0], V[0, dx]; s = np.flatnonzero((v >= 0) & (w >= 0)); c = vertex(s, level(s, dy), az[s] + dx * step, inv[s] + along((dy, 0))[s] + along((0, dx))[s]); take(a, v, c); take(a, c, w)
    return np.concatenate(new), np.concatenate(T)


def visible(frame, K, R, t, margin=.03):
    """As nid.Frame.visible(), same margin: 3 % and 10 cm."""
    u, v, z, ok = frame.project(K, R, t, frame.P); j = np.flatnonzero(ok); X, Y, D, _ = frame.project(K, R, t, frame.vertices)
    if not len(j):
        return j
    T = frame.mesh; T = T[(np.isfinite(D[T])).all(1)]; U, V = X[T], Y[T]
    T = T[(U.max(1) > 0) & (V.max(1) > 0) & (U.min(1) < frame.size[0]) & (V.min(1) < frame.size[1])]; U, V, Z = X[T], Y[T], 1 / D[T]
    mid = np.column_stack([U.max(1) + U.min(1), V.max(1) + V.min(1)]) / 2; reach = np.hypot(U.max(1) - U.min(1), V.max(1) - V.min(1)) / 2 + 1e-6
    q = cKDTree(np.column_stack([u[j], v[j]])).query_ball_point(mid, reach, return_sorted=False); n = np.fromiter(map(len, q), int, len(q))
    if not n.sum():
        return j
    k = np.concatenate([np.asarray(x, int) for x in q if x]); m = np.repeat(np.arange(len(q)), n); pu, pv, U, V, Z = u[j][k], v[j][k], U[m], V[m], Z[m]
    e = (U[:, 1] - U[:, 0]) * (V[:, 2] - V[:, 0]) - (U[:, 2] - U[:, 0]) * (V[:, 1] - V[:, 0])
    with np.errstate(divide="ignore", invalid="ignore"):
        b = ((pu - U[:, 0]) * (V[:, 2] - V[:, 0]) - (U[:, 2] - U[:, 0]) * (pv - V[:, 0])) / e; c = ((U[:, 1] - U[:, 0]) * (pv - V[:, 0]) - (pu - U[:, 0]) * (V[:, 1] - V[:, 0])) / e
        front = 1 / ((1 - b - c) * Z[:, 0] + b * Z[:, 1] + c * Z[:, 2])  # 1/depth is linear in the picture
        hide = (b >= 0) & (c >= 0) & (b + c <= 1) & (front * (1 + margin) + .1 < z[j][k])
    gone = np.zeros(len(j), bool); gone[k[hide]] = True
    return j[~gone]


class Frame(sr.RingFrame):
    """A frame that knows its mesh; laser numbers in column 4 of the cloud."""
    def __init__(self, img, cloud):
        super().__init__(img, cloud); P = self.P; el = np.arctan2(P[:, 2], np.hypot(P[:, 0], P[:, 1])); ids = np.unique(self.L); order = np.argsort([np.median(el[self.L == k]) for k in ids])
        row = np.empty(len(ids), int); row[order] = np.arange(len(ids)); az = np.arctan2(P[:, 1], P[:, 0]) + np.pi; n = int(round(2 * np.pi / self.column))
        r, c = row[np.searchsorted(ids, self.L)], np.round(az / (2 * np.pi) * n).astype(int) % n
        height = np.empty(len(ids)); height[row] = [np.median(el[self.L == k]) for k in ids]
        self.build(r, c, True, height, 2 * np.pi / n)

    def build(self, row, col, close, height, step):
        T = mesh(self.P, row, col, close); extra, rim = rims(self.P, row, col, close, height, step)
        self.vertices = np.vstack([self.P, extra]); self.mesh = np.vstack([T, rim]); self.kept = {}

    def visible(self, K, R, t, *a, **k):
        if WHICH == "old":
            return super().visible(K, R, t, *a, **k)
        key = (R.tobytes(), np.asarray(t).tobytes(), K.tobytes())
        if self.kept.get("key") != key:  # the picture points ask many times for the same pose
            self.kept = dict(key=key, s=visible(self, K, R, t))
        return self.kept["s"]


def use(which):
    global WHICH
    assert which in ("old", "new"); WHICH = which
