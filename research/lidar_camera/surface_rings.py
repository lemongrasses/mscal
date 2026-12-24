"""Trial only (ADR-0010, stage C): version 2 of the picture points, the surface follows the rings (RINGS.md). surface.py is version 1 and stays as it is.
  surface_rings.use(1) or use(2) chooses; frames must be RingFrame, which keep the laser number of every point."""
import numpy as np

import nid
import surface as sf

VERSION_1 = sf.planes


class RingFrame(nid.Frame):
    def __init__(self, img, cloud):
        super().__init__(img, cloud); self.L = cloud[:, 4].astype(int); self.cls = self.allow = None  # cls, allow: only for the question which surfaces carry the answer
        P = self.P; el = np.arctan2(P[:, 2], np.hypot(P[:, 0], P[:, 1])); mid = np.sort([np.median(el[self.L == k]) for k in np.unique(self.L)])
        az = np.arctan2(P[:, 1], P[:, 0]); step = np.concatenate([np.abs(np.diff(np.sort(az[self.L == k]))) for k in np.unique(self.L)])
        self.ring, self.column = float(np.median(np.diff(mid))), float(np.median(step[step > 1e-4]))  # rad, between rings and between columns


def planes(frame, K, E, u, near=None, k=4):
    """The surface under each pixel: a plane through 4 visible points of each of the three rings nearest to it, one above and one below at least. Same limits as version 1. "Sideways" is along the picture's rows."""
    none = np.zeros((len(u), 3)), np.zeros((len(u), 3)), np.zeros(len(u), bool); s = frame.visible(K, *E)
    if len(s) < 3 * k:
        return none
    a, b, _, _ = frame.project(K, *E, frame.P[s]); L = frame.L[s]; up = 2 * frame.ring * K[1, 1]; side = max(frame.ring, 3 * frame.column) * K[0, 0]
    rows, idx = [], []
    for r in np.unique(L):
        j = np.flatnonzero(L == r)
        if len(j) < k:
            continue
        j = j[np.argsort(a[j])]; i = np.clip(np.searchsorted(a[j], u[:, 0])[:, None] + np.arange(-k, k), 0, len(j) - 1); d = np.abs(a[j][i] - u[:, :1])
        d[:, 1:][i[:, 1:] == i[:, :-1]] = np.inf  # the end of a ring, not twice the same point
        q = np.argsort(d, axis=1)[:, :k]; far = np.take_along_axis(d, q, 1)[:, -1]; p = j[np.take_along_axis(i, q, 1)]
        dv = b[p].mean(1) - u[:, 1]; rows.append(np.where((far <= side) & (np.abs(dv) <= up), dv, np.inf)); idx.append(p)
    if len(rows) < 3:
        return none
    dv, idx = np.array(rows), np.array(idx); o = np.argsort(np.abs(dv), axis=0)[:3]; v3 = np.take_along_axis(dv, o, 0)
    ok = np.isfinite(v3).all(0) & (v3.min(0) <= 0) & (v3.max(0) >= 0)
    i = np.concatenate([idx[o[m], np.arange(len(u))] for m in range(3)], 1); P = frame.P[s][i]
    c = P.mean(1); _, sv, V = np.linalg.svd(P - c[:, None], full_matrices=False); n = V[:, 2]; r = np.linalg.norm(c, axis=1)
    ok &= (sv[:, 2] / np.sqrt(3 * k) < .02 + .002 * r) & (sv[:, 1] > .05 * sv[:, 0]) & (np.abs((n * c).sum(1)) > .1 * r)
    if frame.allow is not None:
        ok &= np.isin(frame.cls[s][i], frame.allow).all(1)
    frame.used = np.unique(L[i[ok]])  # rings that carried a surface in this call
    return c, n, ok


def use(version):
    sf.planes = {1: VERSION_1, 2: planes}[version]
