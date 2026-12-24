"""Trial only (KI-45): the old and the new test for hidden points against the truth of the synthetic scene, by HIDDEN.md.  python3 hidden_truth.py OUT.jsonl --seeds 21 22 ... [--part I N]"""
import argparse
import time

import cv2
import numpy as np

import hidden_rings as hr
import nid
import rings_synth as rs
import scene as sc
from common import finished, write
from standing import places

CAMERAS = {"600 px": (sc.K, sc.SIZE), "2400 px": (rs.RIG_K, rs.RIG_SIZE)}
LIDARS = rs.LIDARS["os1"] + rs.LIDARS["os0"][1:]
BANDS = ((0, 5), (5, 10), (10, 20), (20, 40), (40, 100))


def truth(s, pose, f, j, z):
    """Which of the points j are hidden from the camera by the scene itself, by more than the margin; what each lies on; which lie next to a jump."""
    X = (f.P @ rs.KNOWN[0].T + rs.KNOWN[1]); d = X[j]; l, _, _ = s.cast(pose[1], d @ pose[0].T)  # d has depth z: l = 1 at the point itself
    hidden = l * z * 1.03 + .1 < z; o = rs.KNOWN[1] @ pose[0].T + pose[1]; W = X @ pose[0].T + pose[1]; on = rs.classes(s, W); _, who, _ = s.cast(o, W - o)
    r = np.linalg.norm(f.P, axis=1); ids = np.unique(f.L); col = np.round((np.arctan2(f.P[:, 1], f.P[:, 0]) + np.pi) / f.column).astype(int); G = np.full((ids.max() + 3, col.max() + 3), -1); G[f.L + 1, col + 1] = np.arange(len(r)); edge = np.zeros(len(r), bool)
    for a, b in ((0, 1), (0, -1), (1, 0), (-1, 0)):
        n = G[f.L + 1 + a, col + 1 + b]; outside = (f.L + a < 0) | (f.L + a > ids.max()) if a else np.zeros(len(r), bool)
        edge |= ~outside & (n < 0) | (n >= 0) & (who[n] != who) & (np.abs(r[n] - r) > .03 * r + .1)
    return hidden, on[j], edge[j]


def main():
    a = argparse.ArgumentParser(); a.add_argument("out"); a.add_argument("--seeds", nargs="+", type=int, required=True); a.add_argument("--part", nargs=2, type=int, default=(0, 1)); a = a.parse_args(); done = finished(a.out)
    jobs = [(s, l, c) for s in a.seeds for l in LIDARS for c in CAMERAS]
    for seed, (name, rings, fov), cam in jobs[a.part[0]::a.part[1]]:
        if (cam, name, seed) in done:
            continue
        K, size = CAMERAS[cam]; s = sc.Scene(seed, sc.Options(same=.5, rings=rings, fov=fov, kind="full")); count = {}; ms = {"old": 0.0, "new": 0.0}; P = places(seed, 10, 1, "all axes")
        for i, p in enumerate(P):
            f = hr.Frame(np.zeros((size[1], size[0]), np.uint8), s.cloud(*p, i)); _, _, z, ok = f.project(K, *rs.KNOWN, f.P); j = np.flatnonzero(ok); hidden, on, edge = truth(s, p, f, j, z[j]); keep = {}
            for w in ("old", "new"):
                hr.use(w); t0 = time.time(); keep[w] = np.isin(j, f.visible(K, *rs.KNOWN)); ms[w] += 100 * (time.time() - t0)
            for what in ("ground", "wall", "things", "edge"):
                m = edge if what == "edge" else (on == what) & ~edge
                for lo, hi in BANDS:
                    q = m & (z[j] >= lo) & (z[j] < hi); c = count.setdefault(f"{what} {lo}-{hi}", [0] * 6)
                    for n, x in enumerate((q & ~hidden, q & ~hidden & ~keep["old"], q & ~hidden & ~keep["new"], q & hidden, q & hidden & keep["old"], q & hidden & keep["new"])):
                        c[n] += int(x.sum())
            g = on == "ground"; c = count.setdefault("all ground", [0] * 3); c[0] += int(g.sum()); c[1] += int((g & keep["old"]).sum()); c[2] += int((g & keep["new"]).sum())
        write(a.out, a.part, dict(key=[cam, name, seed], count=count, ms=ms))


if __name__ == "__main__":
    cv2.setNumThreads(1)
    main()
