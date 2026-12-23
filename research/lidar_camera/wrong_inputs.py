"""Trial only (ADR-0010, stage B): fits that are told something wrong, by the list in WRONG_INPUTS.md.  python3 wrong_inputs.py OUT.jsonl [--part I N]"""
import argparse
import time

import cv2
import numpy as np
from scipy.spatial.transform import Rotation as Rot

import checks
import nid
import scene as sc
from common import diff, finished, first_start, over, write
from scenes import SCENES

SPEED, TURN = 1.0, np.radians(20)  # m/s forward, rad/s
LEFT, BOTH = (-1, -1, -1, -1, -1), (-1, 1, -1, 1, -1)  # turning to the left is negative about y (down)
# name: focal factor, centre x, centre y [px], offset [s], turns (None = standing)
INPUTS = {"focal +1 %": (1.01, 0, 0, 0, None), "focal -1 %": (.99, 0, 0, 0, None), "centre x +10": (1, 10, 0, 0, None), "centre x -10": (1, -10, 0, 0, None),
          "centre y +10": (1, 0, 10, 0, None), "centre y -10": (1, 0, -10, 0, None), "none, left and right": (1, 0, 0, 0, BOTH)}
for ms in (10, -10, 30, -30):
    INPUTS[f"time {ms:+d} ms, left"] = (1, 0, 0, ms / 1000, LEFT)
    INPUTS[f"time {ms:+d} ms, left and right"] = (1, 0, 0, ms / 1000, BOTH)


def frames(scene, offset, turns, n=5):
    """Scene.frames, but the scan is taken `offset` seconds after the picture while the rig moves."""
    g = np.random.default_rng([scene.seed, 3]); out = []
    for i in range(n):
        R = Rot.from_euler("yxz", g.uniform(-1, 1, 3) * [12, 3, 3] * (i > 0), degrees=True).as_matrix()
        p = g.uniform(-1, 1, 3) * [.8, .2, .5] * (i > 0)
        w = turns[i] * TURN if turns else 0.0; v = SPEED if turns else 0.0
        Rl = R @ Rot.from_rotvec([0, w * offset, 0]).as_matrix(); pl = p + R @ np.array([0, 0, v * offset])
        out.append(nid.Frame(scene.picture(R, p, i), scene.cloud(Rl, pl, i)))
    return out


def main():
    a = argparse.ArgumentParser(); a.add_argument("out"); a.add_argument("--part", nargs=2, type=int, default=(0, 1)); a = a.parse_args()
    done = finished(a.out)
    for k, (name, seed, inp) in enumerate((n, s, i) for n in ("64 lines", "32 lines") for s in (1, 2, 3, 4) for i in INPUTS):
        if k % a.part[1] != a.part[0] or (name, seed, inp) in done:
            continue
        t0 = time.time()
        focal, cx, cy, offset, turns = INPUTS[inp]
        K = sc.K * [[focal], [focal], [1]] + [[0, 0, cx - sc.K[0, 2] * (focal - 1)], [0, 0, cy - sc.K[1, 2] * (focal - 1)], [0, 0, 0]]
        F = frames(sc.Scene(seed, sc.Options(**{"same": .5, **SCENES[name]})), offset, turns)
        s0 = first_start(seed)
        ans = nid.solve(F, K, *s0)[:2]
        h = checks.halves(F, K, *s0)
        o = checks.other_starts(F, K, *ans)
        nf = checks.near_far(F, K, *ans)
        lr = [nid.solve(F[i::2], K, *s0)[:2] for i in (0, 1)] if turns == BOTH else None
        r = dict(key=[name, seed, inp], error=diff(ans, (sc.R_TRUE, sc.T_TRUE)), halves=diff(*h), starts=[diff(q, ans) for q in o],
                 near_far=None if nf is None else diff(nf, ans), left_right=None if lr is None else diff(*lr))
        r["refused_by"] = [n for n, bad in (("halves", over(r["halves"], .3, 5)), ("starts", any(over(d, .3, 5) for d in r["starts"])), ("near_far: not known", nf is None),
                                            ("near_far", nf is not None and over(r["near_far"], .5, 10)), ("left_right", lr is not None and over(r["left_right"], .3, 5))) if bad]
        r["s"] = round(time.time() - t0, 1)
        write(a.out, a.part, r)


if __name__ == "__main__":
    cv2.setNumThreads(1)
    main()
