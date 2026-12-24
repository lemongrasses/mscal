"""Trial only (ADR-0010): NID on one dense survey scan against a pose made by hand; the rule is FARO.md.
faro.py <data folder> <folder with lift.py and the picks> <out> hand | nid [--part i n]"""
import argparse
import json
import pathlib
import sys
import time

import cv2
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation as Rot

import nid
from kitti_run import start

K = np.array([[2242.45, 0, 1579.98], [0, 2242.69, 1172.42], [0, 0, 1]])
D = np.array([-0.0272569, 0.00207913, -0.00411347, -0.00208982, -0.00291759])
FIT = [0, 2, 3, 4, 8, 11, 13, 14, 18, 19]  # the other ten are held back
SMALL = 3  # the picture is made three times smaller
STARTS = 20


def view():
    """The turn of the drawn view the points were picked in: right, down, forward."""
    a, e = np.radians(-80), np.radians(12)
    f = np.array([np.cos(e) * np.cos(a), np.cos(e) * np.sin(a), np.sin(e)]); r = np.cross(f, [0, 0, 1]); r /= np.linalg.norm(r)
    return np.stack([r, np.cross(f, r), f])


def off(R, t, P, uv):
    q = P @ R.T + t
    return np.stack([K[0, 0] * q[:, 0] / q[:, 2] + K[0, 2], K[1, 1] * q[:, 1] / q[:, 2] + K[1, 2]], 1) - uv


def by_hand(P, uv):
    """The pose with the smallest squared distances in the picture; begins at the drawn view."""
    R0 = view()
    r = least_squares(lambda x: off(Rot.from_rotvec(x[:3]).as_matrix() @ R0, x[3:], P, uv).ravel(), np.zeros(6), x_scale=[.01, .01, .01, .1, .1, .1])
    return Rot.from_rotvec(r.x[:3]).as_matrix() @ R0, r.x[3:]


def place(R, t):
    return -R.T @ t


def between(p, q):
    """Turn between two poses [deg], distance between the two camera places [cm]."""
    return np.degrees(Rot.from_matrix(p[0] @ q[0].T).magnitude()), 100 * float(np.linalg.norm(place(*p) - place(*q)))


def main():
    a = argparse.ArgumentParser(); a.add_argument("data", type=pathlib.Path); a.add_argument("picks", type=pathlib.Path); a.add_argument("out"); a.add_argument("what", choices=["hand", "nid"])
    a.add_argument("--part", nargs=2, type=int, default=(0, 1)); a = a.parse_args()
    sys.path.insert(0, str(a.picks)); from lift import lift
    P, uv, names = lift(); held = [i for i in range(len(P)) if i not in FIT]
    hand = by_hand(P[FIT], uv[FIT])
    if a.what == "hand":
        other, every = by_hand(P[held], uv[held]), by_hand(P, uv)
        rms = lambda p, s: float(np.sqrt((off(*p, P[s], uv[s]) ** 2).sum(1).mean()))
        e = np.hypot(*off(*hand, P, uv).T)
        for i, n in enumerate(names):
            print(f"{'fit ' if i in FIT else 'held'} {n[0]:34s} {n[1]:7.2f} m {e[i]:6.2f} px")
        print("rms fitted half %.2f px, held-back half %.2f px" % (rms(hand, FIT), rms(hand, held)))
        print("pose of the held-back half against the hand-made pose: %.3f deg %.1f cm" % between(other, hand))
        print("pose of all points against the hand-made pose: %.3f deg %.1f cm" % between(every, hand))
        print("camera place in the scan [m]", place(*hand).round(3))
        return
    raw = (a.data / "map.ply").read_bytes(); X = np.frombuffer(raw, "<f4", offset=raw.index(b"end_header\n") + 11).reshape(-1, 4).astype(float)
    img = cv2.undistort(cv2.imread(str(a.data / "image00.jpg"), cv2.IMREAD_GRAYSCALE), K, D)
    img = cv2.resize(img, (img.shape[1] // SMALL, img.shape[0] // SMALL), interpolation=cv2.INTER_AREA)
    k = K.copy(); k[:2] /= SMALL; k[:2, 2] += .5 / SMALL - .5
    frames = [nid.Frame(img, np.c_[X, np.zeros(len(X))], laser_equalised=False)]
    out = f"{a.out}.{a.part[0]}"
    for i in list(range(-1, STARTS))[a.part[0]::a.part[1]]:
        s = hand if i < 0 else start(hand, 2, 10, 24, i)  # -1: from the hand-made pose itself, information only
        t0 = time.time(); R, t, info = nid.solve(frames, k, *s); at = nid.nid(frames, [frames[0].visible(k, *hand)], k, *hand)[0]
        d = between((R, t), hand)
        row = dict(start=i, deg=d[0], cm=d[1], begin=between(s, hand), cost=info[-1][1], cost_hand=at, seconds=time.time() - t0, R=R.tolist(), t=t.tolist())
        with open(out, "a") as f:
            f.write(json.dumps(row) + "\n")


if __name__ == "__main__":
    main()
