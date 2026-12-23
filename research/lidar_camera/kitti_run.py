"""Trial only (ADR-0010, stage C): NID on KITTI's building drives, by the lists in STAGE_C.md.  python3 kitti_run.py a|b EXTRACTED OUT.jsonl [--part I N]"""
import argparse
import pathlib
import time

import cv2
import numpy as np

import kitti
import nid
from common import diff, finished, write

ROOM = (("2011_09_26", "0119"), ("2011_09_28", "0225"), ("2011_09_29", "0108"), ("2011_09_30", "0072"), ("2011_10_03", "0058"))
STREET = (("2011_09_26", "0005"), ("2011_09_26", "0035"))
LATE = .017  # s


def evenly(x, n):
    x = np.asarray(x)
    return x[np.unique(np.linspace(0, len(x) - 1, n).round().astype(int))]


def start(ref, deg, cm, *seed):
    g = np.random.default_rng(seed); u, v = g.standard_normal(3), g.standard_normal(3)
    return nid.apply(np.r_[np.radians(deg) * u / np.linalg.norm(u), cm / 100 * v / np.linalg.norm(v)], *ref)


def pixels(R, t, ref, K, size, depth):
    """Mean distance in the picture between the two answers for points at this depth, over 5 x 3 places."""
    u, v = np.meshgrid(np.linspace(.1, .9, 5) * size[0], np.linspace(.1, .9, 3) * size[1])
    p = np.stack([(u - K[0, 2]) / K[0, 0], (v - K[1, 2]) / K[1, 1], np.ones(u.shape)], -1).reshape(-1, 3) * depth
    q = ((p - ref[1]) @ ref[0]) @ R.T + t  # to the LiDAR by the reference, back by the answer
    return float(np.hypot(K[0, 0] * q[:, 0] / q[:, 2] + K[0, 2] - u.ravel(), K[1, 1] * q[:, 1] / q[:, 2] + K[1, 2] - v.ravel()).mean())


def jobs_b(d, number):
    """(name, camera, scans, start deg, start cm, seed, how the scan is read)"""
    ok = [i for i in range(len(d.forward)) if all(np.abs(p - d.forward[i] - LATE).min() <= .04 for p in d.pictures)]
    all20 = evenly(ok, 20); out = [("whole", 0, all20, 2, 10, 0, {}), ("whole", 1, all20, 2, 10, 1, {}), ("half 1", 0, all20[:10], 2, 10, 0, {}), ("half 2", 0, all20[10:], 2, 10, 0, {})]
    for s, part in enumerate(np.array_split(ok, 10)):
        out += [(f"stretch {s + 1}", c, evenly(part, 5), 2, 10, 100 + 10 * c + s, {}) for c in (0, 1)]
    out += [(f"far start {s + 1}", 0, all20, 5, 20, 200 + s, {}) for s in range(5)]
    out += [("late", 0, all20, 2, 10, 0, dict(late=LATE)), ("not untwisted", 0, all20, 2, 10, 0, dict(untwist=False))]
    turn = np.degrees([d.motion(d.forward[i])[0][2] for i in ok])  # about z up: left is positive
    left, right = np.array(ok)[turn > 2], np.array(ok)[turn < -2]
    print(number, "usable scans", len(ok), "turning left", len(left), "right", len(right), flush=True)
    if min(len(left), len(right)) >= 5:
        out += [("turning left", 0, evenly(left, 10), 2, 10, 0, {}), ("turning right", 0, evenly(right, 10), 2, 10, 0, {})]
    return out


def main():
    a = argparse.ArgumentParser(); a.add_argument("run", choices="ab"); a.add_argument("extracted"); a.add_argument("out"); a.add_argument("--part", nargs=2, type=int, default=(0, 1)); a = a.parse_args()
    done = finished(a.out); k = -1
    for day, number in ROOM if a.run == "a" else STREET:
        d = kitti.Drive(pathlib.Path(a.extracted) / day / f"{day}_drive_{number}_extract")
        jobs = jobs_b(d, number) if a.run == "b" else [("room", c, evenly(range(len(d.forward)), 5), 2, 10, c, dict(standing=True)) for c in (0, 1)]
        for name, cam, scans, deg, cm, seed, how in jobs:
            k += 1
            if k % a.part[1] != a.part[0] or (day, number, name, cam) in done:
                continue
            t0 = time.time(); ref = d.reference[cam]
            F = [nid.Frame(*f) for f in d.frames(cam, [int(i) for i in scans], **how)]
            R, t, info = nid.solve(F, d.K[cam], *start(ref, deg, cm, int(number), seed))
            write(a.out, a.part, dict(key=[day, number, name, cam], scans=[int(i) for i in scans], used=len(F), error=diff((R, t), ref), axes_cm=(100 * (t - ref[1])).tolist(),
                                      pixels={str(m): pixels(R, t, ref, d.K[cam], F[0].size, m) for m in (5, 10, 20, 50)}, R=R.tolist(), t=t.tolist(), nid=info[-1][1], s=round(time.time() - t0, 1)))


if __name__ == "__main__":
    cv2.setNumThreads(1)
    main()
