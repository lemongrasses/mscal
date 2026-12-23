"""Trial only (ADR-0010, stage C): picture points on surfaces on KITTI's building drives, by part 2 of PICTURE_POINTS.md.
  python3 surface_kitti.py EXTRACTED OUT.jsonl [--part I N]     ten tasks: 2 drives x (left, right, late, not untwisted, car's motion)"""
import argparse
import pathlib
import time

import cv2
import numpy as np
from scipy.spatial.transform import Rotation as Rot

import kitti
import nid
import surface as sf
from common import diff, finished, over, write
from kitti_run import LATE, STREET, jobs_b, pixels, start
from surface_synth import near_far, off

GAPS = (2, 5, 10)
TASKS = (("left", 0, {}), ("right", 1, {}), ("late", 0, dict(late=LATE)), ("not untwisted", 0, dict(untwist=False)), ("car's motion", 0, {}))


def by_car(d, i, j, late):
    """T_lidar_j_from_i between the pictures' moments from the GPS/IMU unit's speed and turn rate alone."""
    a, b = d.forward[i] + late, d.forward[j] + late; n = max(1, int(round((b - a) / .01))); h = (b - a) / n; W = (np.eye(3), np.zeros(3))
    for k in range(n):
        w, v = d.motion(a + (k + .5) * h); W = sf.mul(W, (Rot.from_rotvec(w * h).as_matrix(), v * h))
    return sf.inv(W)


def main():
    a = argparse.ArgumentParser(); a.add_argument("extracted"); a.add_argument("out"); a.add_argument("--part", nargs=2, type=int, default=(0, 1)); a = a.parse_args()
    done = finished(a.out)
    for k, ((day, number), (task, cam, how)) in enumerate((s, t) for s in STREET for t in TASKS):
        if k % a.part[1] != a.part[0]:
            continue
        d = kitti.Drive(pathlib.Path(a.extracted) / day / f"{day}_drive_{number}_extract"); ref, K = d.reference[cam], d.K[cam]
        if task in ("left", "right"):
            jobs = [j for j in jobs_b(d, number) if j[1] == cam and not j[6]]
        else:  # a control: the whole drive, left
            jobs = [(task, 0, jobs_b(d, number)[0][2], 2, 10, 0, how)]
        frames, feat, target, pair = {}, {}, {}, {}

        def view(i):
            if i not in frames:
                img = d.picture(i, cam)
                frames[i] = None if img is None else nid.Frame(img, d.scan(i, **how))
                if img is not None:
                    feat[i] = sf.features(img); target[i] = sf.Target(frames[i].P)
            return frames[i] is not None

        def pairs(scans):
            out = []
            for i in map(int, scans):
                for j in (i + g for g in GAPS):
                    if j >= len(d.forward) or not (view(i) and view(j)):
                        continue
                    if (i, j) not in pair:
                        T = T0 = by_car(d, i, j, how.get("late", 0.0))
                        if task != "car's motion":
                            T, _ = sf.register(target[j], frames[i].P, T0)
                        pair[i, j] = (i, j, T, *sf.matches(feat[i], feat[j], K), diff(T, T0))
                    out.append(pair[i, j])
            return out

        for name, _, scans, deg, cm, seed, _ in jobs:
            if (day, number, name, cam) in done:
                continue
            t0 = time.time(); q = pairs(scans); p5 = [x[:5] for x in q]; R, t, info = sf.solve(frames, p5, K, *start(ref, deg, cm, int(number), seed)); E = (R, t)
            r = dict(key=[day, number, name, cam], scans=[int(i) for i in scans], used=len(q), error=diff(E, ref), axes_cm=(100 * (t - ref[1])).tolist(), pixels={str(m): pixels(R, t, ref, K, (1392, 512), m) for m in (5, 10, 20, 50)},
                     R=R.tolist(), t=t.tolist(), nid=float("nan") if info["median_px"] is None else info["median_px"], info=info, matches=sum(len(x[3]) for x in q), registration_against_car=[float(np.median([x[5][0] for x in q])), float(np.median([x[5][1] for x in q]))])
            if name == "whole" and cam == 0:
                r["starts"] = [diff(sf.solve(frames, p5, K, *off([int(number), 5, n], 2, 10, E))[:2], E) for n in range(4)]; r["near_far"] = near_far(frames, p5, K, E)
                r["refused_by"] = [n for n, bad in (("starts", any(over(x, .3, 5) for x in r["starts"])), ("near/far: not known", min(r["near_far"]) < 200)) if bad]
            r["s"] = round(time.time() - t0, 1)
            write(a.out, a.part, r)


if __name__ == "__main__":
    cv2.setNumThreads(1)
    main()
