"""Trial only (ADR-0010, stage C): are KITTI's `_extract` scans already corrected for the car's motion?  python3 seam.py EXTRACTED [every nth scan, default 2]
A scan of a moving car, held as measured, must show a jump of speed x turn time where it begins and ends. Looked for every 15 deg around the car: one laser's points on both sides of that line,
above the ground, on a straight piece of surface. No calibration enters. First run after the results of runs b and c, because of what the control "not untwisted" showed."""
import pathlib
import sys

import numpy as np

import kitti
from kitti_run import STREET

for day, number in STREET:
    d = kitti.Drive(pathlib.Path(sys.argv[1]) / day / f"{day}_drive_{number}_extract"); out = {}
    for i in range(0, len(d.forward), int(sys.argv[2]) if len(sys.argv) > 2 else 2):
        P = d.scan(i, untwist=False); way = d.motion(d.forward[i])[1][0] * (d.end[i] - d.begin[i])
        az, r = np.degrees(np.arctan2(P[:, 1], P[:, 0])), np.hypot(P[:, 0], P[:, 1])
        for line in range(-180, 180, 15):
            x = (az - line + 180) % 360 - 180; near = (np.abs(x) < 2) & (P[:, 2] > -1.3)
            for laser in range(40):
                a, b = (near & (P[:, 4] == laser) & s for s in (x >= 0, x < 0))
                if min(a.sum(), b.sum()) < 5:
                    continue
                qa, qb = np.polyfit(x[a], r[a], 1), np.polyfit(x[b], r[b], 1)
                off = max(np.abs(np.polyval(qa, x[a]) - r[a]).max(), np.abs(np.polyval(qb, x[b]) - r[b]).max())
                if off < .08 and abs(qa[1] - qb[1]) < 1.5 and abs(qa[0] - qb[0]) < .1:
                    out.setdefault(line, []).append((qa[1] - qb[1], way))
    print(number)
    for line in sorted(out):
        J, W = np.array(out[line]).T; q = 100 * np.percentile(J, [25, 50, 75])
        if len(J) >= 30:
            print(f"  {line:+4d} deg: {len(J):5d} places, jump cm, quartiles {q[0]:+5.1f} {q[1]:+5.1f} {q[2]:+5.1f}; speed x turn {100 * np.median(W):.0f}")
