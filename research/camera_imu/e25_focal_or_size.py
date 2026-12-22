"""Rig and public data: focal length, size of every distance (board print), or both: can the IMU tell them apart? usage: e25_focal_or_size.py <recording>"""
import sys
from lab import *
import gyroatt as ga
n = sys.argv[1]; D = ga.Data(load(n)); st = solve(n.replace("_count", ""))["linear"]
for fl in ((0, 0), (.02, .002)):
    ga.ROT_FLOOR, ga.LEVER_FLOOR = fl; f = ga.fit_attitude(D, st["R_ci"], st["gyro_bias"], st["shift_s"]); p, C, _ = ga.place(D, f)
    for w in (.25, .5):
        a, b, c = (ga.lever(D, f, p, C, w, scale=k) for k in ("focal", "camera", "both"))
        print(f"{n} floors {fl} window {w}: focal alone {a['focal']*100:+.2f} +-{a['focal_std']*100:.2f} | scale alone {b['scale']:.4f} | both: focal {c['both'][0]*100:+.2f} +-{c['both_std'][0]*100:.2f}, size {c['both'][1]*100:+.2f} +-{c['both_std'][1]*100:.2f} %, correlation {c['both_corr']:+.2f} | sum of squares {np.median(a['resid']):.4f} {np.median(b['resid']):.4f} {np.median(c['resid']):.4f} | cam in IMU: plain {cam_in_imu(ga.lever(D, f, p, C, w)).round(1)} focal {cam_in_imu(a).round(1)} size {cam_in_imu(b).round(1)} both {cam_in_imu(c).round(1)}", flush=True)
