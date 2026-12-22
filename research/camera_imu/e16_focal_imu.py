"""The focal length against the IMU: is the distance along the view stretched? usage: e16_focal_imu.py <recording> [error put in, %]..."""
import copy, sys
from lab import *
import gyroatt as ga, degrade
n = sys.argv[1]; d = load(n); st = solve(n)["linear"]
for x in [0.0] + [float(v) for v in sys.argv[2:]]:
    q = d
    if x: q = dict(d); q["camera"] = copy.deepcopy(d["camera"]); K = q["camera"]["intrinsics"]; K["fx"] *= 1 + x / 100; K["fy"] *= 1 + x / 100; q = degrade.make(q, 0, None, 0)
    D = ga.Data(q); f = ga.fit_attitude(D, st["R_ci"], st["gyro_bias"], st["shift_s"]); p, C, _ = ga.place(D, f)
    r = ga.lever(D, f, p, C, scale="focal"); w = ga.lever(D, f, p, C); m = (D.t[0] + D.t[-1]) / 2; t = D.t[f["I"]]
    h = [ga.lever(D, f, p, C, scale="focal", sel=s)["focal"] * 100 for s in (t <= m, t > m)]
    print(f"{n:9s} error put in {x:+.1f} %: found {r['focal']*100:+.2f} % +- {r['focal_std']*100:.2f} (halves {h[0]:+.2f} / {h[1]:+.2f}); depth {r['depth'].round(2)} m; cam in IMU {cam_in_imu(w).round(1)} -> with it estimated {cam_in_imu(r).round(1)}", flush=True)
