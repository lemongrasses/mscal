"""How far does the result move when the intrinsics are wrong? usage: e6_intrinsics.py <recording> <what:value>..."""
import sys, copy
from lab import *
import gyroatt as ga, degrade
n = sys.argv[1]; d = load(n); st = solve(n)["linear"]; base = None
for v in ["f:0"] + sys.argv[2:]:
    k, x = v.split(":"); x = float(x); q = dict(d); q["camera"] = copy.deepcopy(d["camera"]); K = q["camera"]["intrinsics"]
    if k == "f": K["fx"] *= 1 + x / 100; K["fy"] *= 1 + x / 100
    else: K[k] += x
    D = ga.Data(degrade.make(q, 0, None, 0)); w = ga.run(D, st); base = base or w; t = diff(base, w); c = cam_in_imu(w)
    print(f"{n} {v:7s} moves {t[0]:.3f} deg {t[1]:5.1f} mm {t[2]:.2f} ms | cam in IMU {c[0]:+.2f} {c[1]:+.2f} {c[2]:+.2f} scale {w['scale_cam']:.3f}/{w['scale_imu']:.3f} |g| {w['gravity']:.3f} picture rms {np.median(w['rms']):.3f} px att sigma {w['fit']['sigma']:.3f}", flush=True)
