"""Baseline and refine = ceres. Halves of the refined fit start from their OWN linear solution (the program starts them from the whole)."""
import sys
from lab import *
names = sys.argv[1:]
jobs = []
for n in names:
    a, b = span(load(n)); m = (a + b) / 2
    jobs += [(n, dict(refine=True)), (n, dict(refine=True, t_max=m)), (n, dict(refine=True, t_min=m))]
res = many(jobs)
for i, n in enumerate(names):
    w, h1, h2 = res[3 * i:3 * i + 3]
    for k in ("linear", "refined"):
        if k not in w: print(n, k, w); continue
        x = w[k]; e = err(n, x)
        hd = diff(h1[k], h2[k]) if k in h1 and k in h2 else (np.nan,) * 3
        c = cam_in_imu(x)
        s = f"{n:10s} {k:8s} err {e[0]:.3f} deg {e[1]:6.1f} mm | halves {hd[0]:.2f} deg {hd[1]:7.1f} mm {hd[2]:5.2f} ms | cam in IMU {c[0]:+.1f} {c[1]:+.1f} {c[2]:+.1f} cm | shift {x['shift_s']*1e3:+.2f} ms |g| {x['gravity']:.3f}"
        if k == "linear": s += f" | corr {x['correlation']:.3f} exc {x['excitation'][0]:.3f} res {x['residual_rad_s']:.3f} scale {x['scale']:.3f} pairs {x['inliers']}/{x['pairs']}"
        else: s += f" | rms {x['rms_px']:.2f} px sigma {x['sigma_px']:.2f} fg {x['gyro_factor']:.4f} fa {x['accel_factor']:.4f} ba {np.round(x['accel_bias'],2)} steps {np.round(x['shift_steps_ms'],2)} {x['seconds']:.0f} s"
        print(s, flush=True)
