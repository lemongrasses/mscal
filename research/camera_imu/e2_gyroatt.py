import sys, time
from lab import *
import gyroatt as ga
seg = float(sys.argv[1]); win = float(sys.argv[2]); mc = int(sys.argv[3])
for n in sys.argv[4:]:
    t0 = time.time(); d = load(n); D = ga.Data(d, mc); st = solve(n)["linear"]; mid = D.t.mean() * 0 + (D.t[0] + D.t[-1]) / 2
    w = ga.run(D, st, seg, win); h = [ga.run(D, st, seg, win, sel=s) for s in (D.t <= mid, D.t > mid)]
    e = err(n, w); q = diff(*h); c = cam_in_imu(w); f = w["fit"]
    print(f"{n:9s} seg {seg:.0f} win {win} min {mc} | err {e[0]:.3f} deg {e[1]:5.1f} mm | halves {q[0]:.2f} deg {q[1]:6.1f} mm {q[2]:.2f} ms | cam in IMU {c[0]:+.1f} {c[1]:+.1f} {c[2]:+.1f} cm std {np.round(w['std']*1e3,1)} mm | shift {w['shift_s']*1e3:+.2f} |g| {w['gravity']:.3f} ba {np.round(w['accel_bias'],2)} scale cam/imu {w['scale_cam']:.3f}/{w['scale_imu']:.3f} | att res {np.degrees(np.sqrt(np.median((f['res']**2).sum(1)))):.3f} deg, std R {np.degrees(f['std'][:3]).round(3)} deg, sigma {f['sigma']:.1f} px, poses {len(f['I'])} {time.time()-t0:.0f} s", flush=True)
