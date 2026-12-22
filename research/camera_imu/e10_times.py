"""Rig 1: IMU times by counting samples instead of by arrival. Rig 2: camera by its stamps in pieces around the jump. usage: e10_times.py rig1|rig2"""
import sys, copy, csv
from lab import *
import gyroatt as ga
n = sys.argv[1]; d = load(n); st = solve(n)["linear"]
O = {"rig1": "rig_live_20261222/20261222_153555_camera_imu", "rig2": "rig_live_20261222_2/20261222_164403_camera_imu"}[n]
O = DATA + "/own/" + O + "/mav0/"
def rep(tag, d):
    D = ga.Data(d); m = (D.t[0] + D.t[-1]) / 2; w = ga.run(D, st); h = [ga.run(D, st, sel=s) for s in (D.t <= m, D.t > m)]; q = diff(*h); c = cam_in_imu(w)
    print(f"{n} {tag:34s} halves {q[0]:.2f} deg {q[1]:5.1f} mm {q[2]:.2f} ms | cam in IMU {c[0]:+.2f} {c[1]:+.2f} {c[2]:+.2f} | attitude: sigma {w['fit']['sigma']:.3f}, stated {np.degrees(np.linalg.norm(w['fit']['std'][:3])):.3f} deg | triples sigma {w['sigma']:.2f} | shift {w['shift_s']*1e3:+.2f} ms scale {w['scale_cam']:.3f}/{w['scale_imu']:.3f} |g| {w['gravity']:.3f}", flush=True)
rep("as the program times it", d)
def lower(x, y, size):  # line through the earliest arrivals, middle slope: as data::StreamTimes
    k = [i + int(np.argmin((y - np.polyval(np.polyfit(x, y, 1), x))[i:i + size])) for i in range(0, len(x) - size, size)]; a, b = x[k], y[k]
    s = np.median([(b[j] - b[i]) / (a[j] - a[i]) for i in range(len(k)) for j in range(i + 1, len(k))]); return s * x + np.median(b - s * a)
if n == "rig1":
    m = np.array(d["imu"]); i = np.arange(len(m), dtype=float); t = lower(i, m[:, 0], 500); r = (m[:, 0] - t) * 1e3
    print("arrival after the line, ms: median %.1f, 1 %% %.1f, 99 %% %.1f; by 30 s:" % (np.median(r), *np.percentile(r, [1, 99])), [round(float(np.median(r[k:k + 3000])), 1) for k in range(0, len(r) - 1500, 3000)])
    q = dict(d); m2 = m.copy(); m2[:, 0] = t; q["imu"] = m2.tolist(); rep("IMU by counting samples", q)
else:
    R = [r for r in csv.reader(open(O + "cam0/device_stamps.csv")) if not r[0].startswith("#")]; A = np.array([[int(r[0]), int(r[1])] for r in R], dtype=np.int64)
    a = (A[:, 0] - A[0, 0]) * 1e-9; s = (A[:, 1] - A[0, 1]) * 1e-9; off = a - s; ds = np.diff(s); print("stamp steps ms: min %.1f median %.1f max %.1f" % tuple(np.percentile(ds, [0, 50, 100]) * 1e3))
    J = np.where(np.abs(ds - np.median(ds)) > .02)[0]; print("odd steps at", [(round(float(a[j]), 1), round(float(ds[j] * 1e3), 1), round(float((a[j + 1] - a[j]) * 1e3), 1)) for j in J[:12]], len(J))
    lo = [float(np.min(off[k:k + 200]) * 1e3) for k in range(0, len(off) - 100, 400)]; print("lowest arrival - stamp by 20 s, ms (from the first):", np.round(lo, 1))
