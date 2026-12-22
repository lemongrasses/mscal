"""Rig 2 with the camera timed by its stamps, up to the jump at 243.9 s (after it the rig is at rest)."""
import csv
from lab import *
import gyroatt as ga
d = load("rig2"); st = solve("rig2")["linear"]
A = np.array([[int(r[0]), int(r[1])] for r in csv.reader(open(DATA + "/own/rig_live_20261222_2/20261222_164403_camera_imu/mav0/cam0/device_stamps.csv")) if not r[0].startswith("#")], dtype=np.int64)
ft = np.array(d["frame_t"]); s = (A[:, 1] - A[0, 1]) * 1e-9; assert len(ft) == len(s)
new = s + np.median((ft - s)[:4000]); mp = dict(zip(np.round(ft, 6), new))
for tag, use in (("by arrival, first 243 s", False), ("by its stamps, first 243 s", True)):
    q = dict(d); q["poses"] = []
    for p in d["poses"]:
        i = int(np.argmin(np.abs(ft - p["t"])))
        if s[i] < 243: q["poses"].append({**p, "t": float(new[i]) if use else p["t"]})
    D = ga.Data(q); m = (D.t[0] + D.t[-1]) / 2; w = ga.run(D, st); h = [ga.run(D, st, sel=x) for x in (D.t <= m, D.t > m)]; e = diff(*h); c = cam_in_imu(w)
    print(f"rig2 {tag:28s} halves {e[0]:.2f} deg {e[1]:5.1f} mm {e[2]:.2f} ms | cam in IMU {c.round(2)} | attitude sigma {w['fit']['sigma']:.3f} stated {np.degrees(np.linalg.norm(w['fit']['std'][:3])):.3f} deg | triples sigma {w['sigma']:.2f} scale {w['scale_cam']:.3f}/{w['scale_imu']:.3f} |g| {w['gravity']:.3f} shift {w['shift_s']*1e3:.2f}", flush=True)
