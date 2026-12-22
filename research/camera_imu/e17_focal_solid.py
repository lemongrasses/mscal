import csv, sys
from lab import *
import gyroatt as ga
n = sys.argv[1]; k = "rig1_count" if n == "rig1" else n; d = load(k); st = solve(n)["linear"]
if n == "rig2":
    A = np.array([[int(r[0]), int(r[1])] for r in csv.reader(open(DATA + "/own/rig_live_20261222_2/20261222_164403_camera_imu/mav0/cam0/device_stamps.csv")) if not r[0].startswith("#")], dtype=np.int64)
    ft = np.array(d["frame_t"]); s = (A[:, 1] - A[0, 1]) * 1e-9; new = s + np.median((ft - s)[:4000]); P = []
    for p in d["poses"]:
        i = int(np.argmin(np.abs(ft - p["t"])))
        if s[i] < 243: P.append({**p, "t": float(new[i])})
    d["poses"] = P
for mc in (12, 100):
    D = ga.Data(d, mc); f = ga.fit_attitude(D, st["R_ci"], st["gyro_bias"], st["shift_s"]); p, C, _ = ga.place(D, f)
    for w in (.25, .5, 1.0):
        r = ga.lever(D, f, p, C, w, scale="focal"); a = ga.lever(D, f, p, C, w, scale="axes")
        print(f"{n} (best clock) from {mc} corners, window {w}: along the view {r['focal']*100:+.2f} +- {r['focal_std']*100:.2f} %, cam in IMU {cam_in_imu(r).round(1)} | or accelerometer scale x y z {(a['axes']*100).round(2)} +- {(a['axes_std']*100).round(2)} %", flush=True)
