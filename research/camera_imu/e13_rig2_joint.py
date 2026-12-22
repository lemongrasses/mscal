"""Why the joint fit fails on rig 2. usage: e13_rig2_joint.py arrival|stamps <max_gap_s>"""
import csv, sys
from lab import *
import gyroatt as ga
how, gap = sys.argv[1], float(sys.argv[2]); d = load("rig2"); st = solve("rig2")["linear"]
A = np.array([[int(r[0]), int(r[1])] for r in csv.reader(open(DATA + "/own/rig_live_20261222_2/20261222_164403_camera_imu/mav0/cam0/device_stamps.csv")) if not r[0].startswith("#")], dtype=np.int64)
ft = np.array(d["frame_t"]); s = (A[:, 1] - A[0, 1]) * 1e-9; new = s + np.median((ft - s)[:4000]); P = []
for p in d["poses"]:
    i = int(np.argmin(np.abs(ft - p["t"])))
    if s[i] < 243: P.append({**p, "t": float(new[i]) if how == "stamps" else p["t"]})
d["poses"] = P; k = f"tmp_rig2_{how}_{gap}"; save(d, k); D = ga.Data(d); w = ga.run(D, st)
r = solve(k, refine=True, threads=2, max_gap_s=gap, start=dict(R_ci=w["R_ci"].tolist(), t_ci=w["t_ci"].tolist(), shift_s=w["shift_s"], accel_bias=w["accel_bias"].tolist()))["refined"]; os.unlink(os.path.join(B, "dump", k + ".json"))
json.dump(r, open(os.path.join(B, "out", f"rig2_{how}_{gap}.json"), "w"))
print(f"rig2 {how} gap {gap}: start {cam_in_imu(w).round(2)} -> joint {cam_in_imu(r).round(2)} shift {w['shift_s']*1e3:.1f} -> {r['shift_s']*1e3:.1f} |g| {r['gravity']:.3f} ba {np.round(r['accel_bias'],2)} rms {r['rms_px']:.2f} fg {r['gyro_factor']:.4f} fa {r['accel_factor']:.4f} links {r['links']} steps {np.round(r['shift_steps_ms'],2)} {r['seconds']:.0f} s", flush=True)
