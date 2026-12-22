"""Joint fit started from the gyro-attitude result instead of the linear one. usage: e11_joint_start.py <recording> <whole|first|second> [count]
count: IMU times by counting samples (rig1)"""
import sys
from lab import *
import gyroatt as ga
n, part = sys.argv[1:3]; d = load(n); st = solve(n)["linear"]; k = n
if "count" in sys.argv:
    from numpy import polyfit
    m = np.array(d["imu"]); x = np.arange(len(m), dtype=float); y = m[:, 0]; r = y - np.polyval(np.polyfit(x, y, 1), x)
    kk = [i + int(np.argmin(r[i:i + 500])) for i in range(0, len(x) - 500, 500)]; a, b = x[kk], y[kk]
    s = np.median([(b[j] - b[i]) / (a[j] - a[i]) for i in range(len(kk)) for j in range(i + 1, len(kk))]); m[:, 0] = s * x + np.median(b - s * a)
    d["imu"] = m.tolist(); k = n + "_count"; save(d, k) if part == "whole" else None
D = ga.Data(d); mid = (D.t[0] + D.t[-1]) / 2; sel = {"whole": D.t > -1, "first": D.t <= mid, "second": D.t > mid}[part]
w = ga.run(D, st, sel=sel); o = dict(refine=True, threads=2, start=dict(R_ci=w["R_ci"].tolist(), t_ci=w["t_ci"].tolist(), shift_s=w["shift_s"], accel_bias=w["accel_bias"].tolist()))
if part == "first": o["t_max"] = mid
if part == "second": o["t_min"] = mid
if k != n and part != "whole":
    import time
    while not os.path.exists(os.path.join(B, "dump", k + ".json")): time.sleep(1)
    time.sleep(4)
r = solve(k, **o); json.dump(dict(gyro={a: np.array(w[a]).tolist() for a in ("R_ci", "t_ci", "shift_s", "gravity")}, joint=r.get("refined", r)), open(os.path.join(B, "out", f"js_{k}_{part}.json"), "w"))
x = r["refined"]; c = cam_in_imu(x); print(k, part, "joint from gyro attitude: cam in IMU", c.round(2), "shift", round(x["shift_s"] * 1e3, 2), "|g|", round(x["gravity"], 3), "ba", np.round(x["accel_bias"], 2), "rms", round(x["rms_px"], 2), "fg fa", round(x["gyro_factor"], 4), round(x["accel_factor"], 4), "steps", np.round(x["shift_steps_ms"], 2), round(x["seconds"]), "s", "| from its start", np.round(diff(w, x), 2))
