"""Pictures lost with separated corners, found with the other search: are they good, and do they help? (rig 3)"""
from lab import *
import gyroatt as ga
a, b = load("rig3"), load("rig3ns"); st = solve("rig3")["linear"]; ta = np.array([p["t"] for p in a["poses"]]); tb = np.array([p["t"] for p in b["poses"]])
new = [p for p in b["poses"] if np.abs(ta - p["t"]).min() > 1e-4]; print("separated", len(ta), "not separated", len(tb), "only by the second", len(new), "with corners", np.percentile([len(p["ids"]) for p in new], [10, 50, 90]))
def res(D, w):
    f = w["fit"]; return np.degrees(np.linalg.norm(f["res"], axis=1)), w["rms"], D.t[f["I"]]
def rep(tag, d):
    D = ga.Data(d); m = (D.t[0] + D.t[-1]) / 2; w = ga.run(D, st); q = diff(*[ga.run(D, st, sel=s) for s in (D.t <= m, D.t > m)])
    print(f"{tag:22s} poses {len(D.t)} halves {q[0]:.2f} deg {q[1]:.1f} mm {q[2]:.2f} ms cam in IMU {cam_in_imu(w).round(2)} scale {w['scale_cam']:.3f}/{w['scale_imu']:.3f} |g| {w['gravity']:.3f}", flush=True); return D, w
rep("separated", a); rep("not separated", b); q = dict(a); q["poses"] = sorted(a["poses"] + new, key=lambda p: p["t"]); D, w = rep("both", q); r, e, t = res(D, w)
isnew = np.array([np.abs(ta - x).min() > 1e-4 for x in t]); m = np.array(a["imu"]); sp = np.degrees(np.interp(t + w["shift_s"], m[:, 0], np.linalg.norm(m[:, 1:4], axis=1)))
for s, n in ((~isnew, "old"), (isnew, "added")): print(f"{n:6s} {s.sum():5d} pictures: attitude off by {np.median(r[s]):.2f} deg (90 %: {np.percentile(r[s], 90):.2f}), corners {np.median(e[s]):.2f} px (90 %: {np.percentile(e[s], 90):.2f}), turning {np.median(sp[s]):.0f} deg/s")
