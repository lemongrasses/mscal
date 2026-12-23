"""Why is the scale of today's method far from 1 on the recording of 2026-12-23, and its halves apart? The candidates and their limits: docs/evidence/camera_imu_comparison.md, "What is expected". An experiment, not the program's result.
usage: e42_new_scale.py <dump>"""
import sys
from lab import *
import gyroatt as ga
n = sys.argv[1]; d = load(n); T = np.array([p["t"] for p in d["poses"]]); mid = (T[0] + T[-1]) / 2
def keep(q, m): return dict(q, poses=[p for p, k in zip(q["poses"], m) if k])
def counted(q): m = np.array(q["imu"]); i = np.arange(len(m)); m[:, 0] = np.polyval(np.polyfit(i, m[:, 0], 1), i); return dict(q, imu=m.tolist())  # evenly, by the number of the sample
whole = np.array([len(p["ids"]) == 144 for p in d["poses"]])
def unbroken(least=11):  # pictures in rows of at least 11 poses (0.5 s) that follow each other without a gap
    e = np.r_[0, np.flatnonzero(np.diff(T) > 1.5 * d["frame_dt"]) + 1, len(T)]; m = np.zeros(len(T), bool)
    for a, b in zip(e, e[1:]): m[a:b] = b - a >= least
    return m
row = unbroken()
C = [("as the program", d), ("IMU counted evenly", counted(d)), ("whole boards only", keep(d, whole)), ("rows without a gap", keep(d, row)), ("extra: counted + whole", keep(counted(d), whole))]
for i, (tag, q) in enumerate(C):
    nm = f"tmp_{n}_{i}"; p = save(q, nm)
    try:
        r = [solve(nm, threads=4, **o) for o in ({}, dict(t_max=mid), dict(t_min=mid))]
        if any("error" in x for x in r): print(tag, "|", [x.get("error", "ok") for x in r]); continue
        w, a, b = (x["linear"] for x in r); h = diff(a, b); c = cam_in_imu(w)
        print(f"{tag:24s} {len(q['poses'])} pictures | today: scale {w['scale']:.3f}, halves {h[0]:.2f} deg {h[1]:.1f} mm {h[2]:.2f} ms, scales of the halves {a['scale']:.3f} {b['scale']:.3f}, correlation {w['correlation']:.3f}, cam in IMU cm {c.round(1)}", flush=True)
        D = ga.Data(q); G = [ga.run(D, w, sel=s) for s in (D.t > -1, D.t <= mid, D.t > mid)]; h = diff(G[1], G[2]); print(f"{'':24s} gyro attitude (Python): scale {G[0]['scale_cam']:.3f}, halves {h[0]:.2f} deg {h[1]:.1f} mm {h[2]:.2f} ms, cam in IMU cm {cam_in_imu(G[0]).round(1)}, sigma {G[0]['fit']['sigma']:.3f}", flush=True)
    finally: os.unlink(p)
