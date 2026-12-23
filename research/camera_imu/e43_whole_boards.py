"""Refined and gyro attitude with whole boards only, against all pictures and against random draws of as many. What counts as what: docs/evidence/camera_imu_comparison.md, d. An experiment, not the program's result.
usage: e43_whole_boards.py <dump>"""
import sys
from lab import *
import gyroatt as ga
n = sys.argv[1]; d = load(n); T = np.array([p["t"] for p in d["poses"]]); mid = (T[0] + T[-1]) / 2; whole = np.array([len(p["ids"]) == 144 for p in d["poses"]])
TAPE, A, B = np.array([7, 5, -3.]), np.array([5.87, 6.01, -1.99]), np.array([8.62, 6.01, -1.99])
def far(c): u = np.clip((c - A) @ (B - A) / ((B - A) @ (B - A)), 0, 1); return f"tape {10 * np.linalg.norm(c - TAPE):.1f} mm, CAD {10 * np.linalg.norm(c - A - u * (B - A)):.1f} mm"
C = {"all": np.ones(len(T), bool), "whole": whole}
for s in (1, 2, 3): m = np.zeros(len(T), bool); m[np.random.default_rng(s).choice(len(T), whole.sum(), replace=False)] = True; C[f"random {s}"] = m
names = {k: f"tmp43_{n}_{i}" for i, k in enumerate(C)}; files = [save(dict(d, poses=[p for p, y in zip(d["poses"], m) if y]), names[k]) for k, m in C.items()]
try:
    H = ({}, dict(t_max=mid), dict(t_min=mid)); r = many([(names[k], dict(refine=True, **o)) for k in C for o in H]); base = {}
    for i, k in enumerate(C):
        w = r[3 * i]; D = ga.Data(load(names[k])); st = w["linear"]; g = [ga.run(D, st, sel=s) for s in (D.t > -1, D.t <= mid, D.t > mid)]
        for tag, x in (("refined", [q.get("refined", {"ok": False, "message": q.get("error")}) for q in r[3 * i:3 * i + 3]]), ("gyro attitude", g)):
            if tag == "refined" and not all(q["ok"] for q in x): print(k, tag, "FAILED", [q.get("message") for q in x], flush=True); continue
            h, c = diff(x[1], x[2]), cam_in_imu(x[0]); base.setdefault(tag, x[0]); v = diff(base[tag], x[0])
            extra = f"corner error {x[0]['rms_px']:.3f} px, links {x[0]['links']}, start's scale {st['scale']:.3f}" if tag == "refined" else f"scale {x[0]['scale_cam']:.3f}, sigma {x[0]['fit']['sigma']:.2f}"
            print(f"{k:9s} {tag:13s} | halves {h[0]:.2f} deg {h[1]:.1f} mm {h[2]:.2f} ms | cam in IMU cm {c.round(2)} {far(c)} | moved from all {v[0]:.3f} deg {v[1]:.1f} mm {v[2]:.2f} ms | {extra}", flush=True)
finally:
    for f in files: os.unlink(f)
