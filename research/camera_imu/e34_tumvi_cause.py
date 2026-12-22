"""TUM-VI: why is the lever arm of "gyro attitude" further from the reference than today's? One suspect at a time, with EuRoC beside it.
usage: e34_tumvi_cause.py <tum_ref|tum_own|euroc_ref|euroc_own> <half pixel taken out: 0 or 0.5>"""
import sys
from lab import *
import gyroatt as ga, degrade
n, h = sys.argv[1], float(sys.argv[2]); d = load(n)
if h:
    for p in d["poses"]: p["px"] = (np.array(p["px"]) - h).tolist()
    d = degrade.make(d, 0, None, 0.0)
nm = f"tmpt_{n}_{h}"; path = save(d, nm)
try: st = solve(nm, threads=1)["linear"]
finally: os.unlink(path)
D = ga.Data(d); mid = (D.t[0] + D.t[-1]) / 2; ref = reference(n); H = (D.t > -1, D.t <= mid, D.t > mid)
e = lambda x: (np.array(x["t_ci"]) - ref[1]) * 1e3
print(f"{n} half pixel {h}: today {err(n, st)[0]:.3f} deg {err(n, st)[1]:.1f} mm {e(st).round(1)}; corner rms {np.median(D.rms):.3f}", flush=True)
def show(tag, rf, lf, **k):
    ga.ROT_FLOOR, ga.LEVER_FLOOR = rf, lf; w, a, b = (ga.run(D, st, sel=x, **k) for x in H); q, g = err(n, w), diff(a, b)
    print(f"{n} half pixel {h} {tag:28s}: {q[0]:.3f} deg {q[1]:.1f} mm {e(w).round(1)} | halves {g[0]:.2f} deg {g[1]:.1f} mm, each from the reference {err(n, a)[1]:.1f} {err(n, b)[1]:.1f} | shift {w['shift_s']*1e3:+.3f}, stated {np.linalg.norm(w['std'])*1e3:.1f} mm", flush=True)
show("no least errors", 0, 0); show("as recommended", .02, .002); show("turning only", .02, 0); show("lever arm only", 0, .002)
show("recommended, equal weights", .02, .002, weight="none"); show("recommended, 5 s stretches", .02, .002, seg=5.0); show("recommended, 0.25 s", .02, .002, window=.25)

# What the rotation alone does to the lever arm: the cameras' places and turning kept, R_ci replaced by the reference's.
ga.ROT_FLOOR, ga.LEVER_FLOOR = .02, .002; f = ga.fit_attitude(D, st["R_ci"], st["gyro_bias"], st["shift_s"]); p, C, _ = ga.place(D, f); w = ga.lever(D, f, p, C)
v = Rot.from_matrix(ref[0] @ f["R_ci"].T).as_rotvec(degrees=True); Rtc = f["R"] @ f["R_ci"].T
for k, tag in ((1, "the reference's rotation"), (-1, "as far the other way")):
    R = Rot.from_rotvec(k * v, degrees=True).as_matrix() @ f["R_ci"]; a = Rtc @ R; b = ga.lever(D, dict(f, R_ci=R, R=a), p, C)
    print(f"{n} half pixel {h} with {tag} ({np.linalg.norm(v):.3f} deg, {v.round(3)}): {np.linalg.norm(e(b)):.1f} mm {e(b).round(1)}, moved {np.linalg.norm(b['t_ci'] - w['t_ci'])*1e3:.1f} mm", flush=True)
print(f"{n} half pixel {h} R_ci", np.array(f["R_ci"]).round(7).tolist(), flush=True)  # to compare the runs with and without the half pixel
