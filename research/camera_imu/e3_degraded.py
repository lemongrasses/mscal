"""usage: e3_degraded.py <recording> <losses> <partial> <noise px> <first seed> <seeds> [joint]"""
import sys, os
from lab import *
import gyroatt as ga, degrade
n, losses, part, noise, s0, ns = sys.argv[1], sys.argv[2], float(sys.argv[3]), float(sys.argv[4]), int(sys.argv[5]), int(sys.argv[6]); joint = "joint" in sys.argv
d = load(n); rows = []
for s in range(s0, s0 + ns):
    q = degrade.make(d, s, None if losses == "none" else losses, part, noise); k = f"tmp_{n}_{losses}_{part}_{noise}_{s}"; f = save(q, k)
    r = solve(k, refine=joint); os.unlink(f); L = r["linear"]; D = ga.Data(q); w = ga.run(D, L)
    a, b, e = err(n, L), err(n, w), err(n, r["refined"]) if joint else (np.nan, np.nan)
    rows.append([*a, *b, *e]); f_ = w["fit"]
    print(f"{n} {losses} part {part} noise {noise} seed {s}: poses {len(q['poses'])}/{len(d['poses'])} exc {L['excitation'][0]:.3f} corr {L['correlation']:.3f} scale {L['scale']:.2f} -> cam {w['scale_cam']:.3f} | linear {a[0]:.2f} deg {a[1]:.1f} mm | gyro att {b[0]:.2f} deg {b[1]:.1f} mm (std {np.linalg.norm(w['std'])*1e3:.1f}) shift {w['shift_s']*1e3:+.2f} | joint {e[0]:.2f} deg {e[1]:.1f} mm", flush=True)
print("MEDIAN", n, losses, part, noise, np.round(np.nanmedian(rows, 0), 2) if not joint else np.round(np.median(rows, 0), 2), "MAX", np.round(np.max(rows, 0), 2))
