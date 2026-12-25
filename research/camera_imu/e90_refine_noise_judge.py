# usage: judge.py <prefix> <first seed>: noise, turning, place, shift of today / proper / held, by the rule in KI-58's document
import re, sys, numpy as np
pre, first = sys.argv[1], int(sys.argv[2]); D = {}
for b in ("today", "proper", "held"):
    s = open(f"build/steps/ki58/{pre}_{b}.txt").read(); r = {}
    for m in re.finditer(r"(radtan|fisheye) seed (\d+):.*?factor (\S+?)/(\S+?),.*?\n.*?linear.*?\n.*?\n  ceres  +rot +(\S+) deg +trans +(\S+) mm +shift +(\S+) ms +(\S+) s", s):
        if int(m[2]) >= first: r[m[1], int(m[2])] = [float(x) for x in m.groups()[2:]]
    D[b] = r
K = sorted(D["today"]); assert all(sorted(D[b]) == K for b in D), {b: len(D[b]) for b in D}; A = {b: np.array([D[b][k] for k in K]) for b in D}; rms = lambda v: float(np.sqrt(np.mean(v ** 2)))
print(len(K), "sessions, seeds", sorted({k[1] for k in K}))
for b, a in A.items():
    g, c = 1.7e-4 / a[:, 0], 2e-3 / a[:, 1]; print(f"{b:7s} too low by, gyro: middle {np.median(g):.2f} ({g.min():.2f} to {g.max():.1f}), accelerometer: middle {np.median(c):.2f} ({c.min():.2f} to {c.max():.1f}) | RMS turning {rms(a[:, 2]):.4f} deg, place {rms(a[:, 3]):.2f} mm, shift {rms(a[:, 4]):.3f} ms | {a[:, 5].mean():.1f} s")
t, p, h = A["today"], A["proper"], A["held"]; near = int((p[:, 2] < t[:, 2]).sum())
g, c = 1.7e-4 / p[:, 0], 2e-3 / p[:, 1]; off = lambda v: max(v.max(), 1 / v.min())
T, Q = t[:, 2] ** 2, p[:, 2] ** 2; g = np.random.default_rng(20261225).integers(0, len(K), (10000, len(K))); below = float(np.mean(Q[g].mean(1) < T[g].mean(1)))
g, c = 1.7e-4 / p[:, 0], 2e-3 / p[:, 1]; ra, rb = rms(p[:, 2]) / rms(h[:, 2]), rms(p[:, 2]) / rms(t[:, 2])
print(f"nothing to gain: {rms(t[:, 2]) <= 1.1 * rms(h[:, 2])}\n1 noise: {bool(max(abs(np.log2(np.median(g))), abs(np.log2(np.median(c)))) <= 1 and max(off(g), off(c)) <= 5)}\n2 turning: {ra:.3f} of held (1.1), {rb:.3f} of today (0.9), below today in {below:.1%} of the redraws (95): {bool(ra <= 1.1 and rb <= .9 and below >= .95)}\n3 place {rms(p[:, 3]) / rms(t[:, 3]):.3f}, shift {rms(p[:, 4]) / rms(t[:, 4]):.3f} of today (1.05): {bool(rms(p[:, 3]) <= 1.05 * rms(t[:, 3]) and rms(p[:, 4]) <= 1.05 * rms(t[:, 4]))}")
print(f"beside it: middle turning error today {np.median(t[:, 2]):.4f}, proper {np.median(p[:, 2]):.4f}, held {np.median(h[:, 2]):.4f}; nearer than today: proper {near}, held {int((h[:, 2] < t[:, 2]).sum())} of {len(K)}")
