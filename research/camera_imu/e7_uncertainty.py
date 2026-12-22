"""Stated uncertainty against true distance, over windows. usage: e7_uncertainty.py <recording> <window s> <step s> [losses noise]
Truth: the published reference; and the result of the whole recording. The start is the whole recording's linear solution."""
import sys
from lab import *
import gyroatt as ga, degrade
n, L, st_ = sys.argv[1], float(sys.argv[2]), float(sys.argv[3]); d = load(n)
st = solve(n)["linear"]
if len(sys.argv) > 4: d = degrade.make(d, 1, sys.argv[4], 0.5, float(sys.argv[5]))
D = ga.Data(d); W_ = ga.run(D, st); rows = []; T = D.t[0]
gy = lambda s: np.sqrt(np.linalg.eigvalsh(np.cov((D.w[np.searchsorted(D.ti, D.t[s] + st["shift_s"]).clip(0, len(D.ti) - 1)] ).T, bias=True))[0])
while T + L <= D.t[-1]:
    s = (D.t >= T) & (D.t < T + L); T += st_
    if s.sum() < 60: continue
    try: w = ga.run(D, st, sel=s)
    except Exception: rows.append([np.nan] * 8); continue
    a, b = diff(w, W_)[:2]; e = err(n, w)
    rows.append([gy(s), np.degrees(np.sqrt((w["fit"]["std"][:3] ** 2).sum())), a, e[0], np.linalg.norm(w["std"]) * 1e3, b, e[1], w["scale_cam"]])
r = np.array(rows); ok = np.isfinite(r[:, 0]); r = r[ok]; tag = " ".join(sys.argv[1:])
q = lambda x: f"{np.median(x):.1f} (90 %: {np.percentile(x, 90):.1f})"
print(f"{tag}: {len(r)} windows, {np.sum(~ok)} not solved | true / stated, rotation {q(r[:,2]/r[:,1])}, lever arm {q(r[:,5]/r[:,4])} | rank correlation with the true lever arm error: stated {__import__('scipy.stats').stats.spearmanr(r[:,4], r[:,5])[0]:.2f}, weakest turning {__import__('scipy.stats').stats.spearmanr(-r[:,0], r[:,5])[0]:.2f}")
for lo, hi in ((0, 2), (2, 4), (4, 8), (8, 16), (16, 1e9)):
    s = (r[:, 4] >= lo) & (r[:, 4] < hi)
    if s.any(): print(f"    stated {lo}-{hi:.0f} mm: {s.sum():3d} windows, true from whole: {q(r[s,5])} mm; from the reference {np.median(r[s,6]):.1f} mm; weakest turning {r[s,0].min():.2f}-{r[s,0].max():.2f} rad/s", flush=True)
