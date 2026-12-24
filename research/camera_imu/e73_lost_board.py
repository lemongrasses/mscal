"""Pictures in which no usable board was found: when, how fast the rig turned, and where the board was just before or after. docs/evidence/rig_recordings_20261224.md, part A. usage: e73_lost_board.py <dump>..."""
import sys
from lab import *
def look(name):
    d = load(name); F = np.array(d["frame_t"]); P = d["poses"]; T = np.array([p["t"] for p in P]); m = np.array(d["imu"]); l = solve(name, threads=4)["linear"]; W, H = d["camera"]["width"], d["camera"]["height"]
    speed = np.interp(F + l["shift_s"], m[:, 0], np.linalg.norm(m[:, 1:4] - l["gyro_bias"], axis=1)); j = np.clip(np.searchsorted(T, F), 1, len(T) - 1); near = np.where(abs(T[j] - F) < abs(T[j - 1] - F), j, j - 1); has = abs(T[near] - F) < 1e-4
    n = np.array([len(p["ids"]) for p in P]); full = n.max(); px = [np.array(p["px"]) for p in P]; edge = np.array([min(q[:, 0].min(), q[:, 1].min(), W - q[:, 0].max(), H - q[:, 1].max()) for q in px]); mid = np.array([q.mean(0) for q in px]); far = np.array([abs(np.array(p["R_ct"]) @ (np.array([.248, .248, 0]) - np.array(p["p_tc"])))[2] for p in P])
    print(f"\n{name}: board usable in {has.sum()} of {len(F)} pictures ({has.mean():.0%}); whole in {np.mean(n == full):.0%} of those, under 96 corners {np.mean(n < 96):.0%}, under 48 {np.mean(n < 48):.0%}; distance {np.percentile(far, [5, 50, 95]).round(2)} m; turning with the board {np.median(speed[has]):.2f} rad/s in the middle, without {np.median(speed[~has]):.2f}")
    print("  by turning speed, rad/s: " + ", ".join(f"{a:g} to {b:g}: {has[k].mean():.0%} of {k.sum()}" for a, b in ((0, .25), (.25, .5), (.5, 1), (1, 1.5), (1.5, 2.5), (2.5, 9)) if (k := (speed >= a) & (speed < b)).sum() > 9))
    i = np.flatnonzero(~has); runs = np.split(i, np.flatnonzero(np.diff(i) > 1) + 1) if len(i) else []; kind = dict.fromkeys(("cut by the picture's edge before or after", "fast (over 1.5 rad/s) with the board well inside", "neither"), 0); size = np.array([len(r) for r in runs]); print(f"  the {len(i)} without it lie in {len(runs)} runs; longest {np.sort(size)[::-1][:8].tolist()} pictures; in runs of 1 or 2: {size[size <= 2].sum()}")
    for r in runs:
        a, b = np.searchsorted(T, F[r[0]]) - 1, np.searchsorted(T, F[r[-1]]); q = [x for x in (a, b) if 0 <= x < len(T) and min(abs(T[x] - F[r[0]]), abs(T[x] - F[r[-1]])) < .3]; cut = any(n[x] < full or edge[x] < 25 for x in q); kind["cut by the picture's edge before or after" if cut or not q else "fast (over 1.5 rad/s) with the board well inside" if np.median(speed[r]) > 1.5 else "neither"] += len(r)
    print("  what they look like:", kind)
    out = {s: 0 for s in ("left", "right", "top", "bottom")}
    for x in np.flatnonzero(n < full): q = px[x]; g = dict(left=q[:, 0].min(), right=W - q[:, 0].max(), top=q[:, 1].min(), bottom=H - q[:, 1].max()); out[min(g, key=g.get)] += 1
    print("  pieces of the board (not whole): the nearest side of the picture", out)
    print("   from s | with board | whole | turning | corners | distance | board's middle in the picture")
    for a in np.arange(0, F[-1] - F[0], 10): k = (F - F[0] >= a) & (F - F[0] < a + 10); g = (T - F[0] >= a) & (T - F[0] < a + 10); print(f"   {a:5.0f}  |  {has[k].mean():5.0%}    | {np.mean(n[g] == full) if g.any() else 0:4.0%}  |  {np.median(speed[k]):.2f}   |  {np.median(n[g]) if g.any() else 0:4.0f}   |  {np.median(far[g]) if g.any() else 0:.2f} m  | {np.median(mid[g], 0).round(-1).astype(int).tolist() if g.any() else '-'}")
for x in sys.argv[1:]: look(x)
