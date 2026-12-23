"""The turning step leaves a picture out beyond 6 sigma. Is that needed, and does it make the result jump? Simulation only, truth known.
"with": as gyroatt.py and the program; "weights": weighed down from 2 sigma on, none left out. The lever arm weighs triples down in both, as the program does.
 1. share of wrong pictures: "shift": all corners 10 to 30 px off in one direction; "turned": the board taken for one turned by 90 deg (a wrong pose by 90 deg)
 2. one picture, and 5 % of them together, turned further and further off so that they cross 6 sigma: the step of the result there
usage: e37_six_sigma.py <session seed> [2: only part 2]"""
import sys
seed = int(sys.argv[1]); ONLY2 = "2" in sys.argv[2:]
sys.argv = ["x", ".2", ".45", "rig3", "0", "1", "1", "120", ".18"]; s = open("e22_recipe.py").read().split("    cam = copy.deepcopy(CAM)")[0] + "    return dict(camera=copy.deepcopy(CAM), frame_dt=.05, frame_t=[], diagnostics={}, imu=np.c_[t[s], gy, ac].tolist(), poses=P)\n"; exec(s)
from lab import *
import degrade
src = open("gyroatt.py").read(); CUT, OUT = "; w[e > 5 * m] = 0", "; wt[m > 6 * sig] = 0"; assert src.count(CUT) == 1 and src.count(OUT) == 1
src = src.replace(CUT, "").replace("for _ in range(15):", "for _ in range(60):"); M = {}
for k, v in (("with", src), ("weights", src.replace(OUT, ""))): M[k] = {}; exec(compile(v, k, "exec"), M[k]); M[k]["ROT_FLOOR"], M[k]["LEVER_FLOOR"] = .02, .002
def spoil(d, share, kind):
    g = np.random.default_rng(1000 + seed); n = 0
    for p in d["poses"]:
        if g.random() >= share: continue
        n += 1
        if kind == "shift": h = g.uniform(0, 2 * np.pi); p["px"] = (np.array(p["px"]) + g.uniform(10, 30) * np.array([np.cos(h), np.sin(h)])).tolist()
        else: X = np.array(p["X"], float); c = np.array([.25, .25]); q = X[:, :2] - c; X[:, 0], X[:, 1] = c[0] - q[:, 1], c[1] + q[:, 0]; p["X"] = X.tolist(); Q = np.array([[0, -1., 0], [1, 0, 0], [0, 0, 1]]); c = np.r_[c, 0]  # the pose that fits the turned board
        if kind == "turned": p["R_ct"] = (Q @ np.array(p["R_ct"]).T).T.tolist(); p["p_tc"] = (Q @ (np.array(p["p_tc"]) - c) + c).tolist()
    return n
ang = lambda a, b: float(np.degrees(np.arccos(np.clip((np.trace(a.T @ b) - 1) / 2, -1, 1))))
def solve_(m, D, start=(RCI, SHIFT)):
    f = m["fit_attitude"](D, start[0], np.zeros(3), start[1]); p, C, _ = m["place"](D, f); w = m["lever"](D, f, p, C); return f, w
clean = degrade.make(session(seed), 0, None, 0.0)
off = RCI @ Rot.from_rotvec([1, -1, .8], degrees=True).as_matrix()  # a start 1.6 deg and 5 ms off
for kind in () if ONLY2 else ("shift", "turned"):
    for share in (0, .01, .05, .15) if kind == "shift" else (.01, .05, .15):
        d = copy.deepcopy(clean); n = spoil(d, share, kind); D = M["with"]["Data"](degrade.make(d, 0, None, 0.0) if n else d)
        for k, m in M.items():
            f, w = solve_(m, D, (off, SHIFT + .005))
            print(f"{seed} | {kind} {share:.0%} ({n} wrong) | {k} | {ang(f['R_ci'], RCI):.3f} deg | {np.linalg.norm(w['t_ci'] - TCI) * 1e3:.2f} mm | {(f['shift_s'] - SHIFT) * 1e3:+.3f} ms | {(~f['used']).sum()} left out", flush=True)
# 2. pictures whose board is turned in its own plane by a growing angle, all the same way, so that they cross 6 sigma. (All corners pushed sideways by up to
# 40 px did not do it, 3 seeds: that goes into the place, not into the turning.) "one": the middle picture; "group": 5 % of the pictures, the same ones each time
def turned(d, i, deg):
    a = np.radians(deg); Q = np.array([[np.cos(a), -np.sin(a), 0], [np.sin(a), np.cos(a), 0], [0, 0, 1]]); c = np.array([.25, .25, 0]); p = d["poses"][i]
    p["X"] = ((np.array(p["X"], float) - c) @ Q.T + c).tolist(); p["R_ct"] = (Q @ np.array(p["R_ct"]).T).T.tolist(); p["p_tc"] = (Q @ (np.array(p["p_tc"]) - c) + c).tolist()
def at(which, deg):
    d = copy.deepcopy(clean)
    for i in which: turned(d, i, deg)
    D = M["with"]["Data"](degrade.make(d, 0, None, 0.0)); out = {}
    for k, m in M.items(): f, w = solve_(m, D); out[k] = (f["R_ci"], w["t_ci"], int((~f["used"]).sum()))
    return out
def steps(k, rs): return max(ang(a[k][0], b[k][0]) for a, b in zip(rs, rs[1:])), max(np.linalg.norm(a[k][1] - b[k][1]) * 1e3 for a, b in zip(rs, rs[1:]))
N = len(clean["poses"]); some = np.where(np.random.default_rng(2000 + seed).random(N) < .05)[0]
for name, which in (("one", [N // 2 + 40]), ("group", some)):
    grid = np.linspace(0, 10, 21); R = [at(which, x) for x in grid]; n = [r["with"][2] for r in R]
    print(f"{seed} | {name} ({len(which)}), turned 0 to 10 deg | left out by the rule: {n}", flush=True)
    for k in M: a, b = steps(k, R); print(f"{seed} | {name} | largest step, 0.5 deg a push | {k} | {a:.5f} deg | {b:.4f} mm", flush=True)
    c = int(np.argmax(np.diff(n)))
    if n[c] == n[c + 1]: print(f"{seed} | {name} | NEVER CROSSED: says nothing"); continue
    lo, hi, A, B = grid[c], grid[c + 1], R[c], R[c + 1]
    for _ in range(9):  # closer to the crossing: a step that does not shrink with the push is a jump
        mid = (lo + hi) / 2; q = at(which, mid)
        if q["with"][2] - A["with"][2] < B["with"][2] - q["with"][2]: lo, A = mid, q  # the half in which more pictures cross
        else: hi, B = mid, q
    for k in M: a, b = steps(k, [A, B]); print(f"{seed} | {name} | across 6 sigma, {lo:.4f} -> {hi:.4f} deg, {A['with'][2]} -> {B['with'][2]} left out | {k} | {a:.5f} deg | {b:.4f} mm", flush=True)
