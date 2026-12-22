"""TUM-VI, second part: the lever arm of "gyro attitude" jumps by 6 mm for a change of the rotation of 0.03 deg (e34). Is it the rule that leaves
triples out? The same triples with other rules, and how far each result moves when R_ci is turned by 0.05 deg in twelve directions.
usage: e35_outlier_rule.py <tum_ref|tum_own|euroc_ref|euroc_own>"""
import sys
from lab import *
import gyroatt as ga
n = sys.argv[1]; d = load(n); nm = f"tmpo_{n}"; path = save(d, nm)
try: st = solve(nm, threads=1)["linear"]
finally: os.unlink(path)
D = ga.Data(d); ref = reference(n); ga.ROT_FLOOR, ga.LEVER_FLOOR = .02, .002; mid = (D.t[0] + D.t[-1]) / 2
src = open("gyroatt.py").read(); RULE = "for _ in range(15):"; CUT = "; w[e > 5 * m] = 0"; HUB = "w = np.minimum(1, 1.5 * m / np.maximum(e, 1e-12))"
assert src.count(CUT) == 1 and src.count(RULE) == 1 and src.count(HUB) == 1
rules = {"as now: 1.5, out over 5": src, "1.5, none left out": src.replace(CUT, "").replace(RULE, "for _ in range(100):"),
         "3, none left out": src.replace(CUT, "").replace(RULE, "for _ in range(100):").replace("1.5 * m", "3 * m"),
         "1.5, out over 5, 100 rounds": src.replace(RULE, "for _ in range(100):"),
         "1.5 first, then out over 5": src.replace(RULE, "for _ in range(100):").replace(CUT, "; w[e > (5 if _ > 60 else 1e9) * m] = 0"),
         "all alike": src.replace(CUT, "").replace(HUB, "w = np.ones(len(e))")}
f = ga.fit_attitude(D, st["R_ci"], st["gyro_bias"], st["shift_s"]); p, C, _ = ga.place(D, f); Rtc = f["R"] @ f["R_ci"].T
halves = [(lambda g: (g, *ga.place(D, g)[:2]))(ga.fit_attitude(D, st["R_ci"], st["gyro_bias"], st["shift_s"], sel=x)) for x in (D.t <= mid, D.t > mid)]
g = np.random.default_rng(0); dirs = [v / np.linalg.norm(v) for v in g.standard_normal((12, 3))]
for tag, s in rules.items():
    m = {}; exec(compile(s, "rule", "exec"), m); m["LEVER_FLOOR"], m["ROT_FLOOR"] = .002, .02
    for win in (.5, .25):
        w = m["lever"](D, f, p, C, win); e = (w["t_ci"] - ref[1]) * 1e3; r = w["resid"]; M = np.median(r); mv = []
        for v in dirs:
            R = Rot.from_rotvec(.05 * v, degrees=True).as_matrix() @ f["R_ci"]; mv.append(np.linalg.norm(m["lever"](D, dict(f, R_ci=R, R=Rtc @ R), p, C, win)["t_ci"] - w["t_ci"]) * 1e3)
        a, b = (m["lever"](D, *h, win)["t_ci"] for h in halves)
        print(f"{n:9s} {tag:28s} window {win}: {np.linalg.norm(e):4.1f} mm {e.round(1)}, halves {np.linalg.norm(a - b)*1e3:4.1f} mm, over 5 medians {np.mean(r > 5 * M):.1%} of {len(r)}, turned 0.05 deg moves {np.median(mv):.1f} mm (most {max(mv):.1f})", flush=True)
