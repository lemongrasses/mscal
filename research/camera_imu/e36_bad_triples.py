"""Leaving triples out against only weighing them down, where triples are really wrong; and today's lever arm under the same small turns.
Each case: distance from the truth or reference, halves, and how far the lever arm moves when R_ci is turned by 0.05 deg in twelve directions.
"wrong": in 5 % of the pictures all corners are 10 to 30 px off in one direction (a place some cm wrong), PnP solved again.
The simulated sessions have a smooth error of .5 px here, about twice the rig's turning error; kept as the default, as the first tables of the hand-over were made so. SMOOTH_PX=.18 gives the rig's.
usage: e36_bad_triples.py sim <seed> <wrong 0|1> | public <tum_ref|euroc_ref|tum_own|euroc_own> <losses|none> <noise px> <wrong> <seed> | rig <rig1_count|rig3>"""
import sys, os
a = sys.argv[1:]
if a[0] == "sim":
    sys.argv = ["x", ".2", ".45", "rig3", "0", "1", "1", "120", os.environ.get("SMOOTH_PX", ".5")]; s = open("e22_recipe.py").read().split("    cam = copy.deepcopy(CAM)")[0] + "    return dict(camera=copy.deepcopy(CAM), frame_dt=.05, frame_t=[], diagnostics={}, imu=np.c_[t[s], gy, ac].tolist(), poses=P)\n"; exec(s)
from lab import *
import gyroatt as ga, degrade
def spoil(d, seed):
    g = np.random.default_rng(1000 + seed)
    for p in d["poses"]:
        if g.random() < .05: h = g.uniform(0, 2 * np.pi); p["px"] = (np.array(p["px"]) + g.uniform(10, 30) * np.array([np.cos(h), np.sin(h)])).tolist()
    return d
if a[0] == "sim": seed, wrong = int(a[1]), int(a[2]); d = session(seed); ref = (RCI, TCI); d = degrade.make(spoil(d, seed) if wrong else d, 0, None, 0.0)
elif a[0] == "public":
    losses, noise, wrong, seed = None if a[2] == "none" else a[2], float(a[3]), int(a[4]), int(a[5]); d = load(a[1]); ref = reference(a[1]); clean = losses is None and not noise and not wrong
    if not clean: d = degrade.make(spoil(d, seed) if wrong else d, seed, losses, .5 if losses else 0, noise)
else: d = load(a[1]); ref = None
g = np.random.default_rng(0); dirs = [.05 * v / np.linalg.norm(v) for v in g.standard_normal((12, 3))]
nm = f"tmpb_{os.getpid()}"; path = save(d, nm); D = ga.Data(d); mid = float((D.t[0] + D.t[-1]) / 2)
try: today = solve(nm, threads=1, turns_deg=[v.tolist() for v in dirs]); h = [solve(nm, threads=1, **o)["linear"] for o in ({"t_max": mid}, {"t_min": mid})]
finally: os.unlink(path)
st = today["linear"]; mm = lambda t: np.linalg.norm(np.array(t) - ref[1]) * 1e3 if ref else np.nan; tag = " ".join(a)
def say(rule, t, halves, mv, n, out): print(f"{tag} | {rule} | {mm(t):.1f} | {halves:.1f} | {np.median(mv):.1f} | {max(mv):.1f} | {n} | {out:.1%}", flush=True)
mv = [np.linalg.norm(np.array(x["t_ci"]) - st["t_ci"]) * 1e3 for x in today["turned"]]; say("today", st["t_ci"], diff(*h)[1], mv, st["triples"], 1 - st["triples_kept"] / st["triples"])
src = open("gyroatt.py").read(); CUT = "; w[e > 5 * m] = 0"; HUB = "w = np.minimum(1, 1.5 * m / np.maximum(e, 1e-12))"; assert src.count(CUT) == 1 and src.count(HUB) == 1
rules = {"as now": src, "weighed down": src.replace(CUT, "").replace("for _ in range(15):", "for _ in range(60):"), "all alike": src.replace(CUT, "").replace(HUB, "w = np.ones(len(e))")}
ga.ROT_FLOOR, ga.LEVER_FLOOR = .02, .002
def prepare(sel=None): f = ga.fit_attitude(D, st["R_ci"], st["gyro_bias"], st["shift_s"], sel=sel); return (f, *ga.place(D, f)[:2])
W = prepare(); H = prepare(D.t <= mid), prepare(D.t > mid); f, p, C = W; Rtc = f["R"] @ f["R_ci"].T
for rule, s in rules.items():
    m = {}; exec(compile(s, "rule", "exec"), m); m["LEVER_FLOOR"], m["ROT_FLOOR"] = .002, .02
    w = m["lever"](D, *W); mv = []
    for v in dirs: R = Rot.from_rotvec(v, degrees=True).as_matrix() @ f["R_ci"]; mv.append(np.linalg.norm(m["lever"](D, dict(f, R_ci=R, R=Rtc @ R), p, C)["t_ci"] - w["t_ci"]) * 1e3)
    u, v = (m["lever"](D, *x)["t_ci"] for x in H); r = w["resid"]; say(rule, w["t_ci"], np.linalg.norm(u - v) * 1e3, mv, len(r), np.mean(r > 5 * np.median(r)))
