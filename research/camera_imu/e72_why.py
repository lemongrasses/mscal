"""Why did step 2 fail? One suspected cause at a time is taken away from a recording, against as many pictures taken away at random; losses are put into recordings that had none. docs/evidence/rig_recordings_20261224.md, part A. The numbers are those of today's method.
usage: e72_why.py away <dump>...
       e72_why.py losses <recording folder with losses> <dump>...   the same rhythm of losses put into other recordings
       e72_why.py pieces <dump whose view of the board is copied> <dump>...   which tags its pictures show, put on other recordings; "<dump>:whole" takes only the pictures with the whole board"""
import sys, uuid
from concurrent.futures import ProcessPoolExecutor
from lab import *
LIMIT = dict(correlation=.9, gravity=.1, scale=.03)
def numbers(a):
    name, keep = a; d = load(name); tmp = f"tmp72_{uuid.uuid4().hex[:10]}"; f = save(dict(d, poses=[d["poses"][i] for i in keep]), tmp)
    try: r = solve(tmp, threads=2)
    finally: os.unlink(f)
    l = r.get("linear"); return dict(correlation=l["correlation"], gravity=l["gravity"], scale=l["scale"], pairs=l["pairs"], shift=1e3 * l["shift_s"], length=1e3 * float(np.linalg.norm(l["t_ci"])), turning=min(l["excitation"])) if l else None
def text(r): return f"correlation {r['correlation']:.3f} gravity {r['gravity']:.2f} scale {r['scale']:.3f} turning {r['turning']:.2f} shift {r['shift']:+.1f} ms lever arm {r['length']:.0f} mm" if r else "no result"
def way(r, b, k):  # share of the way from the recording's own number to its limit
    v = {"correlation": lambda q: q["correlation"], "gravity": lambda q: -abs(q["gravity"] - 9.81), "scale": lambda q: -abs(q["scale"] - 1)}[k]; lim = LIMIT[k] if k == "correlation" else -LIMIT[k]; return (v(r) - v(b)) / (lim - v(b)) if v(b) < lim else np.nan
def at_gyro(d, t, w): m = np.array(d["imu"]); return np.interp(t, m[:, 0], w(m))
def wrong(name, d):  # each pose's attitude against the gyro's (gyro attitude method), degrees; the gyro is the judge here, in an experiment only
    import gyroatt as ga
    ga.ROT_FLOOR, ga.LEVER_FLOOR = .02, .002; D = ga.Data(d); g = ga.fit_attitude(D, *(lambda l: (l["R_ci"], l["gyro_bias"], l["shift_s"]))(solve(name, threads=4)["linear"])); e = np.full(len(D.t), np.nan); e[g["I"]] = np.degrees(np.linalg.norm(g["res"], axis=1)); return e
def away(ex, name):
    d = load(name); n = len(d["poses"]); every = np.arange(n); T = np.array([p["t"] for p in d["poses"]]); c = np.array([len(p["ids"]) for p in d["poses"]]); l = solve(name, threads=4)["linear"]; speed = at_gyro(d, T + l["shift_s"], lambda m: np.linalg.norm(m[:, 1:4] - l["gyro_bias"], axis=1)); e = wrong(name, d); bad = np.where(np.isnan(e), 0, e)
    cases = {"whole boards only": c == c.max(), "at least 96 corners": c >= 96, "at least 48 corners": c >= 48, "no turning over 1.5 rad/s": speed <= 1.5, "no turning over 1 rad/s": speed <= 1, "no turning over 0.5 rad/s": speed <= .5, "without the worst 1 % of the poses (by the gyro)": bad <= np.quantile(bad, .99), "without the worst 5 % of the poses": bad <= np.quantile(bad, .95), "without poses off by over 1 deg": bad <= 1}
    rng = np.random.default_rng(0); jobs = [(name, every.tolist())]
    for k in cases.values(): jobs += [(name, every[k].tolist())] + [(name, np.sort(rng.choice(n, int(k.sum()), False)).tolist()) for _ in range(5)]
    R = list(ex.map(numbers, jobs)); b = R[0]; print(f"\n{name}: {n} poses, whole boards {np.mean(c == c.max()):.0%}; poses off by over 1 deg {np.mean(bad > 1):.1%}, over 3 deg {np.mean(bad > 3):.1%}, middle {np.median(bad):.2f} deg\n  as it is: {text(b)}"); i = 1
    for t, k in cases.items():
        r, rand = R[i], [q for q in R[i + 1:i + 6] if q]; i += 6
        if not r: print(f"  {t}: {k.sum()} poses, no result"); continue
        print(f"  {t}: {k.sum()} poses, {text(r)}"); print("     share of the way to the limit (random draws, the five):", "; ".join(f"{q} {way(r, b, q):+.2f} ({min(way(x, b, q) for x in rand):+.2f} to {max(way(x, b, q) for x in rand):+.2f})" for q in LIMIT if np.isfinite(way(r, b, q))), flush=True)
def losses(ex, rec, names):
    s = np.array([int(l.split(",")[1]) for l in open(rec + "/mav0/cam0/device_stamps.csv") if l[0].isdigit()]); k = np.rint((s - s[0]) / np.median(np.diff(s))).astype(int); lost = np.ones(k[-1] + 1, bool); lost[k] = False; first = np.flatnonzero(lost)[0]; lost = lost[first:]; print(f"rhythm of {os.path.basename(rec)}: {lost.mean():.1%} of the pictures, from its first loss on")
    jobs = []
    for n in names:
        d = load(n); t = np.array([p["t"] for p in d["poses"]]); j = np.rint((t - t[0]) / d["frame_dt"]).astype(int); every = np.arange(len(t)); jobs.append((n, every.tolist())); jobs += [(n, every[~lost[(j + o) % len(lost)]].tolist()) for o in (0, len(lost) // 3, 2 * len(lost) // 3)]
    R = list(ex.map(numbers, jobs))
    for q, n in enumerate(names): print(f"  {n}: as it is: {text(R[4 * q])}"); [print(f"      with the losses, begun at another place: {text(r)}") for r in R[4 * q + 1:4 * q + 4]]
def pieces(a):  # (dump, whole only, the visible corners per picture of the source or None, beginning) -> the three numbers, poses solved again from the corners that are left
    import cv2; cv2.setNumThreads(1); name, whole, V, o = a; d = load(name); P = d["poses"]; c = d["camera"]; k = c["intrinsics"]; K = np.array([[k["fx"], 0, k["cx"]], [0, k["fy"], k["cy"]], [0, 0, 1.]]); D = np.array(c["distortion"]["coefficients"], float); full = max(len(p["ids"]) for p in P)
    t0 = P[0]["t"]; out = []
    for p in P:
        if whole and len(p["ids"]) < full: continue
        if V is None: out.append(p); continue
        v = V[(int(round((p["t"] - t0) / d["frame_dt"])) + o) % len(V)]; m = np.isin(p["ids"], v)
        if m.sum() < 8: continue
        if not m.all():
            X, x, R = np.array(p["X"], float)[m], np.array(p["px"], float)[m], np.array(p["R_ct"]); _, rv, tv = cv2.solvePnP(X, x, K, D, cv2.Rodrigues(R)[0], (-R @ np.array(p["p_tc"])).reshape(3, 1), True, cv2.SOLVEPNP_ITERATIVE); R = cv2.Rodrigues(rv)[0]; p = dict(p, ids=np.array(p["ids"])[m].tolist(), X=X.tolist(), px=x.tolist(), R_ct=R.tolist(), p_tc=(-R.T @ tv[:, 0]).tolist())
        out.append(p)
    tmp = f"tmp72_{uuid.uuid4().hex[:10]}"; f = save(dict(d, poses=out), tmp)
    try: r = solve(tmp, threads=2)
    finally: os.unlink(f)
    l = r.get("linear"); return dict(correlation=l["correlation"], gravity=l["gravity"], scale=l["scale"], pairs=l["pairs"], shift=1e3 * l["shift_s"], length=1e3 * float(np.linalg.norm(l["t_ci"])), turning=min(l["excitation"]), poses=len(out)) if l else None
def pattern(src): d = load(src); by = {round(p["t"], 6): p["ids"] for p in d["poses"]}; return [by.get(round(t, 6), []) for t in d["frame_t"]]
def put_pieces(ex, src, names):
    V = pattern(src); n = np.array([len(v) for v in V]); print(f"view of {src}: {len(V)} pictures, no board {np.mean(n == 0):.0%}, part {np.mean((n > 0) & (n < n.max())):.0%}, whole {np.mean(n == n.max()):.0%}"); O = (None, 0, len(V) // 3, 2 * len(V) // 3)
    R = list(ex.map(pieces, [(q.split(":")[0], q.endswith(":whole"), None if o is None else V, o or 0) for q in names for o in O]))
    for i, q in enumerate(names):
        r = R[4 * i:4 * i + 4]; print(f"  {q}: as it is: {r[0]['poses']} poses, {text(r[0])}"); [print(f"      with the view of {src}: {x['poses'] if x else 0} poses, {text(x)}") for x in r[1:]]; g = [x for x in r[1:] if x]
        if g: print("      middle of the three:", ", ".join(f"{k} {np.median([x[k] for x in g]):.3f}" for k in LIMIT), flush=True)
if __name__ == "__main__":
    with ProcessPoolExecutor(3) as ex: losses(ex, sys.argv[2], sys.argv[3:]) if sys.argv[1] == "losses" else put_pieces(ex, sys.argv[2], sys.argv[3:]) if sys.argv[1] == "pieces" else [away(ex, n) for n in sys.argv[2:]]
