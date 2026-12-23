"""P3 of docs/evidence/camera_imu_push_number.md: does the movement of a 30 s piece tell how good its lever arm is? usage: e64_push_predicts.py"""
import sys
sys.argv = ["e63", "none"]
from lab import *
import gyroatt as ga
exec(open(__file__.replace("e64_push_predicts", "e63_push")).read().split('if sys.argv[1] == "sim"')[0])
import e47_held as h47
from concurrent.futures import ProcessPoolExecutor
ga.ROT_FLOOR, ga.LEVER_FLOOR = .02, .002  # as the program
DAYS = (("rig1a", "rig2a", "rig3a"), ("new1a", "new2a")); LONG = ("rig1a", "rig2a", "new2a"); MOVED = (5, 10, 20, 40, 80)
def even(d): m = np.array(d["imu"]); i = np.arange(len(m)); return dict(d, imu=np.c_[np.polyval(np.polyfit(i, m[:, 0], 1), i), m[:, 1:]].tolist()) if np.percentile(np.diff(m[:, 0]), 5) < .005 else d
def spread(a, b): return 1e3 * float(np.linalg.norm(np.array(a["R_ci"]).T @ a["t_ci"] - np.array(b["R_ci"]).T @ b["t_ci"]))  # of the camera's place in the IMU's axes, mm
def recording(n):
    d = even(load(n)); s = solve(n, threads=2)["linear"]; D = ga.Data(d); W = ga.Data(h47.whole(d)); own = ga.run(D, s)
    t, w, a, R, b = D.ti, D.w, D.a, np.array(s["R_ci"]), np.array(s["gyro_bias"]); tp = D.t + s["shift_s"]; i = np.clip(np.searchsorted(tp, t), 1, len(tp) - 1); view = np.minimum(np.abs(tp[i] - t), np.abs(tp[i - 1] - t)) <= d["frame_dt"] / 2
    h = h47.held(W, own["R_ci"], own["fit"]["bias"], own["shift_s"]); _, S = h47.draws(h); m0, s0 = h47.score(h, own["t_ci"], S); see = {}
    for ax in range(3):
        see["xyz"[ax]] = next((mm for mm in MOVED if all(np.percentile(h47.score(h, own["t_ci"] - own["R_ci"][:, ax] * e * mm / 1e3, S)[1] - s0, 2.5) > 0 for e in (-1, 1))), None)
    P, T0 = [], D.t[0]
    for k in range(int((D.t[-1] - T0) // 30) + 1):
        A, Z = T0 + 30 * k, min(T0 + 30 * k + 30, D.t[-1] + 1e-9)
        if Z - A < 20: continue
        sel = (D.t >= A) & (D.t < Z); v = view & (t >= A + s["shift_s"]) & (t < Z + s["shift_s"]); q = (t >= A + s["shift_s"]) & (t < Z + s["shift_s"]); e = np.sqrt(np.linalg.eigvalsh((w[v] - b).T @ (w[v] - b) / v.sum())[0])
        p = dict(rec=n, k=k, push=number(t[q], w[q], a[q], b, R, v[q]).tolist(), turn=float(e), pictures=int(sel.sum()), dist=np.inf, fit=None)
        try: x, y = ga.run(D, s, sel=sel), ga.run(D, s, sel=~sel); assert np.isfinite(x["t_ci"]).all(); p.update(dist=spread(x, y), fit=(np.array(x["R_ci"]), np.array(x["t_ci"])))
        except Exception as err: p["why"] = f"{type(err).__name__}: {err}"
        P.append(p)
    return n, P, m0, see
def predict(job):
    dst, m0, fits = job; d = even(load(dst)); s = solve(dst, threads=2)["linear"]; o = ga.run(ga.Data(d), s); W = ga.Data(h47.whole(d)); out = []
    for f in fits: out.append(np.inf if f is None else 1e3 * (float(np.median(h47.errors(h47.held(W, f[0], o["fit"]["bias"], o["shift_s"]), f[1]))) - m0))
    return dst, out
def ranks(v, rec):
    r = np.zeros(len(v))
    for n in np.unique(rec): i = np.flatnonzero(rec == n); x = np.array([(np.sum(v[i] < v[j]) + .5 * np.sum(v[i] == v[j]) + .5) / len(i) for j in i]); r[i] = x - x.mean()
    return r
corr = lambda a, b: float((a @ b) / np.sqrt((a @ a) * (b @ b)))
if __name__ == "__main__":
    with ProcessPoolExecutor(5) as ex: res = {n: (P, m0, see) for n, P, m0, see in ex.map(recording, sum(DAYS, ()))}
    P = [p for n in res for p in res[n][0]]; jobs = [(dst, res[dst][1], [p["fit"] if any(dst in g and p["rec"] in g and dst != p["rec"] for g in DAYS) else None for p in P]) for dst in res]
    with ProcessPoolExecutor(5) as ex: E = dict(ex.map(predict, jobs))
    for i, p in enumerate(P): others = [x for g in DAYS if p["rec"] in g for x in g if x != p["rec"]]; p["pred"] = float(np.mean([E[x][i] for x in others]))
    print("what the prediction sees: smallest move of the camera, mm, that it notices both ways, along the IMU's x, y, z:", {n: res[n][2] for n in res})
    print("recording piece pictures | sideways up/down forward | turning | distance mm | prediction worse by mm/s")
    for p in P: print(f"  {p['rec']} {p['k']} {p['pictures']:4d} | {p['push'][0]:.2f} {p['push'][1]:.2f} {p['push'][2]:.2f} | {p['turn']:.3f} | {p['dist']:.1f} | {p['pred']:.2f} {p.get('why', '')}")
    rec = np.array([p["rec"] for p in P]); dist, pred, turn = (np.array([p[k] for p in P]) for k in ("dist", "pred", "turn")); X = np.array([p["push"] for p in P]); print("no lever arm:", int(np.isinf(dist).sum()), "of", len(P), "; middle distance", np.median(dist).round(1), "mm")
    rng = np.random.default_rng(0); Rd, Rp, Rt = ranks(dist, rec), ranks(pred, rec), ranks(turn, rec)
    def shuffled(a, b): c = corr(a, b); return np.mean([corr(a, np.concatenate([rng.permutation(b[rec == n]) for n in dict.fromkeys(rec)])) <= c for _ in range(10000)])
    for name, v in (("SMALLEST", X.min(1)), ("SUM", X.sum(1)), ("sideways", X[:, 0]), ("up/down", X[:, 1]), ("forward", X[:, 2]), ("turning", turn)):
        r = ranks(v, rec); out = r - Rt * corr(r, Rt) * np.sqrt((r @ r) / (Rt @ Rt)); od = Rd - Rt * corr(Rd, Rt) * np.sqrt((Rd @ Rd) / (Rt @ Rt)); part = corr(out, od) if name != "turning" else np.nan
        print(f"{name:9s} a. {corr(r, Rd):+.2f}, as strong by chance {shuffled(r, Rd):.4f}; b. {({n: round(corr(r[rec == n], Rd[rec == n]), 2) for n in dict.fromkeys(rec)})}; c. without turning {part:+.2f}; d. {corr(r, Rp):+.2f}")
