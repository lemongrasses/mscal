"""The twelve variants of kind (a) in docs/evidence/camera_imu_towards_cad.md, scored by the number that decides. Prints no place, no tape, no CAD.
usage: e48_twelve.py estimate <recording> <program run 2424> <program run adopted> <least tags, or 0: without variants 7 to 9>   |   e48_twelve.py score
recordings: new1, new2; <recording>a is the same with the adopted calibration"""
import sys
from e47_held import *
OUT = os.path.join(W, "build", "steps", "towards"); os.makedirs(OUT, exist_ok=True)
def tags(p): return len({i // 4 for i in p["ids"]})
def rec(R, t, shift, halves=None, **k): return dict(R_ci=np.array(R).tolist(), t_ci=np.array(t).tolist(), shift_s=float(shift), halves=halves, **k)
def estimate(n, run, run_a, least):
    V = {}
    for first, f in ((1, run), (4, run_a)):
        for i, x in enumerate(json.load(open(f))):
            if x["status"] != "succeeded": print("variant", first + i, x["status"]); continue
            r, g = x["result"], x["diagnostics"]; s = g["refined"]["segments"] if "refined" in g else g["segments"]
            V[first + i] = rec(r["T_cam_imu"]["rotation"], r["T_cam_imu"]["translation"], r["timeshift_cam_imu_s"], [s["rotation_diff_deg"], 1e3 * s["translation_diff_m"], s["timeshift_diff_ms"]])
    d = load(n); T = [p["t"] for p in d["poses"]]; mid = (T[0] + T[-1]) / 2; w = solve(n, threads=4)["linear"]
    def gyro(q, start, scale=None):
        D = ga.Data(q); out = []
        for s in (D.t > -1, D.t <= mid, D.t > mid):
            fit = ga.fit_attitude(D, start["R_ci"], start["gyro_bias"], start["shift_s"], sel=s); p, C, _ = ga.place(D, fit); out.append(ga.lever(D, fit, p, C, scale=scale))
        r = out[0]; k = {} if scale is None else dict(focal=float(r["focal"]), focal_std=float(r["focal_std"])) if scale == "focal" else dict(focal=float(r["both"][0]), size=float(r["both"][1]), both_std=np.array(r["both_std"]).tolist())
        return rec(r["R_ci"], r["t_ci"], r["shift_s"], list(diff(out[1], out[2])), **k)
    V["py"] = gyro(d, w)  # the reference in Python of variant 3, for comparison only
    V[10] = gyro(counted(d) if n == "new1" else d, w); V[11] = gyro(d, w, "focal"); V[12] = gyro(d, w, "both")
    if least:
        q = dict(d, poses=[p for p in d["poses"] if tags(p) >= least]); k = f"tmp_{n}_tags"; path = save(q, k)
        try:
            o = dict(threads=4); a, b, c = (solve(k, **o, **s) for s in ({}, dict(t_max=mid), dict(t_min=mid))); print("least tags", least, "poses", len(q["poses"]), "today: correlation", a["linear"]["correlation"])
            V[7] = rec(a["linear"]["R_ci"], a["linear"]["t_ci"], a["linear"]["shift_s"], list(diff(b["linear"], c["linear"])))
            a, b, c = (solve(k, **o, refine=True, **s)["refined"] for s in ({}, dict(t_max=mid), dict(t_min=mid))); V[8] = rec(a["R_ci"], a["t_ci"], a["shift_s"], list(diff(b, c)))
        finally: os.unlink(path)
        V[9] = gyro(q, w)
    json.dump(dict(V={str(k): v for k, v in V.items()}, bias=np.array(w["gyro_bias"]).tolist()), open(f"{OUT}/{n}.json", "w"))
    for k, v in V.items(): print(n, k, "halves", np.round(v["halves"], 2), "shift ms", round(1e3 * v["shift_s"], 2), {a: np.round(b, 4) for a, b in v.items() if a in ("focal", "focal_std", "size", "both_std")}, flush=True)
def score_all():
    E = {n: json.load(open(f"{OUT}/{n}.json")) for n in ("new1", "new2")}; names = [k for k in E["new1"]["V"] if k in E["new2"]["V"]]; names.sort(key=lambda k: 0 if k == "py" else int(k)); res = {}
    for src, dst in (("new1", "new2"), ("new2", "new1")):
        q = {c: whole(load(dst + c)) for c in ("", "a")}; both = set.intersection(*({round(p["t"], 6) for p in v["poses"]} for v in q.values())); Dt = {}
        for c, v in q.items(): v = dict(v, poses=[p for p in v["poses"] if round(p["t"], 6) in both]); Dt[c] = ga.Data(counted(v) if dst == "new1" else v)
        H = {}
        for k in names:
            e = E[src]["V"][k]; H[k] = held(Dt["a" if k in "456" else ""], np.array(e["R_ci"]), np.array(E[dst]["bias"]), E[dst]["V"][k]["shift_s"])
        key = {k: [tuple(np.round(x, 6)) for x in np.c_[h["ta"], h["tb"], h["tc"]]] for k, h in H.items()}; common = set.intersection(*map(set, key.values()))
        for k, h in H.items(): m = np.array([x in common for x in key[k]]); H[k] = {a: b[m] for a, b in h.items()}
        blocks, S = draws(H[names[0]]); print(f"{src} held on {dst}: {len(common)} stretches, {blocks} blocks")
        for k in names: e = E[src]["V"][k]; res[k, dst] = score(H[k], np.array(e["t_ci"]), S, focal=e.get("focal", 0.0), size=e.get("size", 0.0))
    m = {k: np.mean([res[k, d][0] for d in ("new1", "new2")]) for k in names}; best = min((k for k in names if k != "py"), key=m.get)
    print("lowest number: variant", best)
    for k in names:
        z = [res[k, d][0] - res[best, d][0] for d in ("new2", "new1")]; u = np.mean([res[k, d][1] - res[best, d][1] for d in ("new2", "new1")], 0); lo, hi = np.percentile(u, [2.5, 97.5]); worse = lo > 0 and min(z) > 0
        print(f"variant {k:>2s}: on new2 {1e3*res[k,'new2'][0]:.2f}, on new1 {1e3*res[k,'new1'][0]:.2f}, mean {1e3*m[k]:.2f} mm/s; against {best}: {1e3*np.mean(z):+.2f} ({1e3*lo:+.2f} to {1e3*hi:+.2f}), by direction {1e3*z[0]:+.2f} {1e3*z[1]:+.2f}: {'the lowest' if k == best else 'worse' if worse else 'not told apart'}")
if __name__ == "__main__": estimate(sys.argv[2], sys.argv[3], sys.argv[4], int(sys.argv[5])) if sys.argv[1] == "estimate" else score_all()
