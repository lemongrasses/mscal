"""Control, added after the results: the place found on 2026-12-22 (three recordings together), scored on the two of 2026-12-23 exactly as the CAD's place was (b1).
usage: e50_control.py"""
from e49_together import *
K = json.load(open(f"{OUT}/together_a.json")); st = {n: solve(n, threads=4)["linear"] for n in ("new1", "new2")}
for v in (3, 6):
    c = VAR[v][0]; one = {n: together([data(n, v)], [st[n]], None) for n in st}; P = {"CAD, middle": CAD, "12-22 together": np.array(K[f"12-22 variant {v}"]["cam_mm"]) / 1e3}; res = {}
    for src, dst in (("new1", "new2"), ("new2", "new1")):
        q = whole(load(dst + c)); D = ga.Data(counted(q) if dst == "new1" else q); e = one[src]; h = held(D, e["R_ci"], np.array(st[dst]["gyro_bias"]), one[dst]["shift_s"][0]); n, S = draws(h); res["free", dst] = score(h, e["t_ci"], S)
        for k, p in P.items(): res[k, dst] = score(h, -e["R_ci"] @ p, S)
    for k in P:
        z = [res[k, d][0] - res["free", d][0] for d in ("new2", "new1")]; u = np.mean([res[k, d][1] - res["free", d][1] for d in ("new2", "new1")], 0); lo, hi = np.percentile(u, [2.5, 97.5])
        print(f"variant {v} {k}: against free {1e3*np.mean(z):+.2f} ({1e3*lo:+.2f} to {1e3*hi:+.2f}), by direction {1e3*z[0]:+.2f} {1e3*z[1]:+.2f}: {'worse' if lo > 0 and min(z) > 0 else 'not told apart'}", flush=True)
