"""Gyro attitude from several recordings together: one rotation, one lever arm (and one focal length, one board size); bias, shift, gravity of each.
Each recording's own solution with its covariance is combined, which is the stacked least-squares solution as far as the problem is linear.
Also kind (b): the place given, in part, or weighted. docs/evidence/camera_imu_towards_cad.md. Prints no distance to the CAD.
usage: e49_together.py a | b"""
from e48_twelve import *
CAD = np.array([72.45, 60.1, -19.9]) / 1e3; ENDS = [np.array([58.7, 60.1, -19.9]) / 1e3, np.array([86.2, 60.1, -19.9]) / 1e3]; PRIOR = np.array([12, 8, 2.5]) / 1e3
VAR = {3: ("", None, 0, 0), 6: ("a", None, 0, 0), 9: ("", None, 1, 0), 10: ("", None, 0, 1), 11: ("", "focal", 0, 0), 12: ("", "both", 0, 0)}  # calibration, extra unknowns, least tags, counted
def data(n, v, N=None):
    c, scale, few, cnt = VAR[v]; q = load(n + c)
    if few: q = dict(q, poses=[p for p in q["poses"] if tags(p) >= (N or {"new1": 17, "new2": 22}[n])])
    return ga.Data(counted(q) if cnt and n in ("new1", "rig1") else q)
def spread(c, std): k = std / np.sqrt(np.diag(c)); return c * np.outer(k, k)
def together(DS, starts, scale, sel=None):
    sel = sel or [None] * len(DS); F = [ga.fit_attitude(D, w["R_ci"], w["gyro_bias"], w["shift_s"], sel=s) for D, w, s in zip(DS, starts, sel)]
    R = F[0]["R_ci"]
    for _ in range(5):
        I = [np.linalg.inv(f["cov"][:3, :3]) for f in F]; R = R @ Rot.from_rotvec(np.linalg.solve(sum(I), sum(i @ Rot.from_matrix(R.T @ f["R_ci"]).as_rotvec() for i, f in zip(I, F)))).as_matrix()
    out = []
    for D, f, s in zip(DS, F, sel): h = ga.fit_attitude(D, R, f["bias"], f["shift_s"], sel=s, hold_R=True); p, C, _ = ga.place(D, h); out.append(ga.lever(D, h, p, C, scale=scale))
    j = list(range(3)) + list(range(9, out[0]["cov"].shape[0])); X = [np.r_[o["t_ci"], [] if scale is None else [o["focal"]] if scale == "focal" else o["both"]] for o in out]
    cov = [o["cov"][np.ix_(j, j)] for o in out]; I = [np.linalg.inv(c) for c in cov]; x = np.linalg.solve(sum(I), sum(i @ v for i, v in zip(I, X)))
    S = [spread(o["cov"][:3, :3], o["std"]) for o in out]  # the larger of the two stated errors: for the weighted value of (b)
    return dict(R_ci=R, t_ci=x[:3], extra=x[3:], shift_s=[o["shift_s"] for o in out], cov=np.linalg.inv(sum(np.linalg.inv(c) for c in S)), each=out, R_each=[f["R_ci"] for f in F])
def halves(DS): return [[D.t <= (D.t[0] + D.t[-1]) / 2 for D in DS], [D.t > (D.t[0] + D.t[-1]) / 2 for D in DS]]
def report(tag, r, a, b, keep):
    c = -r["R_ci"].T @ r["t_ci"]; ax = np.array([[0, 1., 0], [0, 0, 1], [1, 0, 0]])
    keep[tag] = dict(R_ci=r["R_ci"].tolist(), t_ci=r["t_ci"].tolist(), shift_s=r["shift_s"], cam_mm=(1e3 * c).tolist(), extra=r["extra"].tolist(), std_mm=(1e3 * np.sqrt(np.diag(r["R_ci"].T @ r["cov"] @ r["R_ci"]))).tolist())
    print(f"{tag}: from exactly parallel axes {ang(ax, r['R_ci']):.2f} deg (about the IMU's x, y, z: {np.degrees(Rot.from_matrix(ax.T @ r['R_ci']).as_rotvec()).round(2)}); shifts ms {np.round(1e3*np.array(r['shift_s']),2)}; halves {ang(a['R_ci'], b['R_ci']):.2f} deg {1e3*np.linalg.norm(a['t_ci']-b['t_ci']):.1f} mm; between the recordings {ang(r['R_each'][0], r['R_each'][-1]):.2f} deg {1e3*np.linalg.norm(r['each'][0]['t_ci']-r['each'][-1]['t_ci']):.1f} mm; extra unknowns {r['extra'].round(4)}", flush=True)
def go(names, tag, keep, vs=VAR, N=None):
    st = [solve(n, threads=4)["linear"] for n in names]
    for v in vs:
        DS = [data(n, v, N) for n in names]; r = together(DS, st, VAR[v][1]); a, b = (together(DS, st, VAR[v][1], s) for s in halves(DS)); report(f"{tag} variant {v}" + (f" N={N}" if N else ""), r, a, b, keep)
def given(R, t, cov, kind, at=CAD):  # the place in the IMU's axes: given, y and z given, or weighted
    c, C = -R.T @ t, R.T @ cov @ R
    if kind == "b1": c = at
    if kind == "b2": c = np.r_[c[0] - C[0, 1:] @ np.linalg.solve(C[1:, 1:], c[1:] - at[1:]), at[1:]]
    if kind == "b3": P = np.diag(PRIOR ** -2.); c = np.linalg.solve(np.linalg.inv(C) + P, np.linalg.solve(C, c) + P @ at)
    return -R @ c
if __name__ == "__main__":
    keep = {}
    if sys.argv[1] == "a":
        go(("new1", "new2"), "both", keep); rig = ("rig1", "rig2", "rig3"); go(rig, "12-22", keep, [3, 10, 11, 12]); [go(rig, "12-22", keep, [9], N) for N in (17, 22)]
        if os.path.exists(os.path.join(B, "dump", "rig3a.json")): go(rig, "12-22", keep, [6])
    else:
        st = {n: solve(n, threads=4)["linear"] for n in ("new1", "new2")}
        for v in (3, 6):
            c = VAR[v][0]; one = {n: together([data(n, v)], [st[n]], None) for n in st}; joint = together([data(n, v) for n in st], list(st.values()), None); res = {}
            for k in ("b2", "b3"): t = given(joint["R_ci"], joint["t_ci"], joint["cov"], k); keep[f"{v} {k}"] = dict(R_ci=joint["R_ci"].tolist(), t_ci=t.tolist(), cam_mm=(-1e3 * joint["R_ci"].T @ t).tolist())
            for src, dst in (("new1", "new2"), ("new2", "new1")):
                q = whole(load(dst + c)); D = ga.Data(counted(q) if dst == "new1" else q); e = one[src]; h = held(D, e["R_ci"], np.array(st[dst]["gyro_bias"]), one[dst]["shift_s"][0]); n, S = draws(h)
                T = {"free": e["t_ci"], "b1": given(e["R_ci"], e["t_ci"], e["cov"], "b1"), "b1 near end": given(e["R_ci"], e["t_ci"], e["cov"], "b1", ENDS[0]), "b1 far end": given(e["R_ci"], e["t_ci"], e["cov"], "b1", ENDS[1]), "b2": given(e["R_ci"], e["t_ci"], e["cov"], "b2"), "b3": given(e["R_ci"], e["t_ci"], e["cov"], "b3")}
                for k, t in T.items(): res[k, dst] = score(h, t, S)
                own = one[dst]; print(f"variant {v}, same data {dst}, middle error mm/s: free {1e3*np.median(errors(h, own['t_ci'])):.2f}, b1 {1e3*np.median(errors(h, -e['R_ci'] @ CAD)):.2f}")
            for k in T:
                z = [res[k, d][0] - res["free", d][0] for d in ("new2", "new1")]; u = np.mean([res[k, d][1] - res["free", d][1] for d in ("new2", "new1")], 0); lo, hi = np.percentile(u, [2.5, 97.5])
                print(f"variant {v} {k}: on new2 {1e3*res[k,'new2'][0]:.2f}, on new1 {1e3*res[k,'new1'][0]:.2f}; against free {1e3*np.mean(z):+.2f} ({1e3*lo:+.2f} to {1e3*hi:+.2f}), by direction {1e3*z[0]:+.2f} {1e3*z[1]:+.2f}: {'worse' if lo > 0 and min(z) > 0 else 'better' if hi < 0 and max(z) < 0 else 'not told apart'}", flush=True)
    json.dump(keep, open(f"{OUT}/together_{sys.argv[1]}.json", "w"))
