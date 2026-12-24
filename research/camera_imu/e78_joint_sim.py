"""The joint solve's control: the movement of a rig recording with a known camera, known place and a known board. docs/evidence/rig_recordings_20261224.md, joint solve, 2. usage: e78_joint_sim.py [bend mm]"""
import sys
from concurrent.futures import ThreadPoolExecutor
from joint import *
import cv2
from scipy.interpolate import LSQUnivariateSpline, UnivariateSpline
from scipy.spatial.transform import RotationSpline
SGN = np.array([[1., 1.], [-1, 1], [-1, -1], [1, -1]]); TRUE = dict(cam=[2390., 2396., 925., 605., -.087, .28, -.0015, -.001], shift=-.0215, bg=np.array([-.0004, -.0018, -.0013]), ba=np.array([.05, -.06, -.08]), place=np.array([.080, .048, -.024]), g=9.79)
def filled(t, h):  # knots every h seconds, where there are pictures between them
    q = np.arange(t[0] + h, t[-1] - h, h); n = np.searchsorted(t, q); out = [q[0]]; last = n[0]
    for a, b in zip(q[1:], n[1:]):
        if b - last >= 3: out.append(a); last = b
    return np.array(out)
def make(src, new, noise=.3, inward=.7, bend=0., seed=0, knots=0.):  # bend: height of the board's edges, metres, unknown to the solve; knots: seconds between the knots of the path, 0 = as rough as the poses are
    rng = np.random.default_rng(seed); d = load(src); st = start(src); D = ga.Data(d); f = ga.fit_attitude(D, st["R_ci"], st["gyro_bias"], st["shift_s"]); p, C, _ = ga.place(D, f); t = D.t[f["I"]]; Rci = np.array(st["R_ci"]); tci = -Rci @ TRUE["place"]
    Rti, pti = f["R"], p + f["R"] @ (np.array(st["R_ci"]).T @ np.array(st["t_ci"])); k = np.unique(np.searchsorted(t, np.arange(t[0], t[-1], max(.15, knots)))); k = k[np.r_[True, np.diff(t[k]) > .05]]; RS = RotationSpline(t[k], Rot.from_matrix(Rti[k])); w = 1 / np.maximum(np.sqrt(np.trace(C, axis1=1, axis2=2)), .003); PS = [UnivariateSpline(t, pti[:, a], w=w, k=5, s=len(t)) if not knots else LSQUnivariateSpline(t, pti[:, a], filled(t, knots), w=w, k=5) for a in range(3)]
    ti = np.arange(t[0] + .05, t[-1] - .05, .01); R = RS(ti); gd = np.array(st["g"]) / np.linalg.norm(st["g"]) * TRUE["g"]; acc = np.stack([s.derivative(2)(ti) for s in PS], 1); W = RS(ti, 1); W = R.inv().apply(W) if False else W  # RotationSpline's rates are in the body's axes
    h = 1e-4; W = (RS(ti - h).inv() * RS(ti + h)).as_rotvec() / (2 * h); imu = np.c_[ti, W + TRUE["bg"] + rng.normal(0, .003, W.shape), R.inv().apply(acc - gd) + TRUE["ba"] + rng.normal(0, .02, acc.shape)]
    cm = TRUE["cam"]; K = np.array([[cm[0], 0, cm[2]], [0, cm[1], cm[3]], [0, 0, 1.]]); dist = np.array(cm[4:]); X = np.array(max(d["poses"], key=lambda q: len(q["ids"]))["X"], float); ids = np.arange(144); m = (X[:, :2].max(0) + X[:, :2].min(0)) / 2; q = (X[:, :2] - m) / (m - X[:, :2].min(0)); Xb = X.copy(); Xb[:, 2] += bend * (q ** 2).sum(1) / 2; P = []
    for tc in np.array(d["frame_t"]):
        s = tc + TRUE["shift"]
        if s < ti[0] + .1 or s > ti[-1] - .1: continue
        Rc = Rci @ RS([s]).as_matrix()[0].T; T = tci - Rc @ np.array([float(u(s)) for u in PS]); rv = cv2.Rodrigues(Rc)[0]; pr = lambda Y: cv2.projectPoints(Y, rv, T, K, dist)[0][:, 0]; x = pr(Xb); a = pr(Xb + [5e-4, 0, 0]) - x; b = pr(Xb + [0, 5e-4, 0]) - x
        x = x + inward * (a / np.linalg.norm(a, axis=1)[:, None] * SGN[ids % 4, :1] + b / np.linalg.norm(b, axis=1)[:, None] * SGN[ids % 4, 1:]) + rng.normal(0, noise, x.shape); ok = ((x > 4) & (x < [1916, 1196])).all(1); ok = np.repeat(ok.reshape(-1, 4).all(1), 4)
        if ok.sum() < 16: continue
        P.append(dict(t=float(tc), ids=ids[ok].tolist(), X=X[ok].tolist(), px=x[ok].tolist(), R_ct=Rc.tolist(), p_tc=(-Rc.T @ T).tolist()))
    save(dict(d, poses=P, imu=imu.tolist()), new); return dict(R_ci=Rci.tolist(), n=len(P))
def repose(a, src, new):  # poses with another calibration, as a real run would have them
    d = load(a); c = load(src)["camera"]; k = c["intrinsics"]; K = np.array([[k["fx"], 0, k["cx"]], [0, k["fy"], k["cy"]], [0, 0, 1.]]); D = np.array(c["distortion"]["coefficients"], float); P = []
    for p in d["poses"]: R = np.array(p["R_ct"]); _, rv, tv = cv2.solvePnP(np.array(p["X"]), np.array(p["px"]), K, D, cv2.Rodrigues(R)[0], (-R @ np.array(p["p_tc"])).reshape(3, 1), True, cv2.SOLVEPNP_ITERATIVE); R = cv2.Rodrigues(rv)[0]; P.append(dict(p, R_ct=R.tolist(), p_tc=(-R.T @ tv[:, 0]).tolist()))
    save(dict(d, camera=c, poses=P), new)
def joint(names, every=3, camera=None, bend=False, size=False, camhold=(), least=0, **kw):  # the primary variant unless told otherwise
    s = [start(n) for n in names]; return spec([rec(n, board=n, every=every, st=q, least_corners=least) for n, q in zip(names, s)], {"a": dict(camera=camera or s[0]["camera"], hold=list(camhold))}, {n: dict(hold=[] if bend else ["bend"]) for n in names}, s[0], hold_size=not size, **kw)
if __name__ == "__main__":
    b = float(sys.argv[1]) if len(sys.argv) > 1 else 0.; kw = dict(wander_s=5.) if "J2" in sys.argv else {}; tag = f"s{int(10 * b)}"; T = {n: make(f"{n}_24", f"{tag}_{n}", bend=b * 1e-3, seed=i) for i, n in enumerate(("r1", "r2"))}; print({n: t["n"] for n, t in T.items()}, "bend", b, "mm")
    J = {}
    for c, src in (("2378", "new1a"), ("2410", "r1_24"), ("2424", "new1")):
        for n in T: repose(f"{tag}_{n}", src, f"{tag}_{n}_{c}")
    [start(f"{tag}_{n}_{c}") for n in T for c in ("2378", "2410", "2424")]
    for c in ("2378", "2410", "2424"): J[f"both, start {c}"] = joint([f"{tag}_{n}_{c}" for n in T], outer=6, **kw)
    for n in T: J[f"{n} alone, start 2410"] = joint([f"{tag}_{n}_2410"], outer=6, **kw)
    if b: J["both, bend free, start 2410"] = joint([f"{tag}_{n}_2410" for n in T], bend=True, outer=6, **kw)
    with ThreadPoolExecutor(3) as ex: R = list(ex.map(run, J.values()))
    for k, r in zip(J, R):
        if "error" in r: print(k, r); continue
        cm = np.array(r["cameras"]["a"]["camera"]); print(f"{k:28s} focal {100 * (cm[:2].mean() / np.mean(TRUE['cam'][:2]) - 1):+.2f} % | middle {(cm[2:4] - TRUE['cam'][2:4]).round(1).tolist()} px | place {(10 * cam_in_imu(r) - 1e3 * TRUE['place']).round(1).tolist()} mm | rotation {ang(T['r1']['R_ci'], r['R_ci']):.2f} deg | shift {[round(1e3 * (q['shift_s'] - TRUE['shift']), 2) for q in r['recordings'].values()]} ms | inwards {[round(q[0], 2) for q in r['boards'].values()]} px | {r['seconds']:.0f} s, settled {r['shift_settled']}", flush=True)
