"""Simulation: step 2 from one distance or from two, and how well the focal length then comes out. The rule: docs/evidence/camera_imu_two_distances.md. The movement, the corners and the noise are e22_recipe.py's (circle 10 s, roll 7 s with a push); three changes:
the board is cut by the picture's edge only, the second half can be from another distance, and the pictures of the 6 s around the middle are left out. usage: e87_two_distances.py <near m> <far m> <first seed> <seeds> [jobs]; results are added to build/research/out/two_distances.json"""
import sys, os, time
os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")
from lab import *
import gyroatt as ga, degrade
from scipy.ndimage import gaussian_filter1d as gf
ga.ROT_FLOOR, ga.LEVER_FLOOR = .02, .002  # chosen in e24_floor.py
push, hz, losses, T, smooth_px = .10, .5, "rig3", 120, .18
R3 = load("rig3"); CAM = R3["camera"]; K = CAM["intrinsics"]; DI = CAM["distortion"]["coefficients"]
pitch = .066 * 1.30303; X = np.array([(c * pitch + a, r * pitch + b, 0) for r in range(6) for c in range(6) for a, b in ((0, 0), (.066, 0), (.066, .066), (0, .066))]); MID = (X.max(0) + X.min(0)) / 2
RCI = np.array([[.0106, .9998, -.0184], [.0117, .0183, .9998], [.9999, -.0108, -.0115]]); U, _, Vt = np.linalg.svd(RCI); RCI = U @ Vt; CI = np.array([.07, .05, -.03]); TCI = -RCI @ CI; SHIFT = -.020
def sm(g, n, dt, tau): x = gf(g.standard_normal(n), tau / dt, mode="wrap"); return x / x.std()
def session(job):
    seed, z0, z1 = job; DIST = z0; begin = time.time()
    g = np.random.default_rng(seed); dt = .002; n = int((T + 4) / dt); t = np.arange(n) * dt; sp = 1 + .25 * sm(g, n, dt, .5)
    env = {k: np.zeros(n) for k in ("circle", "back", "tilt")}; i = j = 0; plan = [("circle", 10), ("tilt", 7), ("back", 10), ("tilt", 7)]
    while i < n: k, s = plan[j % 4]; env[k][i:i + int(s / dt)] = 1; i += int(s / dt); j += 1
    env = {k: gf(v, .3 / dt) for k, v in env.items()}; A, R15, w = np.radians(6.5), np.radians(15), np.radians(35); c = np.cumsum(sp * w / A) * dt; h = np.radians(.8)
    pan = A * np.cos(c) * (env["circle"] + env["back"]) + h * sm(g, n, dt, .25); nod = A * np.sin(c) * (env["circle"] - env["back"]) + h * sm(g, n, dt, .25)
    roll = R15 * env["tilt"] * np.sin(np.cumsum(sp * w / R15) * dt) + h * sm(g, n, dt, .25); Rw = Rot.from_euler("YXZ", np.stack([pan, nod, roll], 1)); M = Rw.as_matrix(); f = M[:, :, 2]
    p = np.zeros((n, 3)); p[:, :2] = -.03 * f[:, :2] / np.sin(A) + .02 * np.stack([sm(g, n, dt, 1.) for _ in range(2)], 1)
    p[:, 2] = .02 * sm(g, n, dt, 1.) + env["tilt"] * push * np.sin(2 * np.pi * np.cumsum(hz * (1 + .2 * sm(g, n, dt, 1.))) * dt)
    half = T / 2 + 1.2; walk = np.clip((t - half + 2) / 4, 0, 1); p[:, 2] -= (z1 - z0) * walk ** 3 * (10 - 15 * walk + 6 * walk ** 2)  # 4 s, without a jump of the speed
    Mi = M @ RCI; acc = np.gradient(np.gradient(p - Mi @ np.array([0, 0, 0.]) + 0 * p + np.einsum("nij,j->ni", M, TCI), dt, axis=0), dt, axis=0)  # IMU origin = camera + R_wc t_ci
    om = np.zeros((n, 3)); om[1:-1] = (Rw[:-2].inv() * Rw[2:]).as_rotvec() / (2 * dt); om = om @ RCI
    s = np.arange(1 / dt, (T + 3) / dt, .01 / dt).astype(int); gy = om[s] + .001 * g.standard_normal((len(s), 3)) + [.001, -.001, .001]
    ac = np.einsum("nji,nj->ni", Mi[s], acc[s] - [0, 9.79, 0]) + .01 * g.standard_normal((len(s), 3)) + [.02, -.01, .02]
    q = np.arange(1.2 / dt, (T + 1.2) / dt, .05 / dt).astype(int); W = np.degrees(np.linalg.norm(om[q], axis=1)); u = np.repeat(g.random(len(q) // 3 + 1), 3)[:len(q)]
    kp = np.array([np.sqrt(degrade.KEEP[losses][min(int(v // 5), 9)]) for v in W]); P = []; shown = []; off = np.array([0, 0, DIST]) - MID; Km = np.array([[K["fx"], 0, K["cx"]], [0, K["fy"], K["cy"]], [0, 0, 1.]])
    for a in np.where((u < kp) & (abs(t[q] - half) > 3))[0]:
        R = M[q[a]]; Y = (X + off - p[q[a]]) @ R; px = ga.cv2.projectPoints(Y, np.zeros(3), np.zeros(3), Km, np.array(DI))[0][:, 0]; ok = (px[:, 0] > 5) & (px[:, 0] < 1915) & (px[:, 1] > 5) & (px[:, 1] < 1195)
        shown.append(ok.all())
        if ok.sum() < 12: continue
        e = (X - MID)[:, :2] / .25; B = np.c_[e, e[:, 0] * e[:, 1], e ** 2]; px = px + g.normal(0, .3, px.shape) + B @ g.normal(0, smooth_px / 2.2, (5, 2))
        P.append(dict(t=t[q[a]] - SHIFT, R_ct=R.T.tolist(), p_tc=(p[q[a]] - off).tolist(), ids=np.where(ok)[0].tolist(), px=px[ok].tolist(), X=X[ok].tolist()))
    out = dict(seed=seed, near=z0, far=z1, kept=len(P) / len(q), whole=float(np.mean(shown))); ref = dict(R_ci=RCI, t_ci=TCI, shift_s=SHIFT)
    for wrong in (0., .01):
        cam = copy.deepcopy(CAM)
        for k in ("fx", "fy"): cam["intrinsics"][k] *= 1 + wrong
        d = degrade.make(dict(camera=cam, frame_dt=.05, frame_t=[], diagnostics={}, imu=np.c_[t[s], gy, ac].tolist(), poses=copy.deepcopy(P)), 0, None, 0.0); nm = f"/dev/shm/mscal_two_{os.getpid()}"; path = save(d, nm)
        try: L = [solve(nm, **o, threads=1).get("linear") for o in ({}, {"t_max": half}, {"t_min": half})]
        finally: os.unlink(path)
        D = ga.Data(d); G = [ga.run(D, L[0], sel=x) for x in (D.t > -1, D.t <= half, D.t > half)]; fo = ga.lever(D, G[0]["fit"], G[0]["p"], G[0]["Cp"], scale="focal"); h, hl = diff(G[1], G[2]), diff(L[1], L[2]) if L[1] and L[2] else (99., 999., 99.)
        r = dict(turning=min(L[0]["excitation"]), corr=L[0]["correlation"], scale=G[0]["scale_cam"], halves=h, place_mm=diff(G[0], ref)[1], turn_deg=diff(G[0], ref)[0], focal_px=2400 * ((1 + wrong) / (1 + fo["focal"]) - 1), focal_std_px=2400 * fo["focal_std"], place_focal_mm=diff(fo | dict(R_ci=G[0]["R_ci"]), ref)[1], today_scale=L[0]["scale"], today_halves=hl, today_mm=diff(L[0], ref)[1])
        r["ok"] = bool(r["turning"] >= .2 and r["corr"] >= .9 and abs(1 - r["scale"]) <= .03 and h[0] <= 1 and h[1] <= 20 and h[2] <= 5); out["true" if wrong == 0 else "wrong"] = r
    out["seconds"] = time.time() - begin; return json.loads(json.dumps(out, default=float))
if __name__ == "__main__":
    from multiprocessing import Pool
    near, far, first, many_ = float(sys.argv[1]), float(sys.argv[2]), int(sys.argv[3]), int(sys.argv[4]); F = os.path.join(B, "out", "two_distances.json"); done = json.load(open(F)) if os.path.exists(F) else {}
    todo = [(s, near, far) for s in range(first, first + many_) if f"{near}_{far}_{s}" not in done]
    with Pool(int(sys.argv[5]) if len(sys.argv) > 5 else 1) as po:
        for r in po.imap_unordered(session, todo):
            done[f"{near}_{far}_{r['seed']}"] = r; json.dump(done, open(F + ".new", "w")); os.replace(F + ".new", F); print(f"{near} / {far} m, session {r['seed']}: {r['seconds']:.0f} s, whole board {r['whole']:.0%}, kept {r['kept']:.0%}", flush=True)
