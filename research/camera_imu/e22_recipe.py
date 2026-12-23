"""Simulation: the recipe of docs/guide/collect.md (circle 10 s, tilt 7 s with a push), today's solve against "gyro attitude" on the same corners,
and whether a focal length wrong on purpose is found. The motion follows camimu-live's motion4.py; here the CORNERS are made from the true motion (that one
puts noise on the finished pose), half of the boards are seen in part, and each picture gets a smooth error of its own, set so that the turning
error is the rig's (about 0.3 deg). No rolling shutter, no uneven times, no losses of IMU. usage: e22_recipe.py <push m> <push Hz> <losses> <focal error %> <seeds> [jobs] [seconds] [smooth px, .18: the turning error of the rig, about .28 deg] [board larger than stated, %] [first seed] [push to the side as well, m] [accelerometer scale error on x, %]"""
import sys, os
os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")
from lab import *
import gyroatt as ga, degrade
from scipy.ndimage import gaussian_filter1d as gf
ga.ROT_FLOOR, ga.LEVER_FLOOR = .02, .002  # chosen in e24_floor.py
push, hz, losses, ferr, seeds = float(sys.argv[1]), float(sys.argv[2]), sys.argv[3], float(sys.argv[4]) / 100, int(sys.argv[5])
jobs = int(sys.argv[6]) if len(sys.argv) > 6 else 2; T = float(sys.argv[7]) if len(sys.argv) > 7 else 120; smooth_px = float(sys.argv[8]) if len(sys.argv) > 8 else .18
size = 1 + float(sys.argv[9]) / 100 if len(sys.argv) > 9 else 1.0; side = float(sys.argv[11]) if len(sys.argv) > 11 else 0.0; ACX = 1 + float(sys.argv[12]) / 100 if len(sys.argv) > 12 else 1.0; first = int(sys.argv[10]) if len(sys.argv) > 10 else 0
R3 = load("rig3"); CAM = R3["camera"]; K = CAM["intrinsics"]; DI = CAM["distortion"]["coefficients"]
pitch = .066 * 1.30303; X = np.array([(c * pitch + a, r * pitch + b, 0) for r in range(6) for c in range(6) for a, b in ((0, 0), (.066, 0), (.066, .066), (0, .066))]); MID = (X.max(0) + X.min(0)) / 2
RCI = np.array([[.0106, .9998, -.0184], [.0117, .0183, .9998], [.9999, -.0108, -.0115]]); U, _, Vt = np.linalg.svd(RCI); RCI = U @ Vt; CI = np.array([.07, .05, -.03]); TCI = -RCI @ CI; DIST = 2.5; SHIFT = -.020
def sm(g, n, dt, tau): x = gf(g.standard_normal(n), tau / dt, mode="wrap"); return x / x.std()
def session(seed):
    g = np.random.default_rng(seed); dt = .002; n = int((T + 4) / dt); t = np.arange(n) * dt; sp = 1 + .25 * sm(g, n, dt, .5)
    env = {k: np.zeros(n) for k in ("circle", "back", "tilt")}; i = j = 0; plan = [("circle", 10), ("tilt", 7), ("back", 10), ("tilt", 7)]
    while i < n: k, s = plan[j % 4]; env[k][i:i + int(s / dt)] = 1; i += int(s / dt); j += 1
    env = {k: gf(v, .3 / dt) for k, v in env.items()}; A, R15, w = np.radians(6.5), np.radians(15), np.radians(35); c = np.cumsum(sp * w / A) * dt; h = np.radians(.8)
    pan = A * np.cos(c) * (env["circle"] + env["back"]) + h * sm(g, n, dt, .25); nod = A * np.sin(c) * (env["circle"] - env["back"]) + h * sm(g, n, dt, .25)
    roll = R15 * env["tilt"] * np.sin(np.cumsum(sp * w / R15) * dt) + h * sm(g, n, dt, .25); Rw = Rot.from_euler("YXZ", np.stack([pan, nod, roll], 1)); M = Rw.as_matrix(); f = M[:, :, 2]
    p = np.zeros((n, 3)); p[:, :2] = -.03 * f[:, :2] / np.sin(A) + .02 * np.stack([sm(g, n, dt, 1.) for _ in range(2)], 1)
    p[:, 2] = .02 * sm(g, n, dt, 1.) + env["tilt"] * push * np.sin(2 * np.pi * np.cumsum(hz * (1 + .2 * sm(g, n, dt, 1.))) * dt)
    if side: p[:, 0] += env["tilt"] * side * np.sin(2 * np.pi * np.cumsum(.37 * (1 + .2 * sm(g, n, dt, 1.))) * dt)
    Mi = M @ RCI; acc = np.gradient(np.gradient(p - Mi @ np.array([0, 0, 0.]) + 0 * p + np.einsum("nij,j->ni", M, TCI), dt, axis=0), dt, axis=0)  # IMU origin = camera + R_wc t_ci
    om = np.zeros((n, 3)); om[1:-1] = (Rw[:-2].inv() * Rw[2:]).as_rotvec() / (2 * dt); om = om @ RCI
    s = np.arange(1 / dt, (T + 3) / dt, .01 / dt).astype(int); gy = om[s] + .001 * g.standard_normal((len(s), 3)) + [.001, -.001, .001]
    ac = np.einsum("nji,nj->ni", Mi[s], acc[s] - [0, 9.79, 0]) + .01 * g.standard_normal((len(s), 3)) + [.02, -.01, .02]
    ac[:, 0] *= ACX
    q = np.arange(1.2 / dt, (T + 1.2) / dt, .05 / dt).astype(int); W = np.degrees(np.linalg.norm(om[q], axis=1)); u = np.repeat(g.random(len(q) // 3 + 1), 3)[:len(q)]
    kp = np.array([np.sqrt(degrade.KEEP[losses][min(int(v // 5), 9)]) for v in W]); P = []; off = np.array([0, 0, DIST]) - MID; Km = np.array([[K["fx"], 0, K["cx"]], [0, K["fy"], K["cy"]], [0, 0, 1.]])
    for a in np.where(u < kp)[0]:
        R = M[q[a]]; Y = (X * size + off - p[q[a]]) @ R; px = ga.cv2.projectPoints(Y, np.zeros(3), np.zeros(3), Km, np.array(DI))[0][:, 0]; ok = (px[:, 0] > 5) & (px[:, 0] < 1915) & (px[:, 1] > 5) & (px[:, 1] < 1195)
        if g.random() < .5: ax = g.integers(2); v = X[:, ax] / X.max(); cut = g.uniform(.3, .75); ok &= (v <= cut) if g.random() < .5 else (v >= 1 - cut)
        if ok.sum() < 12: continue
        e = (X - MID)[:, :2] / .25; B = np.c_[e, e[:, 0] * e[:, 1], e ** 2]; px = px + g.normal(0, .3, px.shape) + B @ g.normal(0, smooth_px / 2.2, (5, 2))
        P.append(dict(t=t[q[a]] - SHIFT, R_ct=R.T.tolist(), p_tc=(p[q[a]] - off).tolist(), ids=np.where(ok)[0].tolist(), px=px[ok].tolist(), X=X[ok].tolist()))
    cam = copy.deepcopy(CAM)
    for k in ("fx", "fy"): cam["intrinsics"][k] *= 1 + ferr
    d = dict(camera=cam, frame_dt=.05, frame_t=[], diagnostics={}, imu=np.c_[t[s], gy, ac].tolist(), poses=P); d = degrade.make(d, 0, None, 0.0)
    nm = f"sim_{os.getpid()}_{seed}"; path = save(d, nm); mid = float(T / 2 + 1.2); ref = dict(R_ci=RCI, t_ci=TCI, shift_s=SHIFT)
    try: L = [solve(nm, **o, threads=1).get("linear") for o in ({}, {"t_max": mid}, {"t_min": mid})]
    finally: os.unlink(path)
    D = ga.Data(d); st = L[0]; out = [len(P) / len(q)]; r0, m0, _ = diff(L[0], ref); h = diff(L[1], L[2]) if L[1] and L[2] else (np.nan,) * 3
    G = [ga.run(D, st, sel=x) for x in (D.t > -1, D.t <= mid, D.t > mid)]; e = diff(G[0], ref); hg = diff(G[1], G[2]); fo = ga.lever(D, G[0]["fit"], G[0]["p"], G[0]["Cp"], scale="focal"); bo = ga.lever(D, G[0]["fit"], G[0]["p"], G[0]["Cp"], scale="both")
    rr = np.degrees(np.median(np.linalg.norm(G[0]["fit"]["res"], axis=1)))
    return out + [rr, np.linalg.norm(st["excitation"]) if 0 else min(st["excitation"]), r0, m0, h[1] or np.nan, st["scale"], e[0], e[1], hg[1], G[0]["scale_cam"], fo["focal"] * 100, fo["focal_std"] * 100, diff(fo | dict(R_ci=G[0]["R_ci"]), ref)[1], *(bo["both"] * 100), *(bo["both_std"] * 100), bo["both_corr"], diff(bo | dict(R_ci=G[0]["R_ci"]), ref)[1]]
if __name__ == "__main__":
    from multiprocessing import Pool
    with Pool(jobs) as po: Q = np.array(po.map(session, range(first, first + seeds), chunksize=1), float)
    m = np.nanmedian(Q, 0); x = np.nanmax(Q, 0)
    print(f"push +-{push*100:.0f} cm {hz} Hz, to the side +-{side*100:.0f} cm, losses {losses}, f {ferr*100:+.0f} %, board {(size-1)*100:+.0f} %, accelerometer x {(ACX-1)*100:+.1f} %, sessions {first} to {first+seeds-1}: kept {m[0]:.0%}, turning error {m[1]:.2f} deg, excitation {m[2]:.3f}\n"
          f"   today: {m[3]:.2f} deg {m[4]:.1f} mm (worst {x[4]:.0f}), halves {m[5]:.0f} (worst {x[5]:.0f}), scale {m[6]:.3f} | gyro att.: {m[7]:.2f} deg {m[8]:.1f} mm (worst {x[8]:.0f}), halves {m[9]:.0f} (worst {x[9]:.0f}), scale {m[10]:.3f}\n"
          f"   focal found {m[11]:+.2f} % (spread {Q[:,11].std():.2f}, from {Q[:,11].min():+.2f} to {Q[:,11].max():+.2f}), stated +-{m[12]:.2f}; lever arm then {m[13]:.1f} mm (worst {x[13]:.0f})\n   focal and size together: focal {m[14]:+.2f} +-{m[16]:.2f}, size {m[15]:+.2f} +-{m[17]:.2f} %, correlation {m[18]:+.2f}; lever arm {m[19]:.1f} mm (worst {x[19]:.0f})", flush=True)
