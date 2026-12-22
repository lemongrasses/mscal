"""Simulation: what the choice of pictures does to fx. Covariance of a full intrinsics fit (fx fy cx cy k1 k2 p1 p2 + a pose per picture), 0.5 px corner noise,
and the shift of fx when the board is bowed in its middle (cylinder). usage: e21_two_boards.py aprilgrid|checkerboard <bow mm> [near m] [far m]
The checkerboard counts only when all of its corners are in the picture (mscal's search needs the whole board); an AprilGrid may be cut."""
import numpy as np, cv2, sys
K = np.array([[2424., 0, 944], [0, 2430, 619], [0, 0, 1]]); D = np.array([-.09, .33, 0, 0.]); r = np.random.default_rng(0)
def board(kind):
    if kind == "aprilgrid": p = .066 * 1.30303; q = [(c * p + a, w * p + e) for w in range(6) for c in range(6) for a, e in ((0, 0), (.066, 0), (.066, .066), (0, .066))]
    else: q = [(i * .06, j * .06) for j in range(8) for i in range(9)]
    X = np.c_[np.array(q), np.zeros(len(q))]; return X - (X.max(0) + X.min(0)) / 2
def views(X, dists, tilts, places):
    V = []
    for z in dists:
        for ax, ay in tilts:
            u, v = places[len(V) % len(places)]; R = cv2.Rodrigues(np.radians([ax, ay, 0.]))[0]; t = np.array([(u - 944) / 2424 * z, (v - 619) / 2430 * z, z])
            pi = cv2.projectPoints(X, R, t, K, D)[0][:, 0]; ok = (pi[:, 0] > 5) & (pi[:, 0] < 1915) & (pi[:, 1] > 5) & (pi[:, 1] < 1195)
            if ok.sum() > 20 and (whole is False or ok.all()): V.append((R, t, ok))
    return V
def fit(X, V, bow=0., noise=.5):
    H = (X[:, 0] / X[:, 0].max()) ** 2; Y = X + np.c_[0 * H, 0 * H, bow * (1 - H)]
    o = [X[k].astype(np.float32) for _, _, k in V]; i = [(cv2.projectPoints(Y[k], R, t, K, D)[0][:, 0] + r.normal(0, noise, (k.sum(), 2))).astype(np.float32) for R, t, k in V]
    f = cv2.calibrateCameraExtended(o, i, (1920, 1200), K.copy(), np.r_[D, 0], flags=cv2.CALIB_USE_INTRINSIC_GUESS | cv2.CALIB_FIX_K3); return f[1][0, 0], f[5][0, 0]
near, far = (float(x) for x in sys.argv[3:5]) if len(sys.argv) > 4 else (1.2, 2.5); whole = sys.argv[1] == "checkerboard"
P = [(960, 600), (620, 400), (1300, 400), (620, 800), (1300, 800)]
flat = [(a, b) for a in (-10, 0, 10) for b in (-10, 0, 10)] ; tilt = [(0, 0), (35, 0), (-35, 0), (0, 35), (0, -35), (25, 25), (-25, 25), (25, -25), (-25, -25)]
for kind in sys.argv[1:2]:
    X = board(kind)
    for tag, d, tl in ((f"{near} + {far} m, tilt to 10", (near, far), flat), (f"{near} + {far} m, tilt to 35", (near, far), tilt)):
        V = views(X, d, tl, P); a = np.array([fit(X, V)[0] for _ in range(8)]); b = np.mean([fit(X, V, float(sys.argv[2]) / 1000, .05)[0] for _ in range(2)])
        print(f"{kind:12s} {tag:24s} {len(V):3d} pictures: fx spread {a.std()/24.24:.3f} %, bow of {sys.argv[2]} mm moves fx by {(b-2424)/24.24:+.2f} %", flush=True)
