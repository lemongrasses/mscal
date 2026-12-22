"""Simulation: can an AprilGrid that is bent, and hardly tilted, give a focal length 9 to 12 % too short? Mean shift of fx and its spread by noise,
for the largest tilt and the height of the middle. usage: e30_bent_grid_little_tilt.py <largest tilt, deg> [sets of pictures]
Middle nearer to the camera = high = negative. Pictures: 40, tilt even up to the largest, 1.3 to 2.6 m, places spread over the picture."""
import sys
tilt, sets = float(sys.argv[1]), int(sys.argv[2]) if len(sys.argv) > 2 else 6
sys.argv = ["x", "aprilgrid", "0"]; exec(open("e21_two_boards.py").read().split("P = [(960")[0].replace("near, far =", "near, far = 0, 0 #") + "\n")
X = board("aprilgrid"); H = {"cylinder": (X[:, 0] / X[:, 0].max()) ** 2, "bowl": (X[:, 0] ** 2 + X[:, 1] ** 2) / (2 * X[:, 0].max() ** 2)}
def pictures(g):
    V = []
    while len(V) < 40:
        z = g.uniform(1.3, 2.6); a = g.uniform(0, 2 * np.pi); q = np.radians(g.uniform(0, tilt)); u, v = g.uniform(450, 1470), g.uniform(330, 870)
        R = cv2.Rodrigues(q * np.array([np.cos(a), np.sin(a), 0.]))[0] @ cv2.Rodrigues(np.array([0, 0, g.normal(0, .1)]))[0]; t = np.array([(u - 944) / 2424 * z, (v - 619) / 2430 * z, z])
        pi = cv2.projectPoints(X, R, t, K, D)[0][:, 0]; ok = (pi[:, 0] > 5) & (pi[:, 0] < 1915) & (pi[:, 1] > 5) & (pi[:, 1] < 1195)
        if ok.sum() > 40: V.append((R, t, ok))
    return V
def fx(V, h, mm):
    Y = X + np.c_[0 * h, 0 * h, mm / 1000 * (1 - h)]
    o = [X[k].astype(np.float32) for _, _, k in V]; i = [(cv2.projectPoints(Y[k], R, t, K, D)[0][:, 0] + r.normal(0, .5, (k.sum(), 2))).astype(np.float32) for R, t, k in V]
    f = cv2.calibrateCamera(o, i, (1920, 1200), K.copy(), np.r_[D, 0], flags=cv2.CALIB_USE_INTRINSIC_GUESS | cv2.CALIB_FIX_K3); return (f[1][0, 0] / 2424 - 1) * 100, f[0]
VV = [pictures(np.random.default_rng(s)) for s in range(sets)]
for shape, h in H.items():
    for mm in (0, -1, -2, -5, 5):
        if mm == 0 and shape == "bowl": continue
        q = np.array([fx(V, h, mm) for V in VV]); print(f"tilt to {tilt:.0f} deg, {shape:8s} middle {mm:+d} mm: fx {q[:, 0].mean():+.2f} % (from {q[:, 0].min():+.2f} to {q[:, 0].max():+.2f}), rms {q[:, 1].mean():.2f} px", flush=True)
