"""Do the corners lie inwards by a share of the tag's side (print) or by pixels (search)? docs/evidence/camera_imu_pieces.md, the part added after the first result.
usage: e52_inwards.py <dump>..."""
import sys
from e51_pieces import *
for n in sys.argv[1:]:
    d = load(n); c = d["camera"]; k = c["intrinsics"]; K = np.array([[k["fx"], 0, k["cx"]], [0, k["fy"], k["cy"]], [0, 0, 1.]]); D = np.array(c["distortion"]["coefficients"], float)
    if c["model"] == "pinhole-equi": print(n, "fisheye: corners are first undistorted")
    P = [p for p in d["poses"] if len(p["ids"]) == 144]; imu = np.array(d["imu"]); w = np.degrees(np.linalg.norm(imu[:, 1:4], axis=1)); rows = []
    for p in P:
        X, x, ids = np.array(p["X"], float), np.array(p["px"], float), np.array(p["ids"]); DD, KK = D, K
        if c["model"] == "pinhole-equi": x = cv2.fisheye.undistortPoints(x.reshape(-1, 1, 2), K, D, P=K)[:, 0]; DD = np.zeros(4)
        o = np.argsort(ids); X, x, ids = X[o], x[o], ids[o]; g = X.reshape(36, 4, 3); mid = g.mean(1, keepdims=True); f = np.zeros(2); rv, tv = cv2.Rodrigues(np.array(p["R_ct"]))[0], (-np.array(p["R_ct"]) @ np.array(p["p_tc"])).reshape(3, 1)
        s = 0.0  # share by which a tag must be made smaller about its own middle to fit best
        for _ in range(4):
            Y = (mid + (g - mid) * (1 - s)).reshape(-1, 3); rv, tv = solve_pose(Y, x, rv, tv, KK, DD); e = x - project(Y, rv, tv, KK, DD); J = -(project((mid + (g - mid) * 1.005).reshape(-1, 3), rv, tv, KK, DD) - project((mid + (g - mid) * .995).reshape(-1, 3), rv, tv, KK, DD)) / .01; s += (J * e).sum() / (J * J).sum()
        q = x.reshape(36, 4, 2); side = np.linalg.norm(q - np.roll(q, 1, 1), axis=2).mean(); rows.append((s, side, s * side / 2, np.interp(p["t"], imu[:, 0], w)))
    r = np.array(rows); E = np.quantile(r[:, 1], [0, .25, .5, .75, 1]); G = [(r[:, 1] >= a) & (r[:, 1] <= b) for a, b in zip(E, E[1:])]
    print(f"{n}: {len(P)} whole boards; share {1e2*np.median(r[:,0]):.2f} %, inwards {np.median(r[:,2]):.2f} px at each corner along a side")
    M = np.array([np.median(r[m], 0) for m in G]); [print(f"   side {m[1]:.0f} px: share {1e2*m[0]:.2f} %, inwards {m[2]:.2f} px") for m in M]
    fixed = M[0, 0] * M[0, 1] / M[-1, 1] - M[0, 0]; print(f"   change of the share, smallest to largest side: {1e2*(M[-1,0]-M[0,0]):+.2f}; a fixed number of px would give {1e2*fixed:+.2f}: {(M[-1,0]-M[0,0])/fixed:.0%} of it")
    for i, m in enumerate(G): f = r[m, 3] > np.median(r[m, 3]); print(f"   group {i+1}: slow {np.median(r[m,3][~f]):.0f} deg/s {np.median(r[m,2][~f]):.2f} px, fast {np.median(r[m,3][f]):.0f} deg/s {np.median(r[m,2][f]):.2f} px")
