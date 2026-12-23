"""What makes the turning error of the rig grow over seconds: step 4 of docs/evidence/camera_imu_error_growth.md, the measure tried on simulated sessions with a known truth. All limits are fixed there.
Turning of the camera between two pictures against the gyro's, in the axes of the camera at the first one: three scales (camera over gyro), bias, small rotation and time shift, fitted at once.
usage: e39_error_growth.py check|predict|measure <session>    session: whole21 or keep13. predict writes what is to be expected; measure refuses without it. The rig is refused until step 4 has passed."""
import json, os, sys
import numpy as np, cv2
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation as Rot
cv2.setNumThreads(1)
TRUTH = {"keep13": "build/recipe_results/recipe13_truth.json", "whole21": "build/recipe_results/carried/whole21_truth.json"}
APART, NEAR, EDGE, LEAST, HUBER = (.5, 1., 1.5, 2.), .025, 4., 16, np.radians(.3)
GIVEN, GRID, REPEATS, BLOCK = (1.1, .9), np.arange(-12, 13), 200, 10.
OUT = "build/steps/growth"

class Session:
    def __init__(s, name, cut=True):
        d = json.load(open(f"build/research/dump/{name}.json")); c = d["camera"]; k = c["intrinsics"]; W, H = c["width"], c["height"]
        s.K = np.array([[k["fx"], 0, k["cx"]], [0, k["fy"], k["cy"]], [0, 0, 1.]]); s.dist = np.array(c["distortion"]["coefficients"]); s.X, s.px, s.R, s.p, t = [], [], [], [], []; s.dropped = 0
        for q in d["poses"]:
            X, px, tag = np.array(q["X"], float), np.array(q["px"], float), np.array(q["ids"]) // 4
            if cut:
                near = (px[:, 0] < EDGE) | (px[:, 1] < EDGE) | (px[:, 0] > W - 1 - EDGE) | (px[:, 1] > H - 1 - EDGE); keep = ~np.isin(tag, tag[near]); X, px = X[keep], px[keep]
            if len(X) < LEAST: s.dropped += 1; continue
            s.X.append(X); s.px.append(px); s.R.append(q["R_ct"]); s.p.append(q["p_tc"]); t.append(q["t"])
        s.t, s.R, s.p = np.array(t), np.array(s.R), np.array(s.p); s.imu = np.array(d["imu"])
        I, J = [], []
        for a in APART:
            j = np.searchsorted(s.t, s.t + a); j = np.clip(j, 1, len(t) - 1); j -= (s.t + a - s.t[j - 1]) < (s.t[j] - s.t - a); ok = abs(s.t[j] - s.t - a) <= NEAR; I += list(np.flatnonzero(ok)); J += list(j[ok])
        s.I, s.J = np.array(I), np.array(J)

    def matrix(s, f): K = s.K.copy(); K[0, 0] *= f; K[1, 1] *= f; return K

    def exact(s): return [cv2.projectPoints(X, cv2.Rodrigues(R)[0], -R @ p, s.K, s.dist)[0][:, 0] for X, R, p in zip(s.X, s.R, s.p)]

    def solve(s, px, f):  # poses again from the corners, focal length times f, from the stored pose
        K = s.matrix(f); out = []
        for X, x, R, p in zip(s.X, px, s.R, s.p):
            t = -R @ p; t[2] *= f; _, r, _ = cv2.solvePnP(X, x, K, s.dist, cv2.Rodrigues(R)[0], t.reshape(3, 1), True, cv2.SOLVEPNP_ITERATIVE); out.append(cv2.Rodrigues(r)[0])
        out = np.array(out); s.far = int((angle(out, s.R) > 15).sum()); return out

    def turning(s, R): return Rot.from_matrix(R[s.I] @ R[s.J].transpose(0, 2, 1)).as_rotvec()

def angle(A, B): return np.degrees(np.linalg.norm(Rot.from_matrix(A @ B.transpose(0, 2, 1)).as_rotvec(), axis=1))

class Reference:
    """The turning to compare with, camera axes, with its change by bias, rotation and shift. From the gyro, or (prediction) from poses taken as the truth."""
    def __init__(s, S, t, A, w, R_ci):  # attitude A (axes of the sensor to the world) and rate w at the times t
        s.S, s.t, s.A, s.w, s.R = S, t, A, w, R_ci; M = A.as_matrix(); d = np.diff(t)[:, None, None]; s.B = np.concatenate([np.zeros((1, 3, 3)), np.cumsum(.5 * (M[1:] + M[:-1]) * d, 0)])
    def at(s, q):
        k = np.clip(np.searchsorted(s.t, q) - 1, 0, len(s.t) - 2); h = s.t[k + 1] - s.t[k]; u = np.clip((q - s.t[k]) / h, 0, 1); step = (s.A[k].inv() * s.A[k + 1]).as_rotvec()
        return s.A[k] * Rot.from_rotvec(step * u[:, None]), s.B[k] + u[:, None, None] * (s.B[k + 1] - s.B[k])
    def turning(s, bias, small, shift):
        A, B = s.at(s.S.t + shift); Q = A[s.S.I].inv() * A[s.S.J]; J = A[s.S.I].inv().as_matrix() @ (B[s.S.J] - B[s.S.I])
        Q = Rot.from_rotvec(-np.einsum("nij,j->ni", J, bias)) * Q; return Q.as_rotvec() @ (Rot.from_rotvec(small).as_matrix() @ s.R).T

def from_gyro(S, R_ci):
    t, w = S.imu[:, 0], S.imu[:, 1:4]; q = np.zeros((len(t), 4)); a = Rot.identity(); q[0] = a.as_quat()
    for i, r in enumerate(Rot.from_rotvec(.5 * (w[1:] + w[:-1]) * np.diff(t)[:, None])): a = a * r; q[i + 1] = a.as_quat()
    return Reference(S, t, Rot.from_quat(q), w, R_ci)

def from_poses(S): return Reference(S, S.t, Rot.from_matrix(S.R.transpose(0, 2, 1)), None, np.eye(3))

def fit(S, c, ref, shift0):
    """x: three scales, bias (rad/s), small rotation (rad), shift (s). Huber on each axis, its size fixed."""
    unit = np.r_[np.ones(3), np.full(3, .01), np.full(3, .01), .01]
    def rest(y): x = y * unit; return c - x[:3] * ref.turning(x[3:6], x[6:9], shift0 + x[9])
    f = lambda y: rest(y).ravel()
    r = least_squares(f, np.r_[np.ones(3), np.zeros(7)], loss="huber", f_scale=HUBER, x_scale="jac", method="trf"); y = r.x
    e = f(y); J = np.stack([(f(y + h) - f(y - h)) / 2e-4 for h in np.eye(10) * 1e-4], 1); k = ((S.t[S.I] - S.t[0]) // BLOCK).astype(int); n = k.max() + 1; J, E = J.reshape(-1, 3, 10), e.reshape(-1, 3); rng = np.random.default_rng(0); B = []
    for _ in range(REPEATS):  # blocks of 10 s drawn again; the fit straight about its result, weights renewed three times
        m = np.bincount(rng.integers(n, size=n), minlength=n)[k][:, None].astype(float); z = np.zeros(10)
        for _ in range(3): v = E + J @ z; W = m * np.minimum(1, HUBER / np.maximum(abs(v), 1e-12)); z = np.linalg.solve(np.einsum("nai,na,naj->ij", J, W, J), -np.einsum("nai,na,na->i", J, W, E))
        B.append((y + z)[:3])
    return y * unit, np.percentile(B, [2.5, 97.5], 0), float(np.degrees(np.median(np.linalg.norm(E, axis=1))))

def crossing(g, s):  # where a scale is 1, straight between the steps of the grid; every place
    return [float(g[i] + (1 - s[i]) * (g[i + 1] - g[i]) / (s[i + 1] - s[i])) for i in range(len(g) - 1) if (s[i] - 1) * (s[i + 1] - 1) <= 0 and s[i] != s[i + 1]]

if __name__ == "__main__":
    what, name = sys.argv[1:3]
    if name not in TRUTH: sys.exit("only the two simulated sessions, until step 4 has passed")
    os.makedirs(OUT, exist_ok=True); told = f"{OUT}/{name}_expected.json"
    if what == "check":
        S = Session(name, cut=False); a = angle(S.solve(S.px, 1.), S.R); print(f"{name}: solved again from all corners, {len(a)} poses against the stored ones: middle {np.median(a):.5f}, largest {a.max():.5f} deg"); sys.exit()
    S = Session(name); print(f"{name}: {len(S.t)} pictures, {S.dropped} left out (under {LEAST} corners), {len(S.I)} pairs", flush=True)
    if what == "predict":
        ref, px, out = from_poses(S), S.exact(), {}
        for f in GIVEN: x, r, e = fit(S, S.turning(S.solve(px, f)), ref, 0.); out[str(f)] = list(x[:3]); print(f"focal x {f}: expected scales x y z {x[:3].round(4)}, rest {e:.3f} deg, turned over 15 deg: {S.far}", flush=True)
        json.dump(out, open(told, "w")); sys.exit()
    exp = json.load(open(told)); T = json.load(open(TRUTH[name])); R0 = Rot.from_rotvec(np.radians([.5, -.5, .5])).as_matrix() @ np.array(T["R_cam_imu"]); ref = from_gyro(S, R0); s0 = T["timeshift_cam_imu_s"] + .005; ok = True; keep = {}
    x, r, e = fit(S, S.turning(S.solve(S.px, 1.)), ref, s0); keep["1.0"] = dict(x=list(x), range=r.tolist()); print(f"true focal length: scales {x[:3].round(4)}, 95 % {r.round(4).tolist()}, bias {x[3:6].round(5)}, shift {1e3 * (s0 + x[9]):.2f} ms, rest {e:.3f} deg", flush=True)
    for f in GIVEN:
        rows = [(int(g), *fit(S, S.turning(S.solve(S.px, f * (1 + g / 100))), ref, s0), S.far) for g in GRID]; sc = np.array([q[1][:3] for q in rows]); lo, hi = np.array([q[2][0] for q in rows]), np.array([q[2][1] for q in rows]); z = sc[12]; want = np.array(exp[str(f)]); truth = 100 * (1 / f - 1)
        for q in rows: print(f"  given x {f}, moved {q[0]:+3d} %: {q[1][:3].round(4)} 95 % x {q[2][:, 0].round(4)} y {q[2][:, 1].round(4)} rest {q[3]:.3f} over 15 deg {q[4]}")
        a = bool((abs(z[:2] - want[:2]) <= .01).all() and abs(z[2] - 1) <= .01); X = [crossing(GRID, sc[:, i]) for i in (0, 1)]; b = all(len(v) == 1 and abs(v[0] - truth) <= 2 for v in X)
        inside = [int(g) for g, l, h in zip(GRID, lo, hi) if (l[:2] <= 1).all() and (h[:2] >= 1).all()]; ok &= a and b; keep[str(f)] = dict(scales=sc.tolist(), low=lo.tolist(), high=hi.tolist())
        print(f"given x {f}: scales {z.round(4)}, expected {want.round(4)} -> {'pass' if a else 'FAIL'}; x and y are 1 at {[np.round(v, 2).tolist() for v in X]} %, truth {truth:+.2f} % -> {'pass' if b else 'FAIL'}; both ranges hold 1 at {inside}", flush=True)
    json.dump(keep, open(f"{OUT}/{name}_measured.json", "w")); print(name, "PASS" if ok else "STOP")
