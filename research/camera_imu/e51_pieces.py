"""Why are the corners of a small piece of the board wrong together? Candidates, limits and control: docs/evidence/camera_imu_pieces.md.
usage: e51_pieces.py <program run of new1, last entry gyro attitude> <the same of new2>"""
import sys
from concurrent.futures import ProcessPoolExecutor
from lab import *
import cv2
cv2.setNumThreads(1); CELL, LEAST, W_, H_ = 120, 50, 1920, 1200; NAMES = ("new1", "new2")
def turn(A, C): return np.degrees(np.arccos(np.clip((np.einsum("...ij,...ij->...", A, C) - 1) / 2, -1, 1)))
def read(n, run):
    d = load(n); r = json.load(open(run))[-1]["result"]; c = d["camera"]; k = c["intrinsics"]
    K = np.array([[k["fx"], 0, k["cx"]], [0, k["fy"], k["cy"]], [0, 0, 1.]]); dist = np.array(c["distortion"]["coefficients"])
    Rci, bias, shift = np.array(r["T_cam_imu"]["rotation"]), np.array(r["gyro_bias_rad_s"]), r["timeshift_cam_imu_s"]
    imu = np.array(d["imu"]); t, w = imu[:, 0], imu[:, 1:4] - bias; Q = [Rot.identity()]
    for s in Rot.from_rotvec(.5 * (w[1:] + w[:-1]) * np.diff(t)[:, None]): Q.append(Q[-1] * s)
    Q = np.array([q.as_quat() for q in Q]); T = np.array([p["t"] for p in d["poses"]]); x = T + shift; j = np.clip(np.searchsorted(t, x) - 1, 0, len(t) - 2); a, b = Rot.from_quat(Q[j]), Rot.from_quat(Q[j + 1])
    Z = np.einsum("nij,jk->nik", (a * Rot.from_rotvec((a.inv() * b).as_rotvec() * ((x - t[j]) / (t[j + 1] - t[j]))[:, None])).as_matrix(), Rci.T)
    P = [dict(X=np.array(p["X"], float), x=np.array(p["px"], float), ids=np.array(p["ids"]), rv=cv2.Rodrigues(np.array(p["R_ct"]))[0], tv=(-np.array(p["R_ct"]) @ np.array(p["p_tc"])).reshape(3, 1), tags=len({i // 4 for i in p["ids"]})) for p in d["poses"]]
    R = np.array([p["R_ct"] for p in d["poses"]]); B = np.einsum("nij,njk->nik", Z, R); tags = np.array([p["tags"] for p in P])
    pieces = np.flatnonzero(tags < 18); truth = {}
    for i in pieces:  # the board's attitude in the camera, carried over by the gyro
        m = np.flatnonzero((abs(T - T[i]) <= .5) & (tags >= 24))
        if len(m) >= 4: truth[i] = Z[i].T @ Rot.from_matrix(B[m]).mean().as_matrix()
    return dict(name=n, K=K, dist=dist, P=P, truth=truth, pieces=pieces, whole=np.flatnonzero(tags == 36))
def project(X, rv, tv, K, D): return cv2.projectPoints(X, rv, tv, K, D)[0][:, 0]
def solve_pose(X, x, rv, tv, K, D): _, rv, tv = cv2.solvePnP(X, x, K, D, rv.copy(), tv.copy(), True, cv2.SOLVEPNP_ITERATIVE); return rv, tv
def cell(x): return np.clip((x[:, 1] // CELL).astype(int), 0, H_ // CELL - 1), np.clip((x[:, 0] // CELL).astype(int), 0, W_ // CELL - 1)
def apply(p, F, sel=None):  # corners and board points with the patterns taken out
    X, x = p["X"].copy(), p["x"].copy()
    if "A" in F: a, b = cell(p["x"]); x = x - F["A"][a, b]
    if "C" in F: x = x - np.einsum("nij,nj->ni", sides(p), F["C"][p["ids"] % 4])
    if "B" in F: X[:, 2] += F["B"][p["ids"] // 4]
    return X, x
def sides(p):  # the tag's two sides as directions in the picture, for each corner (2 x 2)
    R = cv2.Rodrigues(p["rv"])[0]; a = R[:2, :2] / np.linalg.norm(R[:2, :2], axis=0); return np.repeat(a[None], len(p["x"]), 0)
def learn(D, kinds, rounds=8, most=600):
    I = D["whole"]; I = I[np.linspace(0, len(I) - 1, min(most, len(I))).astype(int)]; F = {}
    if "A" in kinds: F["A"] = np.zeros((H_ // CELL, W_ // CELL, 2))
    if "B" in kinds: F["B"] = np.zeros(36)
    if "C" in kinds: F["C"] = np.zeros((4, 2))
    for _ in range(rounds):
        sA, nA = np.zeros((H_ // CELL, W_ // CELL, 2)), np.zeros((H_ // CELL, W_ // CELL)); sB, nB = np.zeros(36), np.zeros(36); sC, nC = np.zeros((4, 2)), np.zeros(4)
        for i in I:
            p = D["P"][i]; X, x = apply(p, F); rv, tv = solve_pose(X, x, p["rv"], p["tv"], D["K"], D["dist"]); e = x - project(X, rv, tv, D["K"], D["dist"]); ok = np.linalg.norm(e, axis=1) < 5
            if "A" in kinds: a, b = cell(p["x"]); np.add.at(sA, (a[ok], b[ok]), e[ok]); np.add.at(nA, (a[ok], b[ok]), 1)
            if "B" in kinds: h = np.array([0, 0, 1e-3]); g = (project(X + h, rv, tv, D["K"], D["dist"]) - project(X - h, rv, tv, D["K"], D["dist"])) / 2e-3; k = p["ids"] // 4; np.add.at(sB, k[ok], (g * e).sum(1)[ok]); np.add.at(nB, k[ok], (g * g).sum(1)[ok])
            if "C" in kinds: s = np.linalg.solve(sides(p), e[..., None])[..., 0]; k = p["ids"] % 4; np.add.at(sC, k[ok], s[ok]); np.add.at(nC, k[ok], 1)
        if "A" in kinds: F["A"] += np.where(nA[..., None] >= LEAST, sA / np.maximum(nA, 1)[..., None], 0); F["nA"] = nA
        if "B" in kinds:
            F["B"] += sB / nB; q = np.array([[j % 6, j // 6, 1.] for j in range(36)]); F["B"] -= q @ np.linalg.lstsq(q, F["B"], rcond=None)[0]
        if "C" in kinds: F["C"] += sC / nC[:, None]; F["C"] -= F["C"].mean(0)
    return F
def mirrored(F):
    G = dict(F)
    if "A" in F: G["A"] = F["A"][:, ::-1].copy()
    if "B" in F: G["B"] = F["B"].reshape(6, 6)[:, ::-1].reshape(36).copy()
    return G
def off(D, i, F, gyro_start=False):
    p = D["P"][i]; X, x = apply(p, F); rv, tv = (cv2.Rodrigues(D["truth"][i])[0], p["tv"]) if gyro_start else (p["rv"], p["tv"]); rv, tv = solve_pose(X, x, rv, tv, D["K"], D["dist"]); e = x - project(X, rv, tv, D["K"], D["dist"]); return turn(cv2.Rodrigues(rv)[0], D["truth"][i]), np.sqrt((e ** 2).sum(1).mean()), rv, tv
def linked(D, most=600):  # covariance of a tag's 8 errors on whole boards, along the tag's sides
    S = []; I = D["whole"]
    for i in I[np.linspace(0, len(I) - 1, min(most, len(I))).astype(int)]:
        p = D["P"][i]; e = p["x"] - project(p["X"], p["rv"], p["tv"], D["K"], D["dist"]); s = np.linalg.solve(sides(p), e[..., None])[..., 0]
        for g in range(36): m = np.flatnonzero(p["ids"] // 4 == g); m = m[np.argsort(p["ids"][m] % 4)]; v = s[m].reshape(-1); S.append(v) if np.abs(v).max() < 5 else None
    S = np.array(S); return S.T @ S / len(S)
def unsure(D, i, C):  # the plain least-squares pose's covariance under linked errors; largest direction, deg
    p = D["P"][i]; J = cv2.projectPoints(p["X"], p["rv"], p["tv"], D["K"], D["dist"])[1][:, :6]; A = np.linalg.inv(J.T @ J); M = np.zeros((6, 6)); s = sides(p)
    for g in set(p["ids"] // 4):
        m = np.flatnonzero(p["ids"] // 4 == g); c = p["ids"][m] % 4; ix = np.stack([2 * c, 2 * c + 1], 1).reshape(-1); T = np.zeros((2 * len(m), 2 * len(m)))
        for q in range(len(m)): T[2 * q:2 * q + 2, 2 * q:2 * q + 2] = s[m[q]]
        j = J[np.stack([2 * m, 2 * m + 1], 1).reshape(-1)]; M += j.T @ T @ C[np.ix_(ix, ix)] @ T.T @ j
    return np.degrees(np.sqrt(np.linalg.eigvalsh((A @ M @ A)[:3, :3])[-1]))
def focal(D, F, most=60):  # plain calibration on whole boards spread over the recording
    I = D["whole"]; I = I[np.linspace(0, len(I) - 1, most).astype(int)]; O, Q = zip(*(apply(D["P"][i], F) for i in I))
    r = cv2.calibrateCamera([o.astype(np.float32) for o in O], [q.astype(np.float32) for q in Q], (W_, H_), D["K"].copy(), D["dist"].copy(), flags=cv2.CALIB_USE_INTRINSIC_GUESS | cv2.CALIB_FIX_K3); return r[1][0, 0], r[1][1, 1], r[0]
def job(a): D, kinds = a; return learn(D, kinds)
if __name__ == "__main__":
    DD = {n: read(n, f) for n, f in zip(NAMES, sys.argv[1:3])}; KIND = ("A", "B", "C", "ABC")
    with ProcessPoolExecutor(8) as ex: L = dict(zip([(n, k) for n in NAMES for k in KIND], ex.map(job, [(DD[n], k) for n in NAMES for k in KIND])))
    for n in NAMES:
        F = L[n, "A"]["A"]; m = np.linalg.norm(F, axis=2); print(f"{n} patterns: A middle {np.median(m[m > 0]):.2f}, largest {m.max():.2f} px | B heights of the tags mm, row by row\n{(1e3 * L[n, 'B']['B']).reshape(6, 6).round(1)}\n C px along the tag's sides {L[n, 'C']['C'].round(2).tolist()}")
    print("the two recordings' patterns, correlation: A", np.corrcoef(L["new1", "A"]["A"].ravel(), L["new2", "A"]["A"].ravel())[0, 1].round(2), "B", np.corrcoef(L["new1", "B"]["B"], L["new2", "B"]["B"])[0, 1].round(2), "C", np.corrcoef(L["new1", "C"]["C"].ravel(), L["new2", "C"]["C"].ravel())[0, 1].round(2))
    for n, o in (("new1", "new2"), ("new2", "new1")):
        D = DD[n]; I = list(D["truth"]); base = np.array([off(D, i, {})[:2] for i in I]); bad = base[:, 0] > 2
        print(f"\n{n}: {len(D['pieces'])} pieces, {len(I)} with a judge; badly wrong {bad.sum()}; middle difference {np.median(base[:, 0]):.2f} deg")
        nA = L[o, "A"]["nA"]; print(f"  corners of the pieces without a pattern A: {np.mean(np.concatenate([nA[cell(D['P'][i]['x'])] < LEAST for i in I])):.0%}")
        for tag, F in [(k, L[o, k]) for k in KIND] + [("A mirrored", mirrored(L[o, "A"])), ("B mirrored", mirrored(L[o, "B"]))]:
            v = np.array([off(D, i, F)[0] for i in I]); print(f"  {tag:10s}: come right {(bad & (v <= 2)).sum()} of {bad.sum()} ({(bad & (v <= 2)).sum() / bad.sum():.0%}); middle {np.median(v):.2f} ({np.median(v) / np.median(base[:, 0]) - 1:+.0%}); newly wrong {(~bad & (v > 2)).sum()}")
        C = linked(DD[o]); u = np.array([unsure(D, i, C) for i in I]); print(f"  D: within 3 times the linked uncertainty: badly wrong {np.mean(base[bad, 0] <= 3 * u[bad]):.0%}, others {np.mean(base[~bad, 0] <= 3 * u[~bad]):.0%}; middle uncertainty {np.median(u[bad]):.2f} / {np.median(u[~bad]):.2f} deg; a corner's error {np.sqrt(np.trace(C) / 8):.2f} px each way")
        g = np.array([off(D, i, {}, True)[:2] for i in I]); print(f"  E: from the gyro's attitude, within 1 deg with no larger corner error: {np.mean((g[bad, 0] <= 1) & (g[bad, 1] <= base[bad, 1] * 1.0001)):.0%} of the badly wrong")
    print()
    for n, o in (("new1", "new2"), ("new2", "new1")):
        for k in ("none",) + KIND: f = focal(DD[n], {} if k == "none" else L[o, k]); print(f"focal length, {n}, pattern {k}: fx {f[0]:.0f} fy {f[1]:.0f}, error {f[2]:.2f} px", flush=True)
