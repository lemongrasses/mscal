"""What are the badly wrong poses of boards seen in part? Definitions and limits: docs/evidence/camera_imu_bad_poses.md. The gyro is the judge here, in an experiment only.
usage: e46_bad_poses.py <dump> <run.json of the program, last entry gyro attitude>"""
import sys
from concurrent.futures import ProcessPoolExecutor
from lab import *
import cv2
cv2.setNumThreads(1); name, run = sys.argv[1:3]; d = load(name); P = d["poses"]; T = np.array([p["t"] for p in P]); Rct = np.array([p["R_ct"] for p in P]); r = json.load(open(run))[-1]["result"]
Rci, bias, shift = np.array(r["T_cam_imu"]["rotation"]), np.array(r["gyro_bias_rad_s"]), r["timeshift_cam_imu_s"]
imu = np.array(d["imu"]); t, w = imu[:, 0], imu[:, 1:4] - bias; Q = [Rot.identity()]
for s in Rot.from_rotvec(.5 * (w[1:] + w[:-1]) * np.diff(t)[:, None]): Q.append(Q[-1] * s)
Q = np.array([q.as_quat() for q in Q])
def attitude(x): k = np.clip(np.searchsorted(t, x) - 1, 0, len(t) - 2); a, b = Rot.from_quat(Q[k]), Rot.from_quat(Q[k + 1]); return (a * Rot.from_rotvec((a.inv() * b).as_rotvec() * ((x - t[k]) / (t[k + 1] - t[k]))[:, None])).as_matrix()
Z = np.einsum("nij,jk->nik", attitude(T + shift), Rci.T)  # camera to the gyro's world
B = np.einsum("nij,njk->nik", Z, Rct)                     # board to the gyro's world: the same for all pictures, but for errors and slow drift
def turn(A, C): return np.degrees(np.arccos(np.clip((np.einsum("...ij,...ij->...", A, C) - 1) / 2, -1, 1)))
def off(k, R=None):  # difference to the poses within 0.5 s, the middle of them
    j = np.flatnonzero((abs(T - T[k]) <= .5) & (np.arange(len(T)) != k)); return float(np.median(turn(Z[k] @ (Rct[k] if R is None else R), B[j]))) if len(j) >= 4 else np.nan
c = d["camera"]; k_ = c["intrinsics"]; K = np.array([[k_["fx"], 0, k_["cx"]], [0, k_["fy"], k_["cy"]], [0, 0, 1.]]); D = np.array(c["distortion"]["coefficients"])
def rms(X, x, rv, tv): return float(np.sqrt((np.linalg.norm(cv2.projectPoints(X, rv, tv, K, D)[0][:, 0] - x, axis=1) ** 2).mean()))
def refine(X, x, rv, tv): _, rv, tv = cv2.solvePnP(X, x, K, D, rv.copy(), tv.copy(), True, cv2.SOLVEPNP_ITERATIVE); return rv, tv, rms(X, x, rv, tv)
def look(k):
    X, x, g = np.array(P[k]["X"], float), np.array(P[k]["px"], float), np.array(P[k]["ids"]) // 4; rv = cv2.Rodrigues(Rct[k])[0]; tv = (-Rct[k] @ np.array(P[k]["p_tc"])).reshape(3, 1); e0 = rms(X, x, rv, tv); twin, ratio, unsure = np.nan, np.nan, np.nan
    try:
        A = [refine(X, x, a, b) for a, b in zip(*cv2.solvePnPGeneric(X, x, K, D, flags=cv2.SOLVEPNP_IPPE)[1:3])]; far = [a for a in A if turn(cv2.Rodrigues(a[0])[0], Rct[k]) > .5]  # after refining, the other one, if it is still another
        if far: m = min(far, key=lambda a: a[2]); twin, ratio = off(k, cv2.Rodrigues(m[0])[0]), m[2] / e0
    except cv2.error: pass
    J = cv2.projectPoints(X, rv, tv, K, D)[1][:, :6]; unsure = float(np.degrees(np.sqrt(np.linalg.eigvalsh(np.linalg.inv(J.T @ J)[:3, :3])[-1]))); one = np.nan  # largest direction, corners 1 px
    if len(set(g)) > 2:
        L = [refine(X[g != q], x[g != q], rv, tv) for q in sorted(set(g))]; one = off(k, cv2.Rodrigues(min(L, key=lambda a: a[2])[0])[0])
    area = cv2.contourArea(cv2.convexHull(x.astype(np.float32))) / (c["width"] * c["height"]); z = (Rct[k] @ X.mean(0) + tv[:, 0])[2]; tilt = np.degrees(np.arccos(min(1, abs(Rct[k][2, 2])))); return len(set(g)), area, z, tilt, e0, twin, ratio, unsure, one
if __name__ == "__main__":
    e = np.array([off(k) for k in range(len(T))])
    with ProcessPoolExecutor(8) as ex: F = np.array(list(ex.map(look, range(len(T)), chunksize=50)))
    np.savez(os.path.join(B_ := os.path.join(W, "build", "steps", "growth"), f"{name}_poses.npz"), e=e, F=F, T=T); tags, area, z, tilt, e0, twin, ratio, unsure, one = F.T; ok = np.isfinite(e); bad = ok & (e > 2); good = ok & ~bad
    print(f"{name}: {len(e)} poses, {(~ok).sum()} without enough neighbours; badly wrong (over 2 deg): {bad.sum()} ({bad.sum() / ok.sum():.2%}); difference, middle {np.median(e[ok]):.3f}, 99 % below {np.percentile(e[ok], 99):.2f}, largest {e[ok].max():.1f} deg")
    def table(tag, v, edges):
        print(f"  {tag}: " + "; ".join(f"{a:g} to {b:g}: {(bad & m).sum()} of {(ok & m).sum()} ({(bad & m).sum() / max(1, (ok & m).sum()):.1%})" for a, b in zip(edges, edges[1:]) for m in [(v >= a) & (v < b)]))
    table("tags seen", tags, (1, 6, 12, 18, 24, 30, 36, 37)); table("board's share of the picture", area, (0, .02, .05, .1, .15, .2, 1)); table("distance, m", z, (0, 1.5, 2, 2.5, 3, 9)); table("tilt, deg", tilt, (0, 5, 10, 15, 20, 90))
    a = (twin < 1) & (ratio <= 1.5); b = one < 1; h = (e <= 3 * unsure) & ~a & ~b; n = max(1, bad.sum())
    print(f"  of the badly wrong: twin {(a & bad).sum()} ({(a & bad).sum() / n:.0%}), one bad tag {(b & bad).sum()} ({(b & bad).sum() / n:.0%}), little hold only {(h & bad).sum()} ({(h & bad).sum() / n:.0%}), none of them {(bad & ~a & ~b & ~h).sum()} ({(bad & ~a & ~b & ~h).sum() / n:.0%})")
    for q, m in (("badly wrong", bad), ("others", good)): print(f"  {q}: middle (90 % below) of: corner error {np.median(e0[m]):.2f} ({np.percentile(e0[m], 90):.2f}) px; own uncertainty at 1 px {np.median(unsure[m]):.2f} ({np.percentile(unsure[m], 90):.2f}) deg; has a second answer {np.isfinite(ratio[m]).mean():.0%}, its corner error over the first's {np.nanmedian(ratio[m]):.1f}, at most 1.5 times: {(ratio[m] <= 1.5).mean():.1%}; tags {np.median(tags[m]):.0f}")
