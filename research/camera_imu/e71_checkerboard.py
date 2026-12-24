"""How repeatable is a checkerboard calibration within its own recording? docs/evidence/rig_recordings_20261224.md, part C. Corners found once (camimu_tool dump of every picture), then parts solved as the program does (OpenCV, k3 fixed, views over 3 x the middle error left out).
usage: e71_checkerboard.py <dump of the checkerboard recording> <the program's run.json>"""
import sys
from concurrent.futures import ProcessPoolExecutor
from lab import *
import cv2
import e53_focal as e53
from e70_prefer import pictures
cv2.setNumThreads(1); SIZE = (1920, 1200); STOP = (cv2.TERM_CRITERIA_COUNT + cv2.TERM_CRITERIA_EPS, 100, 1e-9)
def points(P): return [p["X"].astype(np.float32) for p in P], [p["x"].astype(np.float32) for p in P]
def solve(P, flags=cv2.CALIB_FIX_K3):
    for again in (True, False):
        X, x = points(P); _, K, D, rv, tv, si, _, pv = cv2.calibrateCameraExtended(X, x, SIZE, None, None, flags=flags, criteria=STOP); pv = pv[:, 0]; keep = pv <= 3 * np.median(pv)
        if keep.all() or not again: break
        P = [p for p, k in zip(P, keep) if k]
    return dict(fx=K[0, 0], fy=K[1, 1], cx=K[0, 2], cy=K[1, 2], std=float(si[0, 0]), rms=float(np.sqrt(np.mean(pv ** 2))), n=len(P), D=D.ravel(), P=P)
def shape(P):  # the board's own shape unknown as well: every corner free (OpenCV's "releasing object"); views with the whole board only
    m = max(len(p["ids"]) for p in P); P = [p for p in P if len(p["ids"]) == m]; X, x = points(P); cols = int(np.argmax(np.diff(P[0]["X"][:, 0]) < 0) + 1) or m
    r = cv2.calibrateCameraRO(X, x, SIZE, cols - 1, None, None, flags=cv2.CALIB_FIX_K3 | cv2.CALIB_USE_LU, criteria=STOP); K, N = r[1], np.array(r[5]).reshape(-1, 3); Q = np.c_[N[:, :2], np.ones(len(N))]; z = N[:, 2] - Q @ np.linalg.lstsq(Q, N[:, 2], rcond=None)[0]
    d = np.linalg.norm(N[1:cols, :2] - N[:cols - 1, :2], axis=1); a = np.linalg.norm(N[cols - 1] - N[0]) / np.linalg.norm(P[0]["X"][cols - 1] - P[0]["X"][0]), np.linalg.norm(N[-cols] - N[0]) / np.linalg.norm(P[0]["X"][-cols] - P[0]["X"][0])
    return K[0, 0], K[1, 1], r[0], 1e3 * np.ptp(z), a, len(P)
def spread(P, n): return [P[i] for i in e53.spread(P, n)] if len(P) > n else P
def draw(a): return solve(a)["fx"]
line = lambda t, r: print(f"  {t:44s} fx {r['fx']:.1f} +- {r['std']:.1f} (its own), fy {r['fy']:.1f}, middle {r['cx']:.0f} {r['cy']:.0f}, error {r['rms']:.3f} px, {r['n']} views", flush=True)
if __name__ == "__main__":
    name, run = sys.argv[1], json.load(open(sys.argv[2])); s = run["selection"]; P, d = pictures(name); P = [dict(p, X=p["X"] - (p["X"].max(0) + p["X"].min(0)) / 2 + [e53.CEN, e53.CEN, 0], tv=p["tv"] + cv2.Rodrigues(p["rv"])[0] @ ((p["X"].max(0) + p["X"].min(0)) / 2 - [e53.CEN, e53.CEN, 0]).reshape(3, 1)) for p in P]; by = {p["f"]: p for p in P}; T0 = P[0]["t"]; end = P[-1]["t"] - T0
    move = e53.movement(P); still = [p for p, m in zip(P, move) if m <= 2]; z = np.array([e53.posture(p)[1] for p in still]); print(f"{name}: board found in {len(P)} of {len(d['frame_t'])} pictures; movement between neighbours in the middle {np.nanmedian(move):.1f} px; still (up to 2 px) {len(still)}; distance of the still ones {np.percentile(z, [5, 50, 95]).round(2)} m")
    own = [by[f] for f in s["calibration_frames"] + s["rejected_frames"] if f in by]; print(f"the program's own result: fx {run['result']['intrinsics']['fx']:.1f} +- {run['diagnostics']['std_devs']['fx']:.1f}"); r = solve(own); line("the same views here", r); full = r
    print("in parts by time, each against its own stated error"); parts = {}
    for tag, src in (("the program's views", own), ("36 still ones far apart in pose", still)):
        for m in (2, 3):
            R = [solve(spread([p for p in src if k * end / m <= p["t"] - T0 < (k + 1) * end / m + (k == m - 1)], 36)) for k in range(m)]
            for k, r in enumerate(R): line(f"{tag}, part {k + 1} of {m}", r)
            f, e = np.array([r["fx"] for r in R]), np.array([r["std"] for r in R]); worst = max(abs(f[i] - f[j]) / np.hypot(e[i], e[j]) for i in range(m) for j in range(i)); print(f"    -> apart by up to {np.ptp(f):.1f} px = {worst:.1f} times what their own errors allow together (2 asked): {'holds' if worst <= 2 else 'DOES NOT HOLD'}; spread reduced to the whole {np.std(f, ddof=1) / np.sqrt(m):.1f} px = {100 * np.std(f, ddof=1) / np.sqrt(m) / f.mean():.2f} %")
    print("what the choice of pictures does (not proof)"); [line(f"{n} still ones over the whole recording", solve(spread(still, n))) for n in (36, 70, 140)]
    far = np.median(z); line("the nearer half", solve(spread([p for p, q in zip(still, z) if q <= far], 36))); line("the farther half", solve(spread([p for p, q in zip(still, z) if q > far], 36)))
    rng = np.random.default_rng(0)
    with ProcessPoolExecutor(6) as ex: F = np.array(list(ex.map(draw, [[still[i] for i in rng.choice(len(still), 36, False)] for _ in range(100)])))
    print(f"  100 random draws of 36 still ones: fx {F.mean():.1f}, spread {F.std():.1f}, from {F.min():.0f} to {F.max():.0f}")
    print("what the model does"); S = spread(still, 70); line("70 still ones, k3 free", solve(S, 0)); q = shape(S); print(f"  70 still ones, every corner of the board free: fx {q[0]:.1f} fy {q[1]:.1f}, error {q[2]:.3f} px, {q[5]} views; the board {q[3]:.1f} mm from a plane; its sides by the file {100 * (q[4][0] - 1):+.2f} % and {100 * (q[4][1] - 1):+.2f} %")
    json.dump(sorted({p["f"] for p in full["P"]} | set(s["holdout_frames"])), open(f"{W}/build/research/out/{name}_used.json", "w"))
