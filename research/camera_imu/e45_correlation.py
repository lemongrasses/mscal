"""Why is the correlation of camera and IMU low in a recording? What counts as what: docs/evidence/camera_imu_comparison.md. The correlation is that of the program's first step (research tool); explains, and does not make a recording count.
usage: e45_correlation.py <dump>"""
import sys
from lab import *
n = sys.argv[1]; d = load(n); T = np.array([p["t"] for p in d["poses"]]); whole = np.array([len(p["ids"]) == 144 for p in d["poses"]]); dt = d["frame_dt"]; F = np.array(d["frame_t"])
imu = np.array(d["imu"]); R = np.array([p["R_ct"] for p in d["poses"]]); G = np.vstack([np.zeros(3), np.cumsum(.5 * (imu[1:, 1:4] + imu[:-1, 1:4]) * np.diff(imu[:, 0])[:, None], 0)])
i = np.flatnonzero(np.diff(T) <= 1.6 * dt); h = T[i + 1] - T[i]; cam = Rot.from_matrix(R[i] @ R[i + 1].transpose(0, 2, 1)).magnitude() / h  # pairs of neighbouring pictures, turning speed
def gyro(shift): f = lambda t: np.stack([np.interp(t, imu[:, 0], G[:, a]) for a in range(3)], 1); return np.linalg.norm(f(T[i + 1] + shift) - f(T[i] + shift), axis=1) / h
S = np.arange(-60, 60.1, .5) / 1e3; W = np.array([gyro(s) for s in S])
def corr(a, b): return np.corrcoef(a, b)[0, 1]
def best(m): c = [corr(cam[m], w[m]) for w in W]; k = int(np.argmax(c)); return c[k], S[k] * 1e3
def line(tag, m): c, s = best(m); print(f"{tag:42s} {m.sum():5d} pairs: correlation {c:.3f} at {s:+.1f} ms", flush=True); return c, s
def subset(tag, keep):  # the pictures left out before pairs are made: by the tool, as the program does it
    f = save(dict(d, poses=[p for p, y in zip(d["poses"], keep) if y]), "tmp45_" + n)
    try: q = solve("tmp45_" + n, threads=8)["linear"]; print(f"{tag:42s} {keep.sum():5d} pictures (tool): correlation {q['correlation']:.3f} at {q['shift_s'] * 1e3:+.2f} ms, turning {min(q['excitation']):.3f}, scale {q['scale']:.3f}", flush=True)
    finally: os.unlink(f)
al = np.ones(len(T), bool); subset("all pictures", al); allp = np.ones(len(i), bool); c0, s0 = line("all pairs, this script", allp)
print(f"whole boards: {whole.mean():.2f} of the pictures"); subset("1. whole boards only", whole)
for s in (1, 2, 3): m = np.zeros(len(T), bool); m[np.random.default_rng(s).choice(len(T), whole.sum(), replace=False)] = True; subset(f"   random draw {s}", m)
k = np.minimum(((T[i] - F[0]) // 30).astype(int), int((F[-1] - F[0]) // 30) - 1); low = []; own = np.zeros(len(i)); shifts = []
for j in range(k.max() + 1): m = k == j; c, s = line(f"2. {30 * j} s on, whole {np.mean(whole[i][m]):.2f}, fast (cam > 1.5 rad/s) {np.mean(cam[m] > 1.5):.3f}", m); low.append(c < .9); shifts.append(s); own[m] = gyro(s / 1e3)[m]
print(f"   stretches below 0.9: {sum(low)}; shifts from {min(shifts):+.1f} to {max(shifts):+.1f} ms; every stretch at its own shift, together: {corr(cam, own):.3f}")
if 0 < sum(low) < len(low): line("   the stretches of at least 0.9, together", ~np.array(low)[k])
g = np.flatnonzero(np.diff(F) > 1.5 * dt); miss = [(round(F[a] - F[0], 1), int(round((F[a + 1] - F[a]) / dt)) - 1) for a in g]; print("missing pictures: at s, how many", miss); near = np.zeros(len(i), bool)
for a in g: near |= (T[i + 1] > F[a] - 1) & (T[i] < F[a + 1] + 1)
if near.sum() > 20: line("3. within 1 s of a missing picture", near); line("   the rest", ~near)
both = whole[i] & whole[i + 1]; r = abs(cam - gyro(s0 / 1e3)); print(f"difference in turning speed, rad/s: whole boards middle {np.median(r[both]):.4f}, 99 % below {np.percentile(r[both], 99):.3f}; others {np.median(r[~both]):.4f}, {np.percentile(r[~both], 99):.3f}")
