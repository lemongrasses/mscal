"""The rig's movement for each direction of the camera, gravity taken out (docs/evidence/camera_imu_push_number.md).
usage: e63_push.py sim   |   e63_push.py real <dump>..."""
import sys
import numpy as np
from scipy.spatial.transform import Rotation as Rot
import gyroatt as ga
WINDOW, SMOOTH = 10.0, .2; NAMES = ("sideways", "up/down", "forward")  # the camera's x, y, z
def number(t, w, a, bias, R_ci, view, Q=None):  # RMS along the camera's axes over the samples in view; Q: attitude from elsewhere (axes that stand still <- IMU)
    if Q is None: Q = ga.attitude(t, w, bias)[0]
    f = np.einsum("nij,nj->ni", Q, a); lin = np.empty_like(f); k = ((t - t[0]) // WINDOW).astype(int)
    if (k == k[-1]).sum() < .5 * WINDOW / np.median(np.diff(t)): k[k == k[-1]] -= 1
    for j in np.unique(k): lin[k == j] = f[k == j] - f[k == j].mean(0)
    n = max(1, int(round(SMOOTH / np.median(np.diff(t))))); body = np.einsum("nji,nj->ni", Q, lin); s = np.stack([np.convolve(body[:, i], np.ones(n) / n, "same") for i in range(3)], 1)
    return np.sqrt(((s @ np.asarray(R_ci).T)[view] ** 2).mean(0))
def today(a, view): n = np.linalg.norm(a[view], axis=1); return np.sqrt(((n - np.median(n)) ** 2).mean())
def inside(t, a, b): return .5 * (np.tanh((t - a) / .3) - np.tanh((t - b) / .3))
def recipe(t, seconds=68):  # the guide's turning, as in tests/unit/test_gyro_attitude.cpp
    c = b = r = 0
    for s in np.arange(0, seconds, 34): c, r, b = c + inside(t, s, s + 10), r + inside(t, s + 10, s + 17) + inside(t, s + 27, s + 34), b + inside(t, s + 17, s + 27)
    A, rate = np.radians(6.5), np.radians(35); ph, k = rate / A * (t + .1 * np.sin(.9 * t)), rate / np.radians(15) * t
    return A * np.cos(ph) * (c + b), A * np.sin(ph) * (c - b), np.radians(15) * r * np.sin(k), r
def sim():
    R_ci = Rot.from_rotvec([.02, -.01, .015]).as_matrix() @ np.array([[0, 1, 0], [0, 0, 1], [1, 0, 0.]]); t = np.arange(0, 68, .01); rng = np.random.default_rng(1); bias = np.array([.001, -.001, .001]); on = (t > 1) & (t < 67)
    def read(motion, tilt):  # motion(t) -> camera's attitude and the IMU's place, in the camera's axes at the start
        W = Rot.from_euler("x", tilt, degrees=True); g = W.apply([0, 9.79, 0]); h = 1e-3; (Ra, pa), (Rb, pb), (R, p) = (motion(t + e) for e in (-h, h, 0)); I = lambda q: q * Rot.from_matrix(R_ci)
        w = (I(Ra).inv() * I(Rb)).as_rotvec() / (2 * h) + bias + rng.normal(0, .002, (len(t), 3)); a = I(R).inv().apply((pa + pb - 2 * p) / h ** 2 - g) + [.02, -.01, .02] + rng.normal(0, .02, (len(t), 3))
        return number(t, w, a, bias, R_ci, on), today(a, on)
    still = lambda q: Rot.from_rotvec(np.zeros((len(q), 3)))
    def push(ax): return lambda q: (still(q), .2 * np.sin(np.pi * q)[:, None] * np.eye(3)[ax])
    def turning(d, pushed):
        def m(q):
            pan, nod, roll, r = recipe(q); R = Rot.from_euler("y", pan) * Rot.from_euler("x", nod) * Rot.from_euler("z", roll); p = R.apply([0, 0, -d])
            if pushed: p = p + np.c_[.02 * np.sin(.8 * q), .02 * np.sin(1.1 * q + 1), .2 * r * np.sin(2.3 * q) + .02 * np.sin(.7 * q)]
            return R, p
        return m
    L = [("standing still", lambda q: (still(q), np.zeros((len(q), 3))))] + [(f"push {NAMES[i]}", push(i)) for i in range(3)] + [(f"turning only, {100 * d:.0f} cm from the IMU", turning(d, False)) for d in (0, .1, .26)] + [("the recipe with its push forward, 26 cm", turning(.26, True))]
    for tilt in (0, 30):
        print(f"held {'level' if not tilt else 'tilted by 30 deg'}: m/s2, {', '.join(NAMES)} | today's number")
        for n, m in L: x, y = read(m, tilt); print(f"  {n:42s} {x[0]:.3f} {x[1]:.3f} {x[2]:.3f} | {y:.3f}")
def real(names):
    from lab import load, solve
    for n in names:
        d = load(n); m = np.array(d["imu"]); t = m[:, 0].copy(); s = solve(n, threads=4)["linear"]; even = np.percentile(np.diff(t), 5) < .005
        if even: i = np.arange(len(t)); t = np.polyval(np.polyfit(i, t, 1), i)
        tp = np.array([p["t"] for p in d["poses"]]) + s["shift_s"]; near = np.abs(tp[np.clip(np.searchsorted(tp, t), 1, len(tp) - 1)] - t); near = np.minimum(near, np.abs(tp[np.clip(np.searchsorted(tp, t), 1, len(tp) - 1) - 1] - t)); view = near <= d["frame_dt"] / 2
        w, a, R = m[:, 1:4], m[:, 4:7], np.array(s["R_ci"]); x = number(t, w, a, np.array(s["gyro_bias"]), R, view)
        # The control: the board's attitude, from whole boards only (small pieces are up to 10 deg off), carried from one to the next by the gyro.
        q = [p for p in d["poses"] if len(p["ids"]) == 144]; tq = np.array([p["t"] for p in q]) + s["shift_s"]; in_ = (tq > t[0]) & (tq < t[-1]); tq = tq[in_]; B = np.array([np.array(p["R_ct"]).T for p in q])[in_] @ R
        M = ga.attitude(t, w, np.array(s["gyro_bias"]))[0]; k = np.searchsorted(t, tq); j = np.clip(np.searchsorted(tq, t, "right") - 1, 0, len(tq) - 1); Q = B[j] @ M[k[j]].transpose(0, 2, 1) @ M
        y = number(t, w, a, None, R, view, Q); ok = np.abs(x - y) <= np.maximum(.05, .1 * np.maximum(x, y)); print(f"{n}: by the board {', '.join(f'{v:.3f}' for v in y)}; by the gyro {', '.join(f'{v:.3f}' for v in x)}; {'met' if ok.all() else 'MISSED'}")
        print(f"{n}: {view.sum()} of {len(t)} samples in view{', evenly counted' if even else ''}; {', '.join(f'{k} {v:.2f}' for k, v in zip(NAMES, x))} | today's {today(a, view):.2f} m/s2", flush=True)
if sys.argv[1] == "sim": sim()
else: real(sys.argv[2:])
