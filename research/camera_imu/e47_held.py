"""The number that decides in docs/evidence/camera_imu_towards_cad.md: the extrinsic of one recording is held on another and has to
predict the accelerometer there. Alone: the check whether that number can see the camera's place at all. Prints no place, no tape, no CAD.
usage: e47_held.py <dump a> <dump b>"""
import sys
from lab import *
import gyroatt as ga
G0, BLOCK, DRAWS = 9.79, 10.0, 200
def counted(q): m = np.array(q["imu"]); i = np.arange(len(m)); m[:, 0] = np.polyval(np.polyfit(i, m[:, 0], 1), i); return dict(q, imu=m.tolist())
def whole(q): return dict(q, poses=[p for p in q["poses"] if len(p["ids"]) == 144])
def held(D, R_ci, bias, shift):  # everything of the held recording that does not depend on the lever arm
    fit = ga.fit_attitude(D, R_ci, bias, shift, hold_R=True); assert np.allclose(fit["R_ci"], R_ci)
    p, C, _ = ga.place(D, fit); return ga.lever(D, fit, p, C, scale="both", raw=True)
def errors(h, t_ci, focal=0.0, size=0.0, sel=None):  # gravity's direction (its size is G0) and the accelerometer's bias are fitted, robustly
    s = slice(None) if sel is None else sel; A, y = h["A"][s], h["y"][s] - h["A"][s][:, :, :3] @ t_ci - h["A"][s][:, :, 9:] @ np.array([focal, size])
    x = np.linalg.lstsq(A[:, :, 3:9].reshape(-1, 6), y.reshape(-1), rcond=None)[0]; g, b = x[:3] / np.linalg.norm(x[:3]) * G0, np.zeros(3); w = np.ones(len(y))
    for _ in range(12):
        e = A[:, :, 3:6] @ g + A[:, :, 6:9] @ b - y; n = np.linalg.norm(e, axis=1); m = np.median(n); w = np.minimum(1, 1.5 * m / np.maximum(n, 1e-12)); w[n > 5 * m] = 0
        B = np.linalg.svd(g[None])[2][1:].T; J = np.concatenate([A[:, :, 3:6] @ B, A[:, :, 6:9]], 2)
        d = -np.linalg.solve(np.einsum("n,nki,nkj->ij", w, J, J), np.einsum("n,nki,nk->i", w, J, e)); g = g + B @ d[:2]; g *= G0 / np.linalg.norm(g); b = b + d[2:]
    return np.linalg.norm(A[:, :, 3:6] @ g + A[:, :, 6:9] @ b - y, axis=1)
def draws(h, seed=0):  # the same blocks for every variant
    k = ((h["ta"] - h["ta"][0]) // BLOCK).astype(int); u = np.unique(k); r = np.random.default_rng(seed); idx = [np.flatnonzero(k == j) for j in u]
    return len(u), [np.concatenate([idx[j] for j in r.integers(0, len(u), len(u))]) for _ in range(DRAWS)]
def score(h, t_ci, S, **kw): return np.median(errors(h, t_ci, **kw)), np.array([np.median(errors(h, t_ci, sel=s, **kw)) for s in S])
if __name__ == "__main__":
    a, b = sys.argv[1:3]; own, H = {}, {}
    for n in (a, b):
        d = load(n); w = solve(n, threads=4)["linear"]; r = ga.run(ga.Data(d), w); own[n] = r
        d = whole(counted(d) if n == "new1" else d); own[n]["held_data"] = ga.Data(d); own[n]["start"] = w
    for src, dst in ((a, b), (b, a)):
        E, T = own[src], own[dst]; h = held(T["held_data"], E["R_ci"], T["fit"]["bias"], T["shift_s"]); k, S = draws(h); m0, s0 = score(h, E["t_ci"], S)
        print(f"{src} held on {dst}: {len(h['y'])} stretches of 2 x 0.5 s in {k} blocks; turning in a stretch, middle {np.median(h['turn']):.1f}, 90 % below {np.percentile(h['turn'], 90):.1f} deg; number {1e3*m0:.2f} mm/s, 95 % range {1e3*np.percentile(s0,2.5):.2f} to {1e3*np.percentile(s0,97.5):.2f}")
        for ax in range(3):
            out = []
            for mm in (-40, -20, -10, 10, 20, 40):
                m, s = score(h, E["t_ci"] - E["R_ci"][:, ax] * mm / 1e3, S); q = np.percentile(s - s0, [2.5, 97.5]); out.append(f"{mm:+d}: {1e3*(m-m0):+.2f} ({1e3*q[0]:+.2f} to {1e3*q[1]:+.2f}){'*' if q[0] > 0 or q[1] < 0 else ' '}")
            print(f"  camera moved along IMU {'xyz'[ax]}, mm: change of the number, mm/s: " + "; ".join(out), flush=True)
