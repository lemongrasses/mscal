"""Which part of the gyro-attitude method helps; and what moves its result. usage: e5_ablation.py <recording>"""
import sys
from lab import *
import gyroatt as ga
n = sys.argv[1]; d = load(n); D = ga.Data(d); st = solve(n)["linear"]; mid = (D.t[0] + D.t[-1]) / 2
fit = ga.fit_attitude(D, st["R_ci"], st["gyro_bias"], st["shift_s"]); p, C, rms = ga.place(D, fit)
hs = [ga.fit_attitude(D, st["R_ci"], st["gyro_bias"], st["shift_s"], sel=s) for s in (D.t <= mid, D.t > mid)]; hp = [ga.place(D, h) for h in hs]
def show(tag, f, p, C, h, **k):
    x = ga.lever(D, f, p, C, **k); H = [ga.lever(D, a, b[0], b[1], **k) for a, b in h]; e = err(n, x); q = diff(*H); c = cam_in_imu(x)
    s = [ga.lever(D, f, p, C, scale=v, **k)["scale"] for v in ("camera", "imu")]
    print(f"{n:9s} {tag:34s} err {e[0]:.2f} deg {e[1]:5.1f} mm | halves {q[1]:6.1f} mm | cam in IMU {c[0]:+.1f} {c[1]:+.1f} {c[2]:+.1f} | scale {s[0]:.3f}/{s[1]:.3f} |g| {x['gravity']:.3f}", flush=True)
show("all of it", fit, p, C, hs and list(zip(hs, hp)))
show("place not weighed", fit, p, C, list(zip(hs, hp)), weight=None)
pnp = lambda f: (D.p[f["I"]], np.array([D.Rtc[i] @ D.C[i][3:, 3:] @ D.Rtc[i].T for i in f["I"]]))
show("gyro attitude, place from the picture", fit, *pnp(fit), [(h, pnp(h)) for h in hs])
for w in (.25, 1.0, 2.0): show(f"window {w} s", fit, p, C, list(zip(hs, hp)), window=w)
