"""Simulation: how well do holds on six sides give the accelerometer's scale on the axis along the view (x)?
Unknown: 3 scales, 3 biases. Every hold gives one equation: |(a - b) / s| = g. Noise 0.0035 m/s2 per sample at 100 Hz (rig, at rest)."""
import numpy as np
from scipy.optimize import least_squares
r = np.random.default_rng(1); g = 9.788
def one(axes, secs, lean, drift, skew, gerr=0.0, known=None):
    s = 1 + r.normal(0, .01, 3); b = r.normal(0, .03, 3); K = np.diag(s) + np.triu(r.normal(0, np.radians(skew), (3, 3)), 1); A = []
    for ax, sg in axes:
        u = np.zeros(3); u[ax] = sg; o = r.normal(size=3); o[ax] = 0; o /= np.linalg.norm(o); q = np.radians(r.uniform(0, lean)); u = u * np.cos(q) + o * np.sin(q)
        A.append(K @ (u * g) + b + r.normal(0, drift, 3) + r.normal(0, .0035 / np.sqrt(100 * secs), 3))
    A = np.array(A); G = g * (1 + gerr); n = {a for a, _ in axes}
    if len(n) == 3: x = least_squares(lambda x: np.linalg.norm((A - x[3:]) / x[:3], axis=1) - G, np.r_[1, 1, 1, 0, 0, 0]).x; return (x[0] - s[0]) * 100
    return ((A[0, 0] - A[1, 0]) / 2 / G - s[0]) * 100   # only up and down along the view
six = [(a, k) for a in range(3) for k in (1, -1)]; two = [(0, 1), (0, -1)]
print("error of the x scale, %: typical (1 sigma) / 95 of 100 below. focal test needs about 0.3")
for tag, ax in (("six sides", six), ("six, first repeated", six + six[:1]), ("only view up + down", two)):
    for lean in (3, 10, 20):
        for drift, skew in ((.002, .1), (.01, .5)):
            e = np.array([one(ax, 10, lean, drift, skew) for _ in range(400)]); print(f"{tag:20s} leaning up to {lean:2d} deg, drift {drift*1000:.0f} mm/s2, axes off {skew} deg: {e.std():.3f} / {np.percentile(abs(e), 95):.3f}")
for secs in (1, 3, 10, 30): e = np.array([one(six, secs, 10, .002, .1) for _ in range(400)]); print(f"six, 10 deg, hold {secs} s: {e.std():.3f}")
e = np.array([one(six, 10, 10, .002, .1, gerr=.0005) for _ in range(400)]); print(f"local g wrong by 0.05 %: mean {e.mean():+.3f}")
