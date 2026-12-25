"""Which movement keeps the whole board in the picture and still turns enough? Calculated from the geometry alone: no pictures, no noise, no calibration solved. docs/evidence/rig_recordings_20261224.md.
Camera of the rig, board of 0.50 m. The hand is unsteady by 0.8 deg (0.25 s) and 2 cm (1 s), as in e22_recipe.py. usage: e85_movements.py"""
from lab import *
import cv2
from scipy.ndimage import gaussian_filter1d as gf
c = load("r1_24")["camera"]; k = c["intrinsics"]; K = np.array([[k["fx"], 0, k["cx"]], [0, k["fy"], k["cy"]], [0, 0, 1.]]); D = np.array(c["distortion"]["coefficients"], float); W_, H_ = c["width"], c["height"]
RCI = np.array([[.0106, .9998, -.0184], [.0117, .0183, .9998], [.9999, -.0108, -.0115]]); B = .2475 * np.array([[-1, -1, 0], [1, -1, 0], [1, 1, 0], [-1, 1, 0.]]); dt = .01; T = 120
def sm(g, n, tau): x = gf(g.standard_normal(n), tau / dt, mode="wrap"); return x / x.std()
def run(z, circle=0, period=1.2, share=.6, roll=15, rollp=2.7, push=.10, pushp=2., around=(0, 0), aroundp=(4., 4.), hand=.8, seed=0):
    """circle: deg of the view about the board's middle; around: metres left-right and up-down that the camera goes around the board, still aimed at its middle"""
    g = np.random.default_rng(seed); n = int(T / dt); t = np.arange(n) * dt; cyc = 7 / (1 - share) if share < 1 else 1e9; e = gf((t % cyc < share * cyc).astype(float), .3 / dt); h = np.radians(hand)
    a = np.radians(circle); ax = a * np.cos(2 * np.pi * t / period) * e + h * sm(g, n, .25); ay = a * np.sin(2 * np.pi * t / period) * e + h * sm(g, n, .25); r = np.radians(roll) * np.sin(2 * np.pi * t / rollp) * (1 - e) + h * sm(g, n, .25)
    x = around[0] * np.sin(2 * np.pi * t / aroundp[0]); y = around[1] * np.cos(2 * np.pi * t / aroundp[1]); d = z + push * np.sin(2 * np.pi * t / pushp) * (1 - e); p = np.stack([x, y, -np.sqrt(np.maximum(d ** 2 - x ** 2 - y ** 2, .01))], 1) + .02 * np.stack([sm(g, n, 1.) for _ in range(3)], 1)
    f = np.stack([x, y, -np.sqrt(np.maximum(d ** 2 - x ** 2 - y ** 2, .01))], 1); yaw = np.arctan2(-f[:, 0], -f[:, 2]) + ax; pit = np.arctan2(f[:, 1], np.hypot(f[:, 0], f[:, 2])) + ay; R = Rot.from_euler("YXZ", np.stack([yaw, pit, r], 1)); M = R.as_matrix()
    w = (R[:-2].inv() * R[2:]).as_rotvec() / (2 * dt) @ RCI; turn = w.std(0); v = np.linalg.norm(np.gradient(p, dt, axis=0), axis=1); acc = np.linalg.norm(np.gradient(np.gradient(gf(p, .05 / dt, axis=0), dt, axis=0), dt, axis=0), axis=1); q = np.arange(0, n, 5); ok = 0
    for i in q: Y = (B - p[i]) @ M[i]; u = cv2.projectPoints(Y, np.zeros(3), np.zeros(3), K, D)[0][:, 0]; ok += (u.min(0) > 10).all() and u[:, 0].max() < W_ - 10 and u[:, 1].max() < H_ - 10
    zc = np.einsum("ij,ij->i", -p, M[:, :, 2]); return ok / len(q), turn.min(), np.degrees(np.percentile(np.linalg.norm(w, axis=1), 90)), np.median(v), np.percentile(acc, 90), zc.std()
def row(n, **o): q = np.mean([run(seed=s, **o) for s in range(3)], 0); print(f"{n:78s} whole {q[0]:4.0%} | weakest turning {q[1]:.2f} rad/s, fast {q[2]:.0f} deg/s | camera {q[3]:.2f} m/s, {q[4]:.1f} m/s2 | distance changes by {100 * q[5]:.0f} cm (RMS)", flush=True)
print("The guide: circle of 6.5 deg on the spot, then roll with a push"); [row(f"  at {z} m", z=z, circle=6.5) for z in (1.83, 2.07, 2.3, 2.5, 2.8)]
print("The same with a smaller circle"); [row(f"  {a} deg, once round in {pr} s, at {z} m", z=z, circle=a, period=pr) for a, pr, z in ((5, 1.2, 1.83), (5, 1., 2.07), (5, 1.2, 2.3), (5, 1., 2.3), (5, 1., 2.5))]
print("Only around the board, aimed at its middle, roll with a push in between"); [row(f"  {100 * r:.0f} cm to each side and up and down, once round in {pr} s, at {z} m", z=z, around=(r, r), aroundp=(pr, pr)) for r, pr, z in ((.3, 2.5, 2.5), (.3, 5, 2.5), (.5, 4, 2.5), (.5, 5, 2.), (1., 8, 2.5))]
print("Walking left and right around it, nothing else but the roll"); [row(f"  {100 * r:.0f} cm to each side, there and back in {pr} s, at 2.5 m", z=2.5, around=(r, 0), aroundp=(pr, 4)) for r, pr in ((1., 12), (.5, 6))]
print("The guide's circle while slowly walking around"); [row(f"  {100 * r:.0f} cm to each side, there and back in {pr} s, at 2.5 m", z=2.5, circle=6.5, around=(r, 0), aroundp=(pr, 4)) for r, pr in ((.5, 20), (1., 30))]
print("A slower hand, circle and roll alike (weakest turning from 2.5 m)")
for hand in (.8, 1.6): [row(f"  {a} deg, once round in {pr} s, hand unsteady by {hand} deg, at {z} m", z=z, circle=a, period=pr, rollp=2.7 * pr / (1. if a == 5 else 1.2), hand=hand) for a in (5, 5.5, 6.5) for pr in (1., 1.2, 1.5, 1.8) for z in (2.3, 2.5)]
