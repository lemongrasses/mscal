"""Which pictures' attitude changes most between two corner sets of one recording. usage: e60_attitude_change.py <dump> <dump> """
import sys
from lab import *
import cv2
a, b = (load(n)["poses"] for n in sys.argv[1:3]); B = {round(p["t"], 4): p for p in b}; R = []
for p in a:
    q = B.get(round(p["t"], 4))
    if q is None: continue
    w = [np.linalg.svd(np.array(z["X"], float) - np.mean(z["X"], 0), compute_uv=False) for z in (p, q)]
    R.append((np.degrees(np.linalg.norm(cv2.Rodrigues(np.array(p["R_ct"]) @ np.array(q["R_ct"]).T)[0])), len(p["X"]), len(q["X"]), w[0][1] / w[0][0], w[1][1] / w[1][0], 1e3 * np.linalg.norm(np.array(p["p_tc"]) - np.array(q["p_tc"])), p["t"]))
R = np.array(R); ang, n, m, whole = R[:, 0], R[:, 1], R[:, 2], R[:, 1] == 144
print(sys.argv[1:3], len(R), "pictures in both; change of attitude, middle, 90 %, 99 %, largest (deg):", np.percentile(ang, [50, 90, 99, 100]).round(2))
for name, k in (("whole board", whole), ("16-35 tags", (n >= 64) & ~whole), ("8-15 tags", (n >= 32) & (n < 64)), ("under 8 tags", n < 32)):
    if k.any(): print(f"  {name}: {k.sum()} pictures, middle {np.median(ang[k]):.2f}, 99 % {np.percentile(ang[k], 99):.2f}, largest {ang[k].max():.2f} deg; over 1 deg {int((ang[k] > 1).sum())}, over 5 deg {int((ang[k] > 5).sum())}; place, middle {np.median(R[k, 5]):.1f} mm")
print("  the largest: t, deg, corners before / now, width/length before / now, place mm"); [print(f"    {r[6]:.2f}  {r[0]:.1f}  {r[1]:.0f} / {r[2]:.0f}  {r[3]:.2f} / {r[4]:.2f}  {r[5]:.0f}") for r in R[np.argsort(-ang)[:8]]]
