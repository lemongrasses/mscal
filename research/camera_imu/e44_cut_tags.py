"""Corner error of whole boards and of boards seen in part, with and without the tags nearer than 4 px to the picture's edge. What counts as what: docs/evidence/camera_imu_comparison.md, e. usage: e44_cut_tags.py <dump>"""
import sys
from lab import *
import cv2
cv2.setNumThreads(1); d = load(sys.argv[1]); c = d["camera"]; k = c["intrinsics"]; K = np.array([[k["fx"], 0, k["cx"]], [0, k["fy"], k["cy"]], [0, 0, 1.]]); D = np.array(c["distortion"]["coefficients"]); W, H = c["width"], c["height"]
def error(X, x, R, p):
    _, r, t = cv2.solvePnP(X, x, K, D, cv2.Rodrigues(R)[0], (-R @ p).reshape(3, 1), True, cv2.SOLVEPNP_ITERATIVE); return np.linalg.norm(cv2.projectPoints(X, r, t, K, D)[0][:, 0] - x, axis=1)
E = {"whole": [], "part, all tags": [], "part, cut tags out": [], "part without a cut tag": [], "part with a cut tag, all tags": [], "part with a cut tag, cut tags out": []}; tags = cut = hit = lost = 0
for p in d["poses"]:
    X, x, g = np.array(p["X"], float), np.array(p["px"], float), np.array(p["ids"]) // 4; R, q = np.array(p["R_ct"]), np.array(p["p_tc"])
    near = np.unique(g[(x[:, 0] < 4) | (x[:, 1] < 4) | (x[:, 0] > W - 5) | (x[:, 1] > H - 5)]); m = ~np.isin(g, near); tags += len(np.unique(g)); cut += len(near); hit += len(near) > 0; e = error(X, x, R, q)
    if len(X) == 144: E["whole"].append(e); continue
    E["part, all tags"].append(e); f = e if m.all() else error(X[m], x[m], R, q) if m.sum() >= 12 else None
    if f is None: lost += 1; continue
    E["part, cut tags out"].append(f)
    if m.all(): E["part without a cut tag"].append(e)
    else: E["part with a cut tag, all tags"].append(e); E["part with a cut tag, cut tags out"].append(f)
print(f"{len(d['poses'])} pictures, {tags} tags; within 4 px: {cut} tags in {hit} pictures; pictures left with under 12 corners: {lost}")
for n, v in E.items(): print(f"{n:36s} {len(v):5d} pictures: corner error of the picture, rms, middle {np.median([np.sqrt((e ** 2).mean()) for e in v]):.3f} px, 90 % below {np.percentile([np.sqrt((e ** 2).mean()) for e in v], 90):.3f}; over all corners {np.sqrt(np.mean(np.concatenate(v) ** 2)):.3f}")
