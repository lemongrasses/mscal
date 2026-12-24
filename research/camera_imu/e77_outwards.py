"""The corners the program finds lie a little inside each tag. A board seen as one row of tags then looks lower than it is, which reads as a tilt. Poses solved again with the corners moved outwards by the same amount everywhere
(px, along the tag's sides as they lie in the picture); one number for the recording, taken from its whole boards only (no IMU). docs/evidence/rig_recordings_20261224.md. usage: e77_outwards.py <dump> <new dump> [px]"""
import sys
from lab import *
import cv2
SGN = np.array([[1., 1.], [-1, 1], [-1, -1], [1, -1]])
def cal(d): c = d["camera"]; k = c["intrinsics"]; return np.array([[k["fx"], 0, k["cx"]], [0, k["fy"], k["cy"]], [0, 0, 1.]]), np.array(c["distortion"]["coefficients"], float)
def inwards(X, ids, rv, tv, K, D):  # unit vectors towards the inside of the tag, per side, summed: the shift for 1 px
    x = cv2.projectPoints(X, rv, tv, K, D)[0][:, 0]; a = cv2.projectPoints(X + [5e-4, 0, 0], rv, tv, K, D)[0][:, 0] - x; b = cv2.projectPoints(X + [0, 5e-4, 0], rv, tv, K, D)[0][:, 0] - x
    return x, a / np.linalg.norm(a, axis=1)[:, None] * SGN[ids % 4, :1] + b / np.linalg.norm(b, axis=1)[:, None] * SGN[ids % 4, 1:]
def pose(X, x, ids, rv, tv, K, D, s):
    for _ in range(3): _, v = inwards(X, ids, rv, tv, K, D); _, rv, tv = cv2.solvePnP(X, x - s * v, K, D, rv.copy(), tv.copy(), True, cv2.SOLVEPNP_ITERATIVE)
    return rv, tv
def split(p): R = np.array(p["R_ct"]); return np.array(p["X"], float), np.array(p["px"], float), np.array(p["ids"]), cv2.Rodrigues(R)[0], (-R @ np.array(p["p_tc"])).reshape(3, 1)
def amount(d, most=150):  # from whole boards: the shift left over after the pose, all pictures together
    K, D = cal(d); full = max(len(p["ids"]) for p in d["poses"]); P = [p for p in d["poses"] if len(p["ids"]) == full]; P = P[:: max(1, len(P) // most)]; s = 0.
    for _ in range(4):
        n = m = 0.
        for p in P: X, x, i, rv, tv = split(p); rv, tv = pose(X, x, i, rv, tv, K, D, s); y, v = inwards(X, i, rv, tv, K, D); n += ((x - y) * v).sum(); m += (v * v).sum()
        s = n / m
    return float(s)
def moved(d, s):
    K, D = cal(d); out = []
    for p in d["poses"]:
        X, x, i, rv, tv = split(p); rv, tv = pose(X, x, i, rv, tv, K, D, s); _, v = inwards(X, i, rv, tv, K, D); R = cv2.Rodrigues(rv)[0]; out.append(dict(p, px=(x - s * v).tolist(), R_ct=R.tolist(), p_tc=(-R.T @ tv[:, 0]).tolist()))
    return dict(d, poses=out)
if __name__ == "__main__":
    cv2.setNumThreads(1); a, b = sys.argv[1:3]; d = load(a); s = float(sys.argv[3]) if len(sys.argv) > 3 else amount(d); save(moved(d, s), b); l = solve(b, threads=2)["linear"]; l0 = solve(a, threads=2)["linear"]
    for t, q in ((f"{a} as found", l0), (f"{b}, corners moved outwards by {s:.2f} px", l)): print(f"{t}: correlation {q['correlation']:.3f} gravity {q['gravity']:.3f} scale {q['scale']:.3f} turning {min(q['excitation']):.2f} shift {1e3 * q['shift_s']:+.2f} ms camera from the IMU {(10 * cam_in_imu(q)).round().astype(int).tolist()} mm")
