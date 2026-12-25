"""Research only: shared by the scripts of this folder (docs/adr/0012). Reads the compact copies of stored corners in the folder $OWN_CALIB/dump.
The copies were made by a corner search from before KI-18, whose AprilGrid corners lie half a pixel too far right and down; that is taken off here (seen on 116 pictures of two recordings)."""
import json, os
import numpy as np, cv2

TOP = os.environ["OWN_CALIB"]
SX, SY = np.array([1., -1, -1, 1]), np.array([1., 1, -1, -1])  # from a tag's corner 0..3 into the tag, along the board's x and y

class Rec:
    def __init__(s, name, half=True):  # half: the half pixel of KI-18 taken off (not for checkerboards, nor for corners from another search)
        z = np.load(f"{TOP}/dump/{name}.npz"); s.name = name
        s.t, s.R, s.p, s.off, s.ids, s.px, s.X, s.imu, s.frame_t, s.dt = (z[k] for k in ("t", "R_ct", "p_tc", "off", "ids", "px", "X", "imu", "frame_t", "frame_dt"))
        s.half = half and (bool(z["half"]) if "half" in z.files else not (name.startswith("cb") or name.endswith("x_24"))); s.px = s.px - .5 * s.half
        c = json.loads(str(z["camera"])); k = c["intrinsics"]; s.fish = c["model"] == "pinhole-equi"; s.wh = c["width"], c["height"]
        s.cam = np.r_[k["fx"], k["fy"], k["cx"], k["cy"], np.zeros(5)]; d = c["distortion"]["coefficients"]; s.cam[4:4 + len(d)] = d; s.diag = json.loads(str(z["diagnostics"]))
        s.n = np.diff(s.off); s.tags = bool((s.n % 4 == 0).all())
    def at(s, i): a, b = s.off[i], s.off[i + 1]; return s.ids[a:b], s.X[a:b], s.px[a:b]

def project(cam, Y, fish=False):  # points in the camera's frame -> px
    a, b = Y[..., 0] / Y[..., 2], Y[..., 1] / Y[..., 2]; q = a * a + b * b
    if fish:
        r = np.sqrt(q) + 1e-300; th = np.arctan(r); k = cam[4:8]; td = th * (1 + k[0] * th**2 + k[1] * th**4 + k[2] * th**6 + k[3] * th**8) / r
        return np.stack([cam[0] * a * td + cam[2], cam[1] * b * td + cam[3]], -1)
    k1, k2, p1, p2, k3 = cam[4:9]; d = 1 + q * (k1 + q * (k2 + q * k3))
    return np.stack([cam[0] * (a * d + 2 * p1 * a * b + p2 * (q + 2 * a * a)) + cam[2], cam[1] * (b * d + p1 * (q + 2 * b * b) + 2 * p2 * a * b) + cam[3]], -1)

def project_d(cam, Y, fish=False):  # the same, and its derivative by the point in the camera's frame (n x 2 x 3)
    z = 1 / Y[:, 2]; a, b = Y[:, 0] * z, Y[:, 1] * z; q = a * a + b * b
    if fish:
        r = np.sqrt(q) + 1e-12; th = np.arctan(r); k = cam[4:8]; t2 = th * th; s = th * (1 + t2 * (k[0] + t2 * (k[1] + t2 * (k[2] + t2 * k[3])))) / r; g = ((1 + t2 * (3 * k[0] + t2 * (5 * k[1] + t2 * (7 * k[2] + t2 * 9 * k[3])))) / (1 + q) - s) / q.clip(1e-20)
        x, y, xa, xb, ya, yb = a * s, b * s, s + a * a * g, a * b * g, a * b * g, s + b * b * g
    else:
        k1, k2, p1, p2, k3 = cam[4:9]; d = 1 + q * (k1 + q * (k2 + q * k3)); g = 2 * (k1 + q * (2 * k2 + q * 3 * k3)); m = a * b * g + 2 * (p1 * a + p2 * b)
        x, y, xa, xb, ya, yb = a * d + 2 * p1 * a * b + p2 * (q + 2 * a * a), b * d + p1 * (q + 2 * b * b) + 2 * p2 * a * b, d + a * a * g + 2 * p1 * b + 6 * p2 * a, m, m, d + b * b * g + 6 * p1 * b + 2 * p2 * a
    J = np.empty((len(Y), 2, 3)); fx, fy = cam[0], cam[1]; J[:, 0, 0] = fx * xa * z; J[:, 0, 1] = fx * xb * z; J[:, 0, 2] = -fx * (xa * a + xb * b) * z; J[:, 1, 0] = fy * ya * z; J[:, 1, 1] = fy * yb * z; J[:, 1, 2] = -fy * (ya * a + yb * b) * z
    return np.stack([fx * x + cam[2], fy * y + cam[3]], -1), J

def groups(off):  # pictures with the same number of corners together: (pictures, their corners as a table)
    n = np.diff(off); return [(k, off[k][:, None] + np.arange(m)) for m in np.unique(n) for k in [np.where(n == m)[0]]]

def predict(r, i, X=None, cam=None):
    ids, X0, px = r.at(i); X = X0 if X is None else X
    return project(r.cam if cam is None else cam, (X - r.p[i]) @ r.R[i].T, r.fish)

def sides(r, i, e=1e-3):  # directions of the board's x and y in the picture at every corner (unit), and px per metre along them
    ids, X, px = r.at(i); u = predict(r, i); a = predict(r, i, X + [e, 0, 0]) - u; b = predict(r, i, X + [0, e, 0]) - u
    na, nb = np.linalg.norm(a, axis=1), np.linalg.norm(b, axis=1); return u, a / na[:, None], b / nb[:, None], na / e, nb / e

def inward(r, i):  # per tag: how far its corners lie inside, px along its sides, whatever the tag's place; and the tag's side, px, and the roll of the board in the picture, deg
    ids, X, px = r.at(i); u, a, b, na, nb = sides(r, i); e = (px - u).reshape(-1, 4, 2); e = e - e.mean(1, keepdims=True); a, b = a.reshape(-1, 4, 2), b.reshape(-1, 4, 2)
    d = a * SX[ids.reshape(-1, 4) % 4][..., None] + b * SY[ids.reshape(-1, 4) % 4][..., None]; d = d - d.mean(1, keepdims=True)
    size = np.linalg.norm(X.reshape(-1, 4, 3)[:, 1] - X.reshape(-1, 4, 3)[:, 0], axis=1); m = a.mean((0, 1))
    return (e * d).sum((1, 2)) / (d * d).sum((1, 2)), size * na.reshape(-1, 4).mean(1), np.degrees(np.arctan2(m[1], m[0]))
