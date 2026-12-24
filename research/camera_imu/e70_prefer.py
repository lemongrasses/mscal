"""Which focal length do the pictures themselves want? Every picture's pose is free, the camera's other values are held. docs/evidence/rig_recordings_20261224.md, part B.
usage: e70_prefer.py <dump> <every nth picture> <calibration .json>...   [LEAVE=<file with picture numbers not to use>]
For each calibration: the error as it is, then the focal length wanted with its middle and distortion held (spread: 10 s blocks drawn again), and for tag corners once more with their inward shift unknown (KI-22)."""
import sys
from concurrent.futures import ProcessPoolExecutor
from lab import *
import cv2
import e53_focal as e53
cv2.setNumThreads(1); HUBER = 1.5
def calib(path): v = json.load(open(path)); v = v.get("values", v); k = v["intrinsics"]; return np.r_[k["fx"], k["fy"], k["cx"], k["cy"], v["distortion"]["coefficients"]]
def pictures(name, every=1, leave=()):
    d = load(name); ft = np.array(d["frame_t"]); P = []
    for p in d["poses"]:
        f = int(np.argmin(abs(ft - p["t"])))
        if f in leave: continue
        R = np.array(p["R_ct"]); P.append(dict(X=np.array(p["X"], float), x=np.array(p["px"], float), ids=np.array(p["ids"]), rv=cv2.Rodrigues(R)[0], tv=(-R @ np.array(p["p_tc"])).reshape(3, 1), f=f, t=p["t"]))
    return P[::every], d
def part(a):  # one picture: what it adds to the equations of the unknowns after its own pose is taken out
    p, rv, tv, c, s, n = a
    for _ in range(4 if n == 0 else 2):  # its pose, with the camera held
        y, J, *_ = e53.model(c, rv, tv, p["X"], p["ids"], s, np.zeros(2)); e = (y - p["x"]); w = np.sqrt(np.minimum(1, HUBER / np.maximum(np.linalg.norm(e, axis=1), 1e-9))).repeat(2); d = np.linalg.lstsq(J[:, :6] * w[:, None], -e.reshape(-1) * w, rcond=None)[0]; rv, tv = rv + d[:3, None], tv + d[3:, None]
    y, J, ins, _ = e53.model(c, rv, tv, p["X"], p["ids"], s, np.zeros(2)); e = y - p["x"]; r = np.linalg.norm(e, axis=1); w = np.sqrt(np.minimum(1, HUBER / np.maximum(r, 1e-9))).repeat(2)
    G = np.c_[J[:, 6] * c[0] + J[:, 7] * c[1], ins.reshape(-1)] * w[:, None]; Jp = J[:, :6] * w[:, None]; q = e.reshape(-1) * w; A = np.linalg.inv(Jp.T @ Jp); B = G.T @ Jp
    return rv, tv, G.T @ G - B @ A @ B.T, G.T @ q - B @ A @ (Jp.T @ q), np.where(r < HUBER, r ** 2, 2 * HUBER * r - HUBER ** 2).sum(), (r ** 2).sum(), len(r)
def wanted(P, c0, ex, shift):  # Gauss-Newton on the focal length (and the inward shift)
    u = [0] if not shift else [0, 1]; c, s = c0.copy(), 0.; pose = [(p["rv"], p["tv"]) for p in P]; first = None
    for n in range(7):
        R = list(ex.map(part, [(p, *q, c, s, n) for p, q in zip(P, pose)], chunksize=32)); pose = [r[:2] for r in R]; H, g = np.array([r[2] for r in R])[:, u][:, :, u], np.array([r[3] for r in R])[:, u]
        if first is None: first = np.sqrt(sum(r[5] for r in R) / sum(r[6] for r in R))
        d = -np.linalg.solve(H.sum(0), g.sum(0)); c[:2] *= np.exp(np.clip(d[0], -.02, .02)); s += d[1] if shift else 0
        if abs(d[0]) < 1e-6: break
    k = np.unique([int((p["t"] - P[0]["t"]) // 10) for p in P], return_inverse=True)[1]; Hb, gb = np.zeros((k.max() + 1, len(u), len(u))), np.zeros((k.max() + 1, len(u))); np.add.at(Hb, k, H); np.add.at(gb, k, g)
    rng = np.random.default_rng(0); B = []
    for _ in range(500): j = rng.integers(len(Hb), size=len(Hb)); B.append(-np.linalg.solve(Hb[j].sum(0), gb[j].sum(0))[0])
    h = len(Hb) // 2; H2 = [c[0] * (1 - np.linalg.solve(Hb[q].sum(0), gb[q].sum(0))[0]) for q in (slice(0, h), slice(h, None))]
    return dict(fx=float(c[0]), std=float(c[0] * np.std(B)), halves=[float(x) for x in H2], shift=float(s), as_is=float(first), then=float(np.sqrt(sum(r[5] for r in R) / sum(r[6] for r in R))))
if __name__ == "__main__":
    name, every, C = sys.argv[1], int(sys.argv[2]), sys.argv[3:]; leave = set(json.load(open(os.environ["LEAVE"]))) if os.environ.get("LEAVE") else (); P, d = pictures(name, every, leave); tags = P[0]["ids"].max() > 100 or any(len(p["ids"]) > 72 for p in P)
    tilt = np.degrees([np.arccos(min(1, abs(cv2.Rodrigues(p["rv"])[0][2, 2]))) for p in P]); print(f"{name}: {len(P)} pictures, corners {np.median([len(p['ids']) for p in P]):.0f} in the middle, tilt of the board {np.percentile(tilt, [5, 50, 95]).round(0)} deg (5/50/95 %)")
    with ProcessPoolExecutor(6) as ex:
        for path in C:
            c = calib(path)
            for shift in ((False, True) if tags else (False,)): r = wanted(P, c, ex, shift); print(f"  {os.path.basename(path)[:-5]:12s} fx {c[0]:.1f}: error as it is {r['as_is']:.3f} px | wants fx {r['fx']:.1f} +- {r['std']:.1f} (halves {r['halves'][0]:.0f}, {r['halves'][1]:.0f}), error {r['then']:.3f}" + (f", corners inwards {r['shift']:.2f} px" if shift else ""), flush=True)
