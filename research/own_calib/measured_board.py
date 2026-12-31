"""Research only (docs/evidence/aprilgrid_measured_rule.md): step 1's lens with the AprilGrid as measured with a ruler, four side lengths.
usage: measured_board.py <recording> [<run folder>]   the stored corners of a recording (all pictures), or the pictures a real run kept
       measured_board.py checker <P|A|L> <recording or run folder> <name>      the checkerboard (docs/evidence/checkerboard_measured_rule.md). A run folder with A: its held-out pictures too
       measured_board.py table <file>..."""
import json, os, sys; sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from again import *
BOARDS = {"file": (496, 496, 496, 496), "print": (495, 495, 495, 495), "measured": (496, 494, 496, 496), "measured, right 495.5": (496, 494, 496, 495.5), "1 mm": (496, 495, 496, 496), "1.5 mm": (496, 494.5, 496, 496), "2.5 mm": (496, 493.5, 496, 496), "3 mm": (496, 493, 496, 496), "upside down": (494, 496, 496, 496), "only narrower": (495, 495, 496, 496)}

CHECKER = {"file": 480, "479": 479, "478.75": 478.75, "478.7": 478.7, "478.5": 478.5, "measured 478": 478, "477.5": 477.5, "477.25": 477.25, "477": 477}

def quad(bottom, top, left, right):  # the four corners (mm): bottom left, bottom right, top left, top right; the slant, which four sides leave open, so that the middles of bottom and top lie above each other
    g = lambda v: np.array([np.hypot(-top / 2 + bottom / 2, v[0]) - left, np.hypot(top / 2 - bottom / 2, v[1]) - right]); v = np.array([left, right], float)
    for _ in range(20): v -= g(v)
    return np.array([[-bottom / 2, 0], [bottom / 2, 0], [-top / 2, v[0]], [top / 2, v[1]]])
def as_measured(X, sides, lo=None, hi=None):  # corners in between: straight lines, evenly spaced
    lo, hi = X[:, :2].min(0), X[:, :2].max(0); s, t = ((X[:, :2] - lo) / (hi - lo)).T; Q = quad(*sides) * 1e-3; Y = np.outer((1 - s) * (1 - t), Q[0]) + np.outer(s * (1 - t), Q[1]) + np.outer((1 - s) * t, Q[2]) + np.outer(s * t, Q[3]); return np.c_[Y, X[:, 2]]
def whole_board(X): assert np.allclose(np.ptp(X[:, :2], axis=0), .496, atol=2e-4), np.ptp(X, axis=0)

def with_held_out(d):  # a real run's pictures and those it held out
    import cv2; r = of_run(d); K = np.array([[r.cam[0], 0, r.cam[2]], [0, r.cam[1], r.cam[3]], [0, 0, 1]]); V = json.load(open(f"{d}/artifacts/holdout_views.json")); V = V if isinstance(V, list) else V["views"]
    for v in V:
        n = len(v["ids"]); ok, w, T = cv2.solvePnP(np.array(v["object_points"], float), np.array(v["image_points"], float), K, r.cam[4:9]); assert ok; R = Rot.from_rotvec(np.ravel(w)).as_matrix(); r.t = np.r_[r.t, v["timestamp_ns"] * 1e-9]; r.n = np.r_[r.n, n]; r.ids = np.r_[r.ids, v["ids"]]; r.px = np.r_[r.px, np.array(v["image_points"], float)]; r.X = np.r_[r.X, np.array(v["object_points"], float)]; r.R = np.r_[r.R, R[None]]; r.p = np.r_[r.p, (-R.T @ np.ravel(T))[None]]
    r.off = np.r_[0, np.cumsum(r.n)]; r = poses(part(r, np.argsort(r.t)), 4); assert r.rms.max() < 5, r.rms.max(); return r  # the run stores no pose for a held-out picture: found here, then solved with the rest
def lens_of(r, X, leave=False):
    q = copy.copy(r); d = X.mean(0) - r.X.mean(0); q.X = X; q.p = r.p + d; q.cam = r.cam.copy(); q = poses(q, 6); q, _, C, _, it = solve(q, F4, size=1e9, most=60)
    if leave: m = misfit(q); print(f"left out {(m > max(3 * np.median(m), .5)).sum()} of {len(m)}", file=sys.stderr); q, _, C, _, it = solve(part(q, np.where(m <= max(3 * np.median(m), .5))[0]), F4, size=1e9, most=60)
    e = rows(q, q.cam)[0]; return q.cam, np.sqrt(np.diag(C)), float(np.sqrt((e**2).mean())), it
if __name__ == "__main__" and sys.argv[1] == "table":
    R = [json.loads(l) for f in sys.argv[2:] for l in open(f)]
    for r in R: c = r["cam"]; print(f"{r['kind']} {r['name']:8s} {r['board']:22s} fx {c[0]:.1f} fy {c[1]:.1f} mean {(c[0] + c[1]) / 2:.1f} +- {r['f_block']:.1f}  1-fx/fy {100 * (1 - c[0] / c[1]):+.3f} %  middle {c[2]:.1f} {c[3]:.1f}  p1 {1e4 * c[6]:+.1f} p2 {1e4 * c[7]:+.1f} e-4  misfit {r['px']:.4f}")
elif __name__ == "__main__" and sys.argv[1] == "checker":
    kind, where, name = sys.argv[2:5]; run = os.path.isdir(where); r = (with_held_out(where) if kind == "A" else of_run(where)) if run else poses(Rec(where), 4); given = r.cam.copy(); r.cam = r.cam.copy(); r.cam[8] = 0; assert np.allclose(np.ptp(r.X[:, :2], axis=0), (.48, .42), atol=1e-6)
    for b, w in CHECKER.items(): cam, e, px, it = lens_of(r, as_measured(r.X, (w, w, 420, 420)), kind == "L"); print(json.dumps(dict(kind=kind, name=name, board=b, pictures=len(r.n), cam=cam.tolist(), f_block=float(np.hypot(e[0], e[1]) / np.sqrt(2)), px=px, rounds=it, program=given[:4].tolist() if run and kind == "P" else None)), flush=True)
elif __name__ == "__main__":
    name = sys.argv[1]; run = len(sys.argv) > 2; r = of_run(sys.argv[2]) if run else poses(Rec(name), 4); tags = not name.startswith(("cb", "2001")); given = r.cam.copy()
    if tags: whole_board(r.X)
    if not run: r.cam = r.cam.copy(); r.cam[8] = 0
    for b, sides in BOARDS.items():
        if not tags and b != "file": continue
        cam, e, px, it = lens_of(r, as_measured(r.X, sides) if tags else r.X); print(json.dumps(dict(kind="P" if run else "A", name=name, board=b, pictures=len(r.n), cam=cam.tolist(), f_block=float(np.hypot(e[0], e[1]) / np.sqrt(2)), px=px, rounds=it, program=given[:4].tolist() if run else None)), flush=True)
