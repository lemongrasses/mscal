"""Tag corners as crossings of tag and small square, fitted in the stored pictures. docs/evidence/aprilgrid_corner_proposal.md.
usage: e54_crossings.py <folder with links_170211, links_165905>"""
from e53_focal import *
from scipy.special import erf
from scipy.optimize import least_squares
LEFT = float(os.environ["LEFT"]) if os.environ.get("LEFT") else None  # .25: the rule of aprilgrid_crossing_stated.md
def picture_names(x): r = f"{sys.argv[1]}/links_{x}/mav0/cam0/"; return [r + "data/" + l.split(",")[1].strip() for l in open(r + "data.csv") if l[0].isdigit()]
def fit(im, q, d1, d2, side, left=None):  # left: most that may be left of the picture after the fit, as a share of the half contrast
    a = int(np.clip(round(.12 * side), 4, 9)); u, v = np.round(q).astype(int)
    if min(u, v) < a or u + a >= im.shape[1] or v + a >= im.shape[0]: return None
    w = im[v - a:v + a + 1, u - a:u + a + 1].astype(float); Y, X = np.mgrid[-a:a + 1, -a:a + 1]; m = np.hypot(X, Y) <= a + .5; X, Y, w = X[m], Y[m], w[m]; lo, hi = np.percentile(w, [5, 95]); z = q - [u, v]
    def f(p):  # place, angles of the two edges, blur, middle and half contrast; tag and square (same sign on both) are black
        s1 = -(X - p[0]) * np.sin(p[2]) + (Y - p[1]) * np.cos(p[2]); s2 = -(X - p[0]) * np.sin(p[3]) + (Y - p[1]) * np.cos(p[3]); return p[5] - p[6] * sg * erf(s1 / p[4]) * erf(s2 / p[4]) - w
    a1, a2 = np.arctan2(d1[1], d1[0]), np.arctan2(d2[1], d2[0]); inn = d1 + d2  # d1, d2: into the tag along its two sides
    s1 = -inn[0] * np.sin(a1) + inn[1] * np.cos(a1); s2 = -inn[0] * np.sin(a2) + inn[1] * np.cos(a2); sg = np.sign(s1 * s2)
    r = least_squares(f, [z[0], z[1], a1, a2, 2.0, (lo + hi) / 2, (hi - lo) / 2], loss="soft_l1", f_scale=(hi - lo) / 10, max_nfev=60); p = r.x
    if not r.success or np.hypot(*(p[:2] - z)) > 3 or not .3 < p[4] < 8: return None
    if left is not None and (p[6] <= 0 or np.sqrt(np.mean(f(p) ** 2)) > left * p[6]): return None
    return np.array([u + p[0], v + p[1]]), p[4]
def one(a):
    p, name = a; im = cv2.imread(name, 0); x, ids = p["x"], p["ids"]; new, ok, out, blur = x.copy(), np.zeros(len(x), bool), [], []; at = {j: k for k, j in enumerate(ids)}
    for k, j in enumerate(ids):
        t, c = j // 4, j % 4; n = {0: (1, 3), 1: (0, 2), 2: (3, 1), 3: (2, 0)}[c]  # neighbour along the board's x, and y
        if any(4 * t + m not in at for m in n): continue
        d = [x[at[4 * t + m]] - x[k] for m in n]; side = np.mean([np.linalg.norm(q) for q in d]); d = [q / np.linalg.norm(q) for q in d]; r = fit(im, x[k], d[0], d[1], side, LEFT)
        if r is None: continue
        new[k], ok[k] = r[0], True; s = np.linalg.solve(np.stack(d, 1), new[k] - x[k]); out.append(-s); blur.append(r[1] / np.sqrt(2))
    q = dict(p, x=new[ok], X=p["X"][ok], ids=ids[ok]); return q, dict(p, x=x[ok], X=p["X"][ok], ids=ids[ok]), np.array(out).reshape(-1, 2), np.array(blur), len(ids)
def calibration(x, ex, S, c):  # T4: the program's corners and the crossings, each solved; S: pictures, c: camera to start from
    N = picture_names(x); R = list(ex.map(one, [(p, N[p["f"]]) for p in S])); O = np.concatenate([r[2] for r in R]); B = np.concatenate([r[3] for r in R]); new, old = [r[0] for r in R if len(r[0]["ids"]) >= 12], [r[1] for r in R if len(r[1]["ids"]) >= 12]
    print(f"{x}: the tags' sides {np.median([np.linalg.norm(p['x'][k + 1] - p['x'][k]) for p in S for k in range(len(p['ids']) - 1) if p['ids'][k] % 4 == 0 and p['ids'][k + 1] == p['ids'][k] + 1]):.0f} px in the middle")
    print(f"{x}: {len(O)} of {sum(r[4] for r in R)} corners fitted; the crossing lies outwards along the two sides by {np.median(O, 0).round(2)} px (middle half {np.percentile(O, 25):.2f} to {np.percentile(O, 75):.2f}); blur {np.median(B):.2f} px")
    for tag, Q in (("program's corners", old), ("crossings", new)):
        for kind in (0, 1, 2): r = solve(Q, c, kind); print(f"  {tag}, M{kind}: fx {r['c'][0]:.1f} fy {r['c'][1]:.1f}, inwards {r['s']:+.3f} px, edges {(1e3 * r['h']).round(2)} mm, error {r['rms']:.3f} px", flush=True)
if __name__ == "__main__":
    with ProcessPoolExecutor(8) as ex:
        for x in REC: _, c, S, *_ = read(x); calibration(x, ex, S, c)
