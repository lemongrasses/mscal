"""Research only (docs/evidence/solve_again_rule.md): does solving step 1 again in other ways show a wrong focal length?
(a) with k3; (b) with the pictures the program leaves out (RMS over 3 times the median and over 0.5 px), dropped before the rule; (c) with the board's shape free (the eleven numbers of lens.py). Each says: moved by more than 0.4 %, or not.
usage: again.py sim <kind> <recording> <first seed> <seeds>    simulated corners on the recording's real poses, the answer is known
       again.py run <run folder> [<run folder with k3>]        the pictures the program kept in a real run: (c), and (a) from the second run"""
import json, sys, os; sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from lens import *
F4 = ("fx", "fy", "cx", "cy", "k1", "k2", "p1", "p2"); F5 = F4 + ("k3",); FE = ("fx", "fy", "cx", "cy", "k1", "k2", "k3", "k4"); LIMIT = .004
K3LENS = {"k3lens": 1., "k3half": .5}; BENT = {"bent1": 1., "bent2": 2.}; KINDS = ("plain", "bad", *K3LENS, *BENT, "any")
LENS3 = np.array([-.3077, .1202, 0, 0, -.0239])                       # EuRoC's right camera with k3, k1 k2 p1 p2 k3
SHAPE_SEEN = np.array([0, .1, 0, 0, .1, 0, -1., 1.1, .6, -.35, -.1])  # mm, about what the rig's checkerboard shows (docs/known-issues.md, KI-63)

def misfit(q): e = rows(q, q.cam)[0]; return np.sqrt(np.add.reduceat((e**2).sum(1), q.off[:-1]) / q.n)  # the program's RMS of a picture: over corners, not coordinates
def step1(r, free, leave_out=True):  # as the program: all pictures, then once more without those that fit badly
    q = solve(r, free, size=1e9, most=60)[0]; m = misfit(q); k = np.where(m <= max(3 * np.median(m), .5))[0]
    if leave_out and len(k) < len(m): q = solve(part(q, k), free, size=1e9, most=60)[0]
    return q.cam[:2].mean(), len(m) - len(k), q
def free_board(q, free): return solve(q, free, SHAPE, size=1e9, most=80)

def made(r, kind, seed):
    g = np.random.default_rng([seed, KINDS.index(kind)]); big = np.where(r.n >= 12)[0]; k = big[np.unique((np.linspace(g.uniform(0, .02), 1 - g.uniform(0, .02), 50) * (len(big) - 1)).round().astype(int))]; q = part(r, k); q.cam[8] = 0; start = q.cam.copy()
    m, h = edge(q.X); s, t = ((q.X - m) / h)[:, :2].T; shape, dent, noise, smeared = np.zeros(11), 0., .15, kind == "bad"
    if kind in K3LENS: q.cam[4:9] = LENS3 * K3LENS[kind]
    if kind in BENT: shape = SHAPE_SEEN * BENT[kind]
    if kind == "any":  # everything by chance: k3 lens in half of the cases, a board that is not flat in half, smeared pictures in a third, corners of any quality
        noise = g.uniform(.08, .4); smeared = g.random() < 1 / 3; k3, bend = g.random() < .5, g.random() < .5
        if k3: q.cam[4:9] = LENS3 * g.uniform(.2, 1.3)
        if bend: size = g.uniform(.2, 2.); shape = size * g.normal(0, 1, 11) * np.r_[[.15] * 6, [1.] * 3, [.3] * 2]; dent = size * g.normal(0, .5)
    X = bent(q.X, shape); X[:, 2] += dent * 1e-3 * np.cos(np.pi * s) * np.cos(np.pi * t)  # the dent is not among the eleven numbers
    j = np.repeat(np.arange(len(q.n)), q.n); px = project(q.cam, np.einsum("nij,nj->ni", q.R[j], X - q.p[j]), q.fish); f = q.cam[:2].mean(); px = px + g.normal(0, noise, px.shape)
    if smeared: B = np.c_[s * s, s * t, t * t]; w = (g.permutation(len(q.n)) < len(q.n) // 12)[j]; px = px + w[:, None] * (np.einsum("ni,nij->nj", B, g.normal(0, 1.5, (len(q.n), 3, 2))[j]) + g.normal(0, .5, px.shape))  # one picture in twelve: a smooth smear of some px, and rough corners
    q.px = px; q.cam = start; return q, f

def of_run(d):  # the pictures a real run kept, and its lens
    j = json.load(open(f"{d}/run.json"))["result"]; V = json.load(open(f"{d}/artifacts/calibration_views.json")); V = V if isinstance(V, list) else V["views"]; V = sorted(V, key=lambda v: v["timestamp_ns"]); K, D = j["intrinsics"], j["distortion"]["coefficients"]; r = copy.copy(Rec("cb_24")); r.fish = "equi" in json.dumps(j["distortion"])
    r.t = np.array([v["timestamp_ns"] for v in V]) * 1e-9; r.n = np.array([len(v["ids"]) for v in V]); r.off = np.r_[0, np.cumsum(r.n)]; r.ids = np.concatenate([v["ids"] for v in V]); r.px = np.concatenate([np.array(v["image_points"], float) for v in V]); r.X = np.concatenate([np.array(v["object_points"], float) for v in V])
    r.cam = np.r_[K["fx"], K["fy"], K["cx"], K["cy"], D, np.zeros(5 - len(D))]; r.R = np.stack([Rot.from_rotvec(np.ravel(v["rvec"])).as_matrix() for v in V]); r.p = np.array([-R.T @ np.ravel(v["tvec"]) for R, v in zip(r.R, V)]); return r

if __name__ == "__main__" and sys.argv[1] == "sim":
    kind, name, first, many = sys.argv[2], sys.argv[3], int(sys.argv[4]), int(sys.argv[5]); r = poses(Rec(name), 4)
    for s in range(first, first + many):
        q, f = made(r, kind, s); f0, out, z = step1(q, F4); fa, fb, fc = step1(q, F5)[0], step1(q, F4, False)[0], free_board(z, F4)[0].cam[:2].mean()
        print(json.dumps(dict(kind=kind, name=name, seed=s, off=round(f0 / f - 1, 5), a=round(fa / f0 - 1, 5), b=round(fb / f0 - 1, 5), c=round(fc / f0 - 1, 5), offc=round(fc / f - 1, 5), out=out)), flush=True)
elif __name__ == "__main__":
    r = of_run(sys.argv[2]); F = FE if r.fish else F4; f0 = r.cam[:2].mean(); same = solve(r, F, size=1e9, most=60)[0].cam[:2].mean(); q, s, C, px, it = free_board(r, F); o = dict(run=sys.argv[2], pictures=len(r.n), f0=round(f0, 3), again=round(same, 3), c=round(q.cam[:2].mean() / same - 1, 5), shape=s.round(2).tolist(), px=round(px, 3), rounds=it)
    if len(sys.argv) > 3: K = of_run(sys.argv[3]).cam; o["a"] = round(K[:2].mean() / f0 - 1, 5)
    print(json.dumps(o))
