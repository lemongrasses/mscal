"""Research only (docs/evidence/board_bend_rule.md): step 1's lens with the board's sides as measured by ruler and its bend out of the plane solved from the pictures.
Three numbers for the bend, as in lens.py: z = q6 s2 + q7 st + q8 t2, in mm at the edge. In the plane nothing is free.
usage: bend.py <P|A> <board: checker|april> <recording or run folder> <name>
       bend.py sim <recording> <board>          made-up corners on a recording's real poses, the answer is known
       bend.py judge <folder with the results>"""
import glob, json, os, sys; sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from measured_board import *
Z = [6, 7, 8]; SIDES = {"checker": (478, 478, 420, 420), "april": BOARDS["measured"]}; GRID = np.stack(np.meshgrid(np.linspace(-1, 1, 9), np.linspace(-1, 1, 9)), -1).reshape(-1, 2)

def fit(r, cols=(), at=None, free=F4): q, s, C, px, it = solve(r, free, cols, at=at, size=1e9, most=80); return q, s, C, it
def shaped(q, s):  # the recording with its bent board, so that misfit() sees it
    o = copy.copy(q); o.X = q.X + moves(q.X) @ s; return o
def keep(q, s): m = misfit(shaped(q, s)); return np.where(m <= max(3 * np.median(m), .5))[0]
def tilt(r): n = np.einsum("nij,j->ni", r.R, [0, 0, 1.]); c = -(r.R @ (r.X.mean(0) - r.p)[..., None])[..., 0]; return np.degrees(np.arccos(np.abs((n * c).sum(1)) / np.linalg.norm(c, axis=1)))
def gaps(s, X, front):  # straight edge on the print, balanced: + the gap at each end, - the gap in the middle (mm); along x, along y, the diagonal through (-,-) and (+,+), the other
    h = np.ptp(X[:, :2], axis=0) / 2; b = h[1] / h[0] if h[0] >= h[1] else 1.; a = 1. if h[0] >= h[1] else h[0] / h[1]; z = np.array([s[6] * a * a, s[8] * b * b, s[6] * a * a + s[7] * a * b + s[8] * b * b, s[6] * a * a - s[7] * a * b + s[8] * b * b]); return (-front * z).round(2).tolist()  # front: +1 when the camera is on the board's +z side

def out(what, q, s, C, it, X, front, cols, name, **more):
    k = len(C) - len(cols); e = np.sqrt(np.diag(C)); v = np.zeros(11); v[list(cols)] = e[k:]; x = rows(shaped(q, s), q.cam)[0]
    print(json.dumps(dict(name=name, what=what, pictures=len(q.n), cam=q.cam.tolist(), f=float(q.cam[:2].mean()), f_block=float(np.sqrt(C[0, 0] + C[1, 1] + 2 * C[0, 1]) / 2), bend=s[6:9].tolist(), bend_block=v[6:9].tolist(), gaps=gaps(s, X, front), px=float(np.sqrt((x**2).mean())), rounds=it, **more)), flush=True)

if __name__ == "__main__" and sys.argv[1] == "sim":
    r = poses(Rec(sys.argv[2]), 4); r = part(r, np.where(r.n >= 12)[0][::4]); r.cam[8] = 0; X = as_measured(r.X, SIDES[sys.argv[3]]); r.p = r.p + X.mean(0) - r.X.mean(0); r.X = X; g = np.random.default_rng(1); front = np.sign(r.p[0, 2]); k = np.repeat(np.arange(len(r.n)), r.n)
    for what, bend, k3, soft in (("flat", (0, 0, 0), 0, 0), ("bent", (-1.2, 1.1, .8), 0, 0), ("half", (-.6, .55, .4), 0, 0), ("flat, lens has k3 -0.1", (0, 0, 0), -.1, 0), ("flat, steep pictures 0.3 px further out", (0, 0, 0), 0, .3)):
        s = np.zeros(11); s[6:9] = bend; o = copy.copy(r); o.cam = r.cam.copy(); o.cam[8] = k3; u = project(o.cam, np.einsum("nij,nj->ni", o.R[k], o.X + moves(o.X) @ s - o.p[k]), False)
        c = np.add.reduceat(u, r.off[:-1]) / r.n[:, None]; w = u - c[k]; u = u + soft * (tilt(r)[k] > 25)[:, None] * w / np.linalg.norm(w, axis=1)[:, None]; o.px = u + g.normal(0, .15, u.shape); f0 = o.cam[:2].mean(); o.cam[8] = 0
        a = fit(o); b = fit(a[0], Z); C = b[2]; print(f"{what:40s} true gaps {gaps(s, X, front)} found {gaps(b[1], X, front)} +- {np.sqrt(np.diag(C))[8:].round(2)}  f minus true: flat {a[0].cam[:2].mean() - f0:+.1f}, bend free {b[0].cam[:2].mean() - f0:+.1f}", flush=True)
elif __name__ == "__main__" and sys.argv[1] != "judge":
    kind, board, where, name = sys.argv[1:5]; run = os.path.isdir(where); r = (with_held_out(where) if kind == "A" else of_run(where)) if run else poses(Rec(where), 4); r.cam = r.cam.copy(); r.cam[8] = 0
    if board == "april": whole_board(r.X)
    else: assert np.allclose(np.ptp(r.X[:, :2], axis=0), (.48, .42), atol=1e-6)
    X = as_measured(r.X, SIDES[board]); r.p = r.p + X.mean(0) - r.X.mean(0); r.X = X; r = poses(r, 6); side = np.sign(r.p[:, 2]); assert (side == side[0]).all(); g = (X, side[0]); n = f"{kind}_{name}"
    q0, s0, C0, i0 = fit(r); out("flat", q0, s0, C0, i0, *g, (), n)
    q1, s1, C1, i1 = fit(q0, Z); out("bend free", q1, s1, C1, i1, *g, Z, n)
    q, s, C, i = fit(q1, Z, s1, F5); out("bend and k3 free", q, s, C, i, *g, Z, n)
    for f in (.25, .5, .75, 1.25, 1.5): q, s, C, i = fit(q0, (), s1 * f); out(f"{f} of the bend", q, s, C, i, *g, (), n)
    if kind == "A":
        k = keep(q0, s0); q, s, C, i = fit(part(q0, k)); out("flat, worst left out", q, s, C, i, *g, (), n, left_out=len(r.n) - len(k))
        k = keep(q1, s1); q, s, C, i = fit(part(q1, k), Z, s1); out("bend free, worst left out", q, s, C, i, *g, Z, n, left_out=len(r.n) - len(k))
        t = tilt(q1)
        for w, k in (("under 25 degrees", np.where(t < 25)[0]), ("over 25 degrees", np.where(t >= 25)[0])):
            q, s, C, i = fit(part(q1, k), Z, s1); out(f"bend free, {w}", q, s, C, i, *g, Z, n)
elif __name__ == "__main__":
    R = {}
    for f in sorted(glob.glob(sys.argv[2] + "/*.json")):
        for l in open(f): o = json.loads(l); R[o["name"], o["what"]] = o
    for (n, w), o in R.items(): c = o["cam"]; print(f"{n:10s} {w:30s} {o['pictures']:5d}  f {o['f']:.1f} +- {o['f_block']:.1f}  1-fx/fy {100 * (1 - c[0] / c[1]):+.2f} %  middle {c[2]:.1f} {c[3]:.1f}  bend {np.round(o['bend'], 2)} +- {np.round(o['bend_block'], 2)}  gaps {o['gaps']}  px {o['px']:.4f}" + (f"  left out {o['left_out']}" if "left_out" in o else ""))
    def far(a, b, ratio): s, t = GRID.T; t = t * ratio; d = np.array(a["bend"]) - b["bend"]; z = d[0] * s * s + d[1] * s * t + d[2] * t * t; return float(np.sqrt(np.mean((z - np.c_[np.ones_like(s), s, t] @ np.linalg.lstsq(np.c_[np.ones_like(s), s, t], z, rcond=None)[0])**2)))
    f = lambda n, w: R[n, w]["f"]; mean = lambda k, w: (f(f"{k}_165905", w) + f(f"{k}_170211", w)) / 2
    for w in ("flat", "bend free"): print(f"\nQ1 {w}: " + ", ".join(f"{d} {k} {f(f'{k}_{d}', w) - mean(k, w):+.1f}" for d in ("200117", "1211") for k in "PA"))
    for d in ("200117", "1211"): print(f"Q2 {d}: worst left out minus all, flat {f('A_' + d, 'flat, worst left out') - f('A_' + d, 'flat'):+.1f}, bend free {f('A_' + d, 'bend free, worst left out') - f('A_' + d, 'bend free'):+.1f}; the program's minus all, flat {f('P_' + d, 'flat') - f('A_' + d, 'flat'):+.1f}, bend free {f('P_' + d, 'bend free') - f('A_' + d, 'bend free'):+.1f}")
    for k in "PA": print(f"Q3 {k}: checkerboard, two days {far(R[k + '_200117', 'bend free'], R[k + '_1211', 'bend free'], .879):.3f} mm; AprilGrid, two recordings {far(R[k + '_165905', 'bend free'], R[k + '_170211', 'bend free'], 1):.3f} mm")
    for n, x in (("A_200117", .879), ("A_1211", .879), ("A_165905", 1), ("A_170211", 1)): print(f"Q4 {n}: k3 free as well {far(R[n, 'bend free'], R[n, 'bend and k3 free'], x):.3f} mm; under against over 25 degrees {far(R[n, 'bend free, under 25 degrees'], R[n, 'bend free, over 25 degrees'], x):.3f} mm, f {f(n, 'bend free, over 25 degrees') - f(n, 'bend free, under 25 degrees'):+.1f}")
