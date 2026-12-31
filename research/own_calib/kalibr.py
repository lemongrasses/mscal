"""Research only (docs/evidence/kalibr_comparison_rule.md): one recording's lens three ways, by Kalibr (its camchain file), by the program (run folders) and by the research solve on all stored corners.
usage: kalibr.py test <dump>                                        the measures on made-up corners of another recording, the answer is known
       kalibr.py after <camchain.yaml> <dump> ...                    looked at afterwards: the board's shape free
       kalibr.py <camchain.yaml> <run 1> <dump 1> <run 2> <dump 2>   the comparison (OWN_CALIB set). Run 1 is of the recording Kalibr used"""
import os, re, sys; sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from again import *
from measured_board import with_held_out
BLOCK = float(os.environ.get("BLOCK", 10))  # seconds; 2 for a recording of 19 s
SAY = lambda c: f"fx {c[0]:.2f} fy {c[1]:.2f} mean {c[:2].mean():.2f}  1-fx/fy {100 * (1 - c[0] / c[1]):+.3f} %  middle {c[2]:.2f} {c[3]:.2f}  k1 {c[4]:+.4f} k2 {c[5]:+.4f} p1 {c[6]:+.5f} p2 {c[7]:+.5f} k3 {c[8]:+.4f}"

def errors(C): return np.array([np.sqrt(C[0, 0] + C[1, 1] + 2 * C[0, 1]) / 2, *np.sqrt(np.diag(C)[2:4])])  # block error of the mean focal length and of the middle
def rays(cam, px):  # px -> directions, by Newton
    Y = np.c_[(px - cam[2:4]) / cam[:2], np.ones(len(px))]
    for _ in range(20): u, J = project_d(cam, Y); Y[:, :2] -= np.linalg.solve(J[:, :, :2], (u - px)[..., None])[..., 0]
    assert np.abs(project(cam, Y) - px).max() < 1e-6; return Y
def apart(a, b, px, scale=True):  # how far two lenses put the same directions apart, px, after the best turn between them and, with scale, one common factor on b's focal lengths: root mean square, largest
    Y = rays(a, px); b = np.array(b, float)
    for _ in range(20):
        u, J = project_d(b, Y); e = u - px; A = np.concatenate([np.cross(Y[:, None], J), (u - b[2:4])[..., None]][:2 if scale else 1], 2).reshape(-1, 4 if scale else 3); x = -np.linalg.lstsq(A, e.ravel(), rcond=None)[0]; Y = Y @ Rot.from_rotvec(x[:3]).as_matrix().T
        if scale: b[:2] *= 1 + x[3]
    d = np.linalg.norm(project(b, Y) - px, axis=1); return float(np.sqrt((d**2).mean())), float(d.max())
def on(r, cam):  # what a lens leaves over on these corners when only the poses are solved: median over the pictures, RMS over corners (px, as the program counts)
    q = copy.copy(r); q.R, q.p, q.cam = r.R.copy(), r.p.copy(), np.array(cam, float); m = misfit(poses(q, 8)); return f"{np.median(m):.4f} / {np.sqrt((m**2 * q.n).sum() / q.n.sum()):.4f}"
def enough(r): r = part(r, np.where(r.n >= 12)[0]); r.cam = r.cam.copy(); r.cam[8] = 0; return poses(r, 6)
def lens_of_all(r, free=F4, leave=True):
    q, _, C, _, _ = solve(r, free, size=1e9, most=80, block=BLOCK); m = misfit(q); k = np.where(m <= max(3 * np.median(m), .5))[0]
    if leave and len(k) < len(m): q, _, C, _, _ = solve(part(q, k), free, size=1e9, most=80, block=BLOCK)
    return q, errors(C), len(m) - len(k)
def spaced(r, old, new, size=.066): q = copy.copy(r); q.X = r.X.copy(); t = r.ids // 4; q.X[:, 0] += (t % 6) * size * (new - old); q.X[:, 1] += (t // 6) * size * (new - old); return q
def kalibr_file(f): s = open(f).read(); g = lambda k: [float(x) for x in re.search(k + r": \[(.*?)\]", s, re.S).group(1).split(",")]; assert "distortion_model: radtan" in s and "camera_model: pinhole" in s; return np.array(g("intrinsics") + g("distortion_coeffs") + [0.])

NUM = lambda c: np.array([c[:2].mean(), c[0] / c[1], c[2], c[3]])
def choices(r, many=20, n=50):  # how much a lens from 50 evenly spread pictures hangs on which 50: mean focal length, fx/fy, cx, cy
    N = len(r.n); L = np.array([NUM(lens_of_all(part(r, ((np.arange(n) + i / many) * N / n).astype(int)))[0].cam) for i in range(many)]); return L.std(0, ddof=1), L.min(0), L.max(0)
WIDE = ((.2, .4), (.1, .2), (3, 6), (3, 6), (.5, 1))  # agrees within, differs from: focal length %, fx/fy %, middle x and y px, distortion px; for 1280 x 1024
def judge(a, b, px, e, what, L=WIDE):  # the rule; e: error of the difference (mean focal length, fx/fy, cx, cy)
    d = NUM(b) - NUM(a); k = np.array([100 / a[:2].mean(), 100, 1, 1]); d, e = d * k, np.asarray(e) * k; m, top = apart(a, b, px); w = lambda d, s, yes, no: "DIFFERS" if abs(d) >= no and abs(d) > 2 * s else "agrees" if abs(d) <= yes and s <= yes else "OPEN"  # corrected after the first run: "open" was asked before "differs", against the rule
   
    V = [w(d[i], e[i], *l) for i, l in enumerate(L[:4])] + [w(m, 0, *L[4])]
    print(f"{what}: focal length {d[0]:+.3f} +- {e[0]:.3f} % {V[0]}; fx/fy {d[1]:+.3f} +- {e[1]:.3f} % {V[1]}; middle x {d[2]:+.2f} +- {e[2]:.2f} {V[2]}, y {d[3]:+.2f} +- {e[3]:.2f} px {V[3]}; distortion {m:.3f} px (largest {top:.2f}) {V[4]}; [whole lens, focal length in it: {apart(a, b, px, False)[0]:.3f} px] => {'DIFFERS' if 'DIFFERS' in V else 'OPEN' if 'OPEN' in V else 'AGREES'}", flush=True)

if __name__ == "__main__" and sys.argv[1] == "after":  # not in the rule
    K = kalibr_file(sys.argv[2])
    for n in sys.argv[3:]:
        d = enough(Rec(n)); q0, e0, _ = lens_of_all(d); print(f"\n{n}: {len(d.n)} pictures, {d.n.sum()} corners\n  board flat            {SAY(q0.cam)} +- {e0.round(2)}, left over {np.sqrt((misfit(q0)**2).mean()):.4f} px")
        for cols, w in (([6, 7, 8], "bend free"), (SHAPE, "eleven numbers free")):
            q, s, C, px, it = solve(q0, F4, cols, size=1e9, most=80, block=BLOCK); o = copy.copy(q); o.X = q.X + moves(q.X) @ s; se = np.sqrt(np.diag(C))[8:]; print(f"  {w:20s}  {SAY(q.cam)} +- {errors(C).round(2)}, left over {np.sqrt((misfit(o)**2).mean()):.4f} px, rounds {it}; shape {s[cols].round(2)} +- {se.round(2)} mm" + (f", narrower at tags 30 to 35 than at 0 to 5 by {-4 * s[1]:.2f} +- {4 * se[1]:.2f} mm" if len(cols) > 3 else "") + f", camera on the board's {'+' if q.p[0, 2] > 0 else '-'}z side", flush=True)
            if w == "bend free": m = copy.copy(o); print("  Kalibr's lens on the bent board, median / all:", on(m, K), "| this lens:", on(m, q.cam))
elif __name__ == "__main__" and sys.argv[1] == "test":
    r = enough(Rec(sys.argv[2])); r = part(r, np.arange(0, len(r.n), 5)); true = r.cam.copy(); g = np.random.default_rng(1); k = np.repeat(np.arange(len(r.n)), r.n); r.px = project(true, np.einsum("nij,nj->ni", r.R[k], r.X - r.p[k])) + g.normal(0, .15, r.px.shape)
    q, e, out = lens_of_all(r); c = choices(r); print("50 pictures, 20 choices: spread", c[0].round(5), "mean focal length", c[1][0].round(1), "to", c[2][0].round(1)); print("true   ", SAY(true)); print("solved ", SAY(q.cam), "+-", e.round(2), "left out", out); print("apart from the true lens", apart(true, q.cam, r.px[::50]), "| from itself", apart(true, true, r.px[::50]))
    for n, i, d in (("focal length 1 % longer", [0, 1], true[:2] * .01), ("middle 10 px to the right", [2], 10), ("k1 0.02 more", [4], .02), ("k1 0.05 more", [4], .05)): o = true.copy(); o[i] += d; judge(true, o, r.px[::50], np.zeros(4), n)
elif __name__ == "__main__":
    K = kalibr_file(sys.argv[1]); P, E, A, EA, D, W = [], [], [], [], [], []; print("Kalibr            ", SAY(K))
    for i in (0, 1):
        run, dump = sys.argv[2 + 2 * i:4 + 2 * i]; p = of_run(run); q = solve(p, F4, size=1e9, most=80, block=BLOCK); P.append(p.cam.copy()); E.append(errors(q[2])); d = enough(Rec(dump)); D.append(d); b = f"recording {i + 1}: "
        print(f"\n{b}the program, {len(p.n)} pictures   {SAY(p.cam)}  +- {E[i].round(2)}\n{b}the same pictures, solved anew {SAY(q[0].cam)}"); assert np.abs(q[0].cam[:4] - p.cam[:4]).max() < .1, 'the run is not read right'; assert not Rec(dump).half
        for free, leave, n in ((F4, True, "worst left out"), (F4, False, "all"), (F5, True, "worst left out, k3 free")):
            a, e, out = lens_of_all(d, free, leave); print(f"{b}research, {len(d.n)} pictures, {n} ({out if leave else 0} out)  {SAY(a.cam)}  +- {e.round(2)}", flush=True)
            if free == F4 and leave: A.append(a.cam.copy()); EA.append(e)
            if free == F5: W.append(a.cam.copy())
        s = lens_of_all(spaced(d, .3030303, .3))[0]; print(f"{b}research, tag spacing 0.3 instead of 0.3030  {SAY(s.cam)}; left over {np.sqrt((misfit(s)**2).mean()):.4f} px, with 0.3030 {np.sqrt((misfit(lens_of_all(d)[0])**2).mean()):.4f}")
        print(f"{b}left over on all pictures, poses solved again, median / all corners: Kalibr {on(d, K)}, program {on(d, P[i])}, research {on(d, A[i])}, research with k3 {on(d, W[i])}")
        if i: print(f"{b}lens of recording 1 on these pictures: program {on(d, P[0])}, research {on(d, A[0])}")
    px = D[0].px[::200]; e, lo, hi = choices(D[0]); print(f"\n--- judged. 20 choices of 50 pictures of recording 1: spread focal length {e[0]:.2f} px ({lo[0]:.1f} to {hi[0]:.1f}), fx/fy {100 * e[1]:.3f} %, middle {e[2]:.2f} ({lo[2]:.1f} to {hi[2]:.1f}), {e[3]:.2f} px ({lo[3]:.1f} to {hi[3]:.1f})")
    judge(K, P[0], px, e * 2**.5, "Kalibr -> program, recording 1 (DECIDES)"); judge(K, A[0], px, e, "Kalibr -> research, recording 1"); judge(A[0], P[0], px, e, "research -> program, recording 1")
    print("--- shown only"); judge(K, P[1], px, e * 2**.5, "Kalibr -> program, recording 2"); judge(P[0], P[1], px, e * 2**.5, "program, recording 1 -> 2"); judge(A[0], A[1], px, e * 0, "research, recording 1 -> 2"); judge(A[0], W[0], px, e * 0, "research without -> with k3, recording 1")
