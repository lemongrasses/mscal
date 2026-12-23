"""Boards stated to have no gap (docs/evidence/aprilgrid_crossing_stated.md): the crossing against today's corner on simulated pictures.
usage: e62_stated.py jobs <file>   |   e62_stated.py judge <folder with pictures and list.jsonl>"""
import sys
import numpy as np
SIDES, BLURS, MM = (30, 45, 55, 75, 90, 130, 170), (.6, 1.0, 1.5, 2.0, 2.4), 66.0
GAPS, BSIDES = (-.2, -.1, -.05, .05, .1, .2, .3, .5), (55, 75, 90, 130); FIRST = 5000  # run numbers no earlier test used
def kinds():  # part, side, blur, gap [px, -1: no squares], gap [mm], bleeding
    for s in SIDES:
        for b in BLURS:
            for e in (0, .3, .5, .8, 1): yield "a", s, b, 0, 0, e
            for e in (0, .5): yield "none", s, b, -1, None, e
    for s in BSIDES:
        for b in (1.0, 2.0):
            for g in GAPS:
                for e in (0, .5, 1): yield "b", s, b, g * s / MM, g, e
            for g in (1, 2):
                for e in (0, .5): yield "false", s, b, g * s / MM, g, e
KINDS = list(kinds())
if sys.argv[1] == "jobs":
    L = [f"{s} {b} {g:.6f} {e} {k % 3} {k} {FIRST + i}" for i, (_, s, b, g, _, e) in enumerate(KINDS) for k in range(12)]
    open(sys.argv[2], "w").write("\n".join(L) + "\n"); print(len(L), "pictures,", len(KINDS), "kinds"); sys.exit()
sys.argv = [sys.argv[0], sys.argv[2]]
from e54_crossings import *
from collections import defaultdict
def job(l):
    q = json.loads(l); im = cv2.imread(os.path.join(sys.argv[1], q["file"]), 0); R = {}
    for s in ("not", "sep"):
        D = np.array(q[s], float).reshape(-1, 7); x, tr = D[:, 1:3], D[:, 3:5]; new = np.full_like(x, np.nan); side = []
        for k in range(0, len(x) - 3, 4):
            for c in range(4):
                d = [x[k + (c + e) % 4] - x[k + c] for e in (1, 3)]; z = np.mean([np.linalg.norm(v) for v in d]); side.append(z)
                r = fit(im, x[k + c], d[0] / np.linalg.norm(d[0]), d[1] / np.linalg.norm(d[1]), z, .25)
                if r: new[k + c] = r[0]
        R[s] = x, tr, new, side
    return q["run"] - FIRST, R
rms = lambda e: float(np.sqrt((e ** 2).sum(1).mean()))
if __name__ == "__main__":
    A = defaultdict(list)
    with ProcessPoolExecutor(8) as ex:
        for k, R in ex.map(job, open(os.path.join(sys.argv[1], "list.jsonl")), chunksize=8): A[k].append(R)
    assert len(A) == len(KINDS), (len(A), len(KINDS)); worse_b = defaultdict(int); n_b = defaultdict(int)
    for s in ("not", "sep"):
        T = []  # part, kind, state, today, crossing, share fitted
        for i, k in enumerate(KINDS):
            x, tr, new = (np.concatenate([r[s][j] for r in A[i]]) for j in range(3)); side = [z for r in A[i] for z in r[s][3]]; ok = np.isfinite(new[:, 0])
            if len(x) < 12: T.append((k, "hardly found", None, None, 0)); continue
            state = "taken" if np.median(side) >= 40 and ok.mean() >= .8 else "back: small" if np.median(side) < 40 else "back: few fitted"
            T.append((k, state, rms((x - tr)[ok]) if ok.any() else np.nan, rms((new - tr)[ok]) if ok.any() else np.nan, ok.mean()))
        P = lambda p: [t for t in T if t[0][0] == p]; took = lambda L: [t for t in L if t[1] == "taken"]; bad = lambda L: [t for t in took(L) if t[3] - t[2] > .02]
        count = lambda L: {w: sum(t[1] == w for t in L) for w in ("taken", "back: small", "back: few fitted", "hardly found")}; a = P("a")
        print(f"\n{'separated' if s == 'sep' else 'not separated'}: (a) {count(a)}"); print("  a1, worse by over 0.02 px:", len(bad(a)), [(t[0][1:3], t[0][5], round(t[2], 3), round(t[3], 3)) for t in bad(a)[:10]])
        for b in BLURS:
            L = [t for t in took(a) if t[0][2] == b]
            if L: print(f"  a2, blur {b}: {len(L)} kinds, {np.sqrt(np.mean([t[2] ** 2 for t in L])):.3f} -> {np.sqrt(np.mean([t[3] ** 2 for t in L])):.3f}")
        print("  a3, boards without squares:", count(P("none"))); big = [t for t in a if t[0][1] >= 55 and t[1] != "hardly found"]; back = [t for t in big if t[1] != "taken"]
        print(f"  a4, sides of 55 px and more, back to edges: {len(back)} of {len(big)}", [(t[0][1:3], t[0][5], round(float(t[4]), 2)) for t in back[:12]])
        print("  corners left out in the kinds taken, by blur:", {b: round(1 - float(np.mean([t[4] for t in took(a) if t[0][2] == b] or [np.nan])), 3) for b in BLURS}, "by side:", {z: round(1 - float(np.mean([t[4] for t in took(a) if t[0][1] == z] or [np.nan])), 3) for z in SIDES})
        for g in GAPS:
            L = [t for t in P("b") if t[0][4] == g]; worse_b[g] += len(bad(L)); n_b[g] += len(took(L)); w = max(took(L), key=lambda t: t[3] - t[2], default=None)
            print(f"  (b) gap {g:+.2f} mm: {count(L)}; worse {len(bad(L))}; crossing's error by side", {z: round(float(np.mean([t[3] for t in took(L) if t[0][1] == z] or [np.nan])), 3) for z in BSIDES}, "worst kind" if w else "", (w[0][1:3], w[0][5], round(w[2], 3), round(w[3], 3)) if w else "")
        worse_b[0] += len(bad(a)); n_b[0] += len(took(a))
        for g in (1, 2): L = [t for t in P("false") if t[0][4] == g]; print(f"  (c) false statement, gap {g} mm: {count(L)}; of those taken worse than today {len(bad(L))}; error by side", {z: round(float(np.mean([t[3] for t in took(L) if t[0][1] == z] or [np.nan])), 3) for z in BSIDES})
    G = None
    for g in (0, .05, .1, .2):
        if worse_b[g] or worse_b[-g] or not n_b[g] or not n_b[-g]: break
        G = g
    print("\nG, the largest gap with no kind worse, both signs and both searches:", G, "mm")
