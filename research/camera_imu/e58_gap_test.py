"""T2b of docs/evidence/aprilgrid_crossing_gap.md: the crossing with the gap as one unknown of the board, on simulated pictures.
usage: e58_gap_test.py jobs <file>   |   e58_gap_test.py judge <folder with pictures and list.jsonl> """
import sys
import numpy as np
SIDES, BLURS, GAPS, BLEEDS = (45, 55, 75, 90, 130), (.6, 1.0, 1.5, 2.0, 2.4), (0, .5, 1, 1.5, 2, 3), (0, .5, 1); PITCH = 1.3
def jobs(path):
    run, L = 0, []
    for s in SIDES:
        for b in BLURS:
            for g in GAPS:
                for e in BLEEDS:
                    L += [f"{s} {b} {g} {e} {k % 3} {k} {run}" for k in range(12)]; run += 1
    for b in (.6, 1.5, 2.4):
        for g in (0, 1, 2):
            for e in BLEEDS:
                for k in range(24): s = 45 * (130 / 45) ** (k / 23); L.append(f"{s:.4f} {b} {g * s / 80:.5f} {e} {(k * 7) % 3} {k} {run}")
                run += 1
    open(path, "w").write("\n".join(L) + "\n"); print(len(L), "pictures,", run, "runs")
if sys.argv[1] == "jobs": jobs(sys.argv[2]); sys.exit()
sys.argv = [sys.argv[0], sys.argv[2]]
from e54_crossings import *
from collections import defaultdict
def plane(H, X): q = np.c_[X, np.ones(len(X))] @ H.T; return q[:, :2] / q[:, 2:]
def picture_gap(X, out, x):  # g in tag sides: crossings lie g/2 outwards along both sides; plane map and g together
    def cost(g): Z = X + out * g / 2; H = cv2.findHomography(Z, x, 0)[0]; e = plane(H, Z) - x; return (e ** 2).sum()
    g, d = 0.0, .01
    for _ in range(4):
        a, b, c = cost(g - d), cost(g), cost(g + d); k = a - 2 * b + c
        if k <= 0: return np.nan
        g += float(np.clip(d * (a - c) / (2 * k), -.03, .03))
    return g
def job(l):
    q = json.loads(l); im = cv2.imread(os.path.join(sys.argv[1], q["file"]), 0); R = {}
    for s in ("not", "sep"):
        D = np.array(q[s], float).reshape(-1, 7); x, tr, X = D[:, 1:3], D[:, 3:5], D[:, 5:7]; new = np.full_like(x, np.nan); side = np.nan; out = np.where(np.mod(X, PITCH) > .5, 1.0, -1.0)
        if len(x):
            S = []
            for k in range(0, len(x) - 3, 4):
                for c in range(4):
                    d = [x[k + (c + e) % 4] - x[k + c] for e in (1, 3)]; z = np.mean([np.linalg.norm(v) for v in d]); S.append(z); r = fit(im, x[k + c], d[0] / np.linalg.norm(d[0]), d[1] / np.linalg.norm(d[1]), z, .25)
                    if r: new[k + c] = r[0]
            side = float(np.median(S))
        ok = np.isfinite(new[:, 0]); g = picture_gap(X[ok], out[ok], new[ok]) if ok.sum() >= 16 else np.nan
        R[s] = dict(x=x, tr=tr, X=X, out=out, new=new, side=side, g=g)
    return {k: q[k] for k in ("side", "blur", "gap", "bleed", "tilt", "run")}, R
def moved(r, g):  # the crossing taken back by half the gap
    ok = np.isfinite(r["new"][:, 0]); y = r["new"].copy()
    if ok.sum() < 8: return np.full_like(y, np.nan)
    Z = r["X"][ok] + r["out"][ok] * g / 2; H = cv2.findHomography(Z, r["new"][ok], 0)[0]; y[ok] -= plane(H, Z) - plane(H, r["X"][ok]); return y
def decide(P):
    G = np.array([r["g"] for r in P if np.isfinite(r["g"])]); n = sum(len(r["x"]) for r in P)
    if len(G) < 10: return None, "too few pictures"
    side = np.nanmedian([r["side"] for r in P]); share = np.mean(np.concatenate([np.isfinite(r["new"][:, 0]) for r in P]))
    if side < 40 or share < .8: return None, "tags too small or too few corners fitted"
    g = float(np.median(G))
    if abs(np.median(G[::2]) - np.median(G[1::2])) * side > .1: return None, "halves differ"
    if g * side < -.1 or g > .3 / 4: return None, "gap out of range"
    return g, ""
rms = lambda e: float(np.sqrt((e ** 2).sum(1).mean()))
if __name__ == "__main__":
    A = defaultdict(list); KIND = {}
    with ProcessPoolExecutor(8) as ex:
        for k, R in ex.map(job, open(os.path.join(sys.argv[1], "list.jsonl")), chunksize=16): A[k["run"]].append((k, R))
    first = len(SIDES) * len(BLURS) * len(GAPS) * len(BLEEDS)
    for s in ("not", "sep"):
        W, pool, off, why, usable, far = [], defaultdict(lambda: [[], []]), [], defaultdict(int), 0, 0
        for run, Q in sorted(A.items()):
            if run >= first: continue
            Q.sort(key=lambda q: 0); P = [r[s] for _, r in Q]; k = Q[0][0]; n = sum(len(p["x"]) for p in P)
            if n < 12: why["board hardly found"] += 1; continue
            g, w = decide(P); big = k["side"] >= 55; usable += big
            if g is None: why[w] += 1; far += big; continue
            side = np.median([p["side"] for p in P if np.isfinite(p["side"])]); off.append((abs(g - k["gap"] / k["side"]) / 2 * side, k))
            y = [moved(p, g) for p in P]; ok = [np.isfinite(v[:, 0]) for v in y]; a = np.concatenate([(p["x"] - p["tr"])[m] for p, m in zip(P, ok)]); c = np.concatenate([(v - p["tr"])[m] for v, p, m in zip(y, P, ok)])
            W.append((rms(c) - rms(a), rms(a), rms(c), k)); pool[k["blur"]][0].append(a); pool[k["blur"]][1].append(c)
        bad = sorted([w for w in W if w[0] > .02], key=lambda w: -w[0]); wrong = [o for o in off if o[0] > .05]
        print(f"\n{'separated' if s == 'sep' else 'not separated'}: {len(W)} kinds judged; fallen back or not found: {dict(why)}; of those with sides of 55 px and more found, back to edges: {far} of {usable}")
        print(f"  limit 1: worse than today by over 0.02 px: {len(bad)}"); [print(f"     side {k['side']:g} blur {k['blur']:g} gap {k['gap']:g} bleed {k['bleed']:g}: {a:.3f} -> {c:.3f}") for _, a, c, k in bad[:12]]
        if bad: print("     by blur", {b: sum(w[3]["blur"] == b for w in bad) for b in BLURS}, "gap", {b: sum(w[3]["gap"] == b for w in bad) for b in GAPS}, "bleed", {b: sum(w[3]["bleed"] == b for w in bad) for b in BLEEDS}, "side", {b: sum(w[3]["side"] == b for w in bad) for b in SIDES})
        print("  limit 2: " + "; ".join(f"blur {b}: {rms(np.concatenate(pool[b][0])):.3f} -> {rms(np.concatenate(pool[b][1])):.3f}" for b in BLURS if pool[b][0]))
        print(f"  limit 3: corner's place by the gap found against the true gap: middle {np.median([o[0] for o in off]):.3f}, largest {max(o[0] for o in off):.3f} px; over 0.05 px: {len(wrong)} of {len(off)}"); [print(f"     {o[0]:.3f}: side {o[1]['side']:g} blur {o[1]['blur']:g} gap {o[1]['gap']:g} bleed {o[1]['bleed']:g}") for o in sorted(wrong, key=lambda o: -o[0])[:8]]
        print("  mixed runs (at a side of 80 px, px): blur, true gap, true bleed | gap from the crossings | gap and bleed from today's corners against the crossings")
        for run, Q in sorted(A.items()):
            if run < first: continue
            P = [r[s] for _, r in Q]; k = Q[0][0]; g, w = decide(P); X, Y = [], []
            for p in P:
                ok = np.isfinite(p["new"][:, 0])
                if ok.sum() < 16: continue
                H = cv2.findHomography(p["X"][ok], p["new"][ok], 0)[0]; u = plane(H, p["X"][ok] + p["out"][ok] * .02) - plane(H, p["X"][ok]); u /= np.linalg.norm(u, axis=1)[:, None]; X.append(p["side"]); Y.append(np.sqrt(2) * np.median(((p["new"][ok] - p["x"][ok]) * u).sum(1)) / 1.0)
            m, c = np.polyfit(X, Y, 1) if len(X) > 5 else (np.nan, np.nan); print(f"     {k['blur']:g}, {k['gap'] * 80 / k['side']:.1f}, {k['bleed']:g} | {'back to edges: ' + w if g is None else f'{g * 80:.2f}'} | {m * 80:.2f}, {c / 2:.2f}")
