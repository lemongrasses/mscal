"""T2 of docs/evidence/aprilgrid_corner_proposal.md: crossings against the program's corners on simulated pictures. usage: e56_simulated_corners.py <folder with pictures and list.jsonl>"""
from e54_crossings import *
from collections import defaultdict
def job(l):
    q = json.loads(l); im = cv2.imread(os.path.join(sys.argv[1], q["file"]), 0); out = []
    for s in ("not", "sep"):
        D = np.array([z[:5] for z in q[s]]).reshape(-1, 5); x, tr = D[:, 1:3], D[:, 3:]; new = np.full_like(x, np.nan); sides = []
        for k in range(0, len(x) - 3, 4):
            for c in range(4):
                d = [x[k + (c + e) % 4] - x[k + c] for e in (1, 3)]; side = np.mean([np.linalg.norm(v) for v in d]); sides.append(side); r = fit(im, x[k + c], d[0] / np.linalg.norm(d[0]), d[1] / np.linalg.norm(d[1]), side, .25)
                if r: new[k + c] = r[0]
        out.append((s, (q["side"], q["blur"], q["gap"], q["bleed"], q["tilt"]), x - tr, new - tr, sides))
    return out
if __name__ == "__main__":
    K = defaultdict(lambda: [[], [], []])
    with ProcessPoolExecutor(8) as ex:
        for r in ex.map(job, open(os.path.join(sys.argv[1], "list.jsonl")), chunksize=16):
            for s, k, a, b, sd in r: q = K[s, k]; q[0].append(a); q[1].append(b); q[2] += sd
    rms = lambda e: float(np.sqrt((e ** 2).sum(1).mean())) if len(e) else np.nan
    for s in ("not", "sep"):
        W, P, taken, shown, nofind = [], defaultdict(lambda: [[], []]), [], 0, 0
        for (z, k), (a, b, sd) in sorted(K.items()):
            if z != s: continue
            a, b = np.concatenate(a), np.concatenate(b)
            if len(a) < 12: nofind += 1; continue
            ok = np.isfinite(b[:, 0]); use = np.median(sd) >= 40 and ok.mean() >= .8
            if k[2] < 0 or k[2] / k[0] >= .15:  # no small squares, or none left
                if use: taken.append(k)
                continue
            if not use: shown += 1; continue
            A, C = rms(a[ok]), rms(b[ok]); W.append((C - A, A, C, k)); P[k[1], k[3]][0].append(a[ok]); P[k[1], k[3]][1].append(b[ok])
        bad = sorted([w for w in W if w[0] > .02], reverse=True); print(f"\n{'separated' if s == 'sep' else 'not separated'}: {len(W)} kinds judged, {shown} not used by the rule, {nofind} where the board is hardly found; worse than today by over 0.02 px: {len(bad)}; boards without small squares taken: {len(taken)} {taken[:6]}")
        for w in bad[:15]: print(f"   side {w[3][0]:g} blur {w[3][1]:g} gap {w[3][2]:g} bleed {w[3][3]:g} tilt {w[3][4]}: {w[1]:.3f} -> {w[2]:.3f}")
        if bad: print("   by gap:", {g: sum(w[3][2] == g for w in bad) for g in (0, 1, 2, 4)}, "by side:", {g: sum(w[3][0] == g for w in bad) for g in (40, 60, 100, 180)}, "by bleed:", {g: sum(w[3][3] == g for w in bad) for g in (0, .5, 1)}, "by blur:", {g: sum(w[3][1] == g for w in bad) for g in (.5, .7, 1.2, 1.8, 2.5)})
        for bl in (.5, .7, 1.2, 1.8, 2.5):
            print(f"   blur {bl}: " + "; ".join(f"bleed {e}: {rms(np.concatenate(P[bl, e][0])):.3f} -> {rms(np.concatenate(P[bl, e][1])):.3f}" for e in (0., .5, 1.) if P[bl, e][0]) + f"; all {rms(np.concatenate([x for e in (0., .5, 1.) for x in P[bl, e][0]])):.3f} -> {rms(np.concatenate([x for e in (0., .5, 1.) for x in P[bl, e][1]])):.3f}")
