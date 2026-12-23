"""Gap between the small squares and the tags in close photos (docs/evidence/aprilgrid_crossing_stated.md, "A second reading"). usage: e66_photo_gap.py <folder>"""
import sys, cv2, numpy as np
MM = 0.30303 * 66; L = {"8571_square_and_tag_corner": [((729, 1390), (-1, -1), 720)], "8572_edge_square_two_tags": [((360, 1391), (1, -1), 745), ((1109, 1396), (-1, -1), 745)],
     "8573_square_four_tags": [((384, 970), (1, 1), 656), ((1042, 963), (-1, 1), 656), ((410, 1590), (1, -1), 627), ((1036, 1587), (-1, -1), 627)]}  # junction, seen by eye; where the square lies from it; its side, px
def line(im, J, d, black, side, th):  # the edge that leaves J along d, black on one side: a point and a direction
    P = []; n = np.array(black, float); d = np.array(d, float); H, W = im.shape
    for _ in range(3):
        P = []
        for s in np.arange(.15 * side, .6 * side, 2):
            q = J + d * s
            if not (30 < q[0] < W - 30 and 30 < q[1] < H - 30): continue
            u = np.arange(-28, 28.01, .25); m = [cv2.remap(im, (q[0] + n[0] * u + d[0] * k).astype(np.float32)[None], (q[1] + n[1] * u + d[1] * k).astype(np.float32)[None], cv2.INTER_LINEAR)[0] for k in (-1, 0, 1)]; p = np.mean(m, 0)
            w, b = np.median(p[u < -14]), np.median(p[u > 14]); t = b + th * (w - b); k = np.flatnonzero((p[:-1] > t) & (p[1:] <= t))
            if len(k) and w - b > 60: k = k[np.argmin(abs(u[k]))]; P.append(q + n * (u[k] + .25 * (p[k] - t) / (p[k] - p[k + 1])))
        P = np.array(P); c = np.median(P, 0); keep = np.ones(len(P), bool)
        for _ in range(4): c = P[keep].mean(0); v = np.linalg.svd(P[keep] - c)[2][0]; r = (P - c) @ [-v[1], v[0]]; keep = abs(r) < max(3 * np.median(abs(r)), .5) * 1.48
        d = v * np.sign(v @ d); n = np.array([-d[1], d[0]]) * np.sign(np.array([-d[1], d[0]]) @ n); J = c + d * ((J - c) @ d)
    return c, d, len(P), float(np.std(r[keep]))
cross = lambda a, b: a[0] + a[1] * np.linalg.solve(np.c_[a[1], -b[1]], b[0] - a[0])[0]
A = {}
for f, Q in L.items():
    im = cv2.imread(f"{sys.argv[1]}/IMG_{f}.jpg", 0).astype(np.float32); H, W = im.shape
    for J, (sx, sy), side in Q:
        J = np.array(J, float); room = [((W - J[0]) if sx < 0 else J[0]) / side, ((H - J[1]) if sy < 0 else J[1]) / side]; g = {}
        for th in (.35, .5, .65):
            sq = line(im, J, (sx, 0), (0, sy), side, th), line(im, J, (0, sy), (sx, 0), side, th); tg = line(im, J, (-sx, 0), (0, -sy), side, th), line(im, J, (0, -sy), (-sx, 0), side, th)
            g[th] = (cross(*tg) - cross(*sq)) * [-sx, -sy] * MM / side; pts = [x[2] for x in sq + tg]
        ok = min(room) >= .6; A.setdefault(ok, []).append([g[t] for t in (.35, .5, .65)])
        print(f"{f[:4]} at ({J[0]:.0f}, {J[1]:.0f}), tag's edges in view {room[0]:.0%} and {room[1]:.0%}{'' if ok else ' NOT COUNTED'}: gap across {g[.5][0]:+.3f}, down {g[.5][1]:+.3f} mm; threshold 35 % {g[.35].round(3)}, 65 % {g[.65].round(3)}; places on the four edges {pts}")
for ok in (True, False):
    a = np.array(A[ok]); m = a[:, 1]; t = abs(a[:, 2] - a[:, 0]).mean(0) / 2
    print("counted" if ok else "not counted", len(a), "| mean", m.mean(0).round(3), "scatter", m.std(0, ddof=1).round(3), "half of the threshold's difference", t.round(3), "| together", np.hypot(m.std(0, ddof=1), t).round(3), "mm | all values together: mean", round(float(m.mean()), 3))
