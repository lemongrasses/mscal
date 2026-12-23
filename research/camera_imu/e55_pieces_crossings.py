"""The small pieces of the board solved with the crossings. Limits: docs/evidence/aprilgrid_corner_proposal.md.
usage: e55_pieces_crossings.py <folder with links_new1, links_new2> <program run of new1> <the same of new2>"""
import sys
import e51_pieces as pc
import e54_crossings as cr
import numpy as np
from concurrent.futures import ProcessPoolExecutor
from lab import load
def job(a):
    p, name, truth, K, D = a; q, old, *_ = cr.one((p, name))
    def off(z):
        if len(z["ids"]) < 12: return np.nan
        rv, tv = pc.solve_pose(z["X"], z["x"], p["rv"], p["tv"], K, D); return pc.turn(pc.cv2.Rodrigues(rv)[0], truth)
    return off(p), off(q), len(q["ids"]) / len(p["ids"])
def pieces(n, run, ex):  # T5
    D = pc.read(n, run); d = load(n); ft = np.array(d["frame_t"]); N = cr.picture_names(n); I = list(D["truth"])
    r = np.array(list(ex.map(job, [(D["P"][i], N[int(np.argmin(abs(ft - d["poses"][i]["t"])))], D["truth"][i], D["K"], D["dist"]) for i in I], chunksize=8))); a, b = r[:, 0], r[:, 1]; none = np.isnan(b); b = np.where(none, a, b); bad = a > 2
    print(f"{n}: {len(I)} pieces, {none.sum()} with too few crossings (left as they were), crossings fitted {r[:, 2].mean():.0%}; badly wrong {bad.sum()}, come right {(bad & (b <= 2)).sum()} ({(bad & (b <= 2)).sum() / bad.sum():.0%}); middle {np.median(a):.2f} -> {np.median(b):.2f} deg ({np.median(b) / np.median(a) - 1:+.0%}); newly wrong {(~bad & (b > 2)).sum()}", flush=True)
if __name__ == "__main__":
    with ProcessPoolExecutor(8) as ex:
        for n, run in zip(pc.NAMES, sys.argv[2:4]): pieces(n, run, ex)
