"""Research only (docs/adr/0012, idea 6): the control. Real views of a recording, a board that is flat and true, a known lens: is a shape invented, does the lens get worse?
Corner errors are the recording's own: what was left over in another of its pictures with as many corners, so neighbours err alike. usage: flat.py <recording> [pictures, evenly taken] [seeds]"""
import os, sys; sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from lens import *
P = (-.0025, .0003)  # sideways terms as today's program finds them on the rig

def size_of(X, q): d = moves(X) @ q; return 1e3 * np.sqrt((d**2).sum(1).mean())  # mm, over the board's corners

if __name__ == "__main__":
    n = sys.argv[1]; r = ready(n); m = int(sys.argv[2]) if len(sys.argv) > 2 else 0; seeds = int(sys.argv[3]) if len(sys.argv) > 3 else 5
    if m: r = part(r, np.unique(np.linspace(0, len(r.t) - 1, m).astype(int)))
    q, s, *_ = lens(r); T = copy.copy(q); T.X = bent(r.X, s); e = -rows(T, q.cam)[0]; grid = np.unique(r.X, axis=0); print(f"{n}: {len(r.t)} pictures, error {np.sqrt(np.mean(e**2)):.3f} px, the real board's shape {size_of(grid, s):.2f} mm")
    for case in ("lens without sideways terms",) + (() if r.fish else ("lens WITH sideways terms -25 +3",)):
        w = q.cam.copy(); w[6:8] = P if "WITH" in case else (w[6:8] if r.fish else 0); O = {"flat": [], "shape": []}
        for seed in range(seeds):
            g = np.random.default_rng(seed); j = np.arange(len(e))
            for k, c in groups(r.off): j[c] = c[g.permutation(len(k))]
            a = copy.copy(q); a.X = r.X; a.cam = w.copy(); a.px = rows(a, w)[0] + a.px + e[j]; a.cam = q.cam.copy(); a = poses(a, 3)
            for name, b in (("flat", 0.), ("shape", 1.)): z, sh, C, *_ = lens(a, b); O[name].append(np.r_[z.cam[:2].mean() / w[:2].mean() * 100 - 100, z.cam[2:4] - w[2:4], size_of(grid, sh), np.sqrt(C[0, 0]) / w[0] * 100])
        for name, v in O.items(): v = np.array(v); f = lambda k: np.sqrt((v[:, k]**2).mean()); print(f"  {case}; solved with the board {name:5s}: focal off {f(0):.3f} % (stated {v[:, 4].mean():.3f}), middle off {f(1):.2f} {f(2):.2f} px" + (f", shape invented {f(3):.2f} mm (largest {v[:, 3].max():.2f})" if name == "shape" else ""), flush=True)
