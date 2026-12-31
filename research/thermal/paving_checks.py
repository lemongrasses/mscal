"""Research only: what way B (paving.py) loses to an unknown middle of the picture, and which k1 lets the paving lines meet most sharply.   usage: paving_checks.py real <file> | made <file> <seed> [name=value ...]"""
from os.path import dirname, abspath; import sys; sys.path.insert(0, dirname(abspath(__file__)))
from paving import *
if __name__ == "__main__":
    z = dict(np.load(sys.argv[2])); path = Path(z); t = z["t"]; kw = {a.split("=")[0]: float(a.split("=")[1]) for a in sys.argv[4:]}; real = sys.argv[1] == "real"; im = z["im"] if real else floor(z, path, int(sys.argv[3]), **kw); print(sys.argv[1:], flush=True); f0 = 165. if real else kw.get("f", 150.)
    G = []; K = (-.6, -.5, -.4, -.3, -.2, -.1, 0.)
    for k in K: O = collect(im, t, path, k / f0**2, C0, 9); G.append(O[:, 4])
    G = np.array(G); u = np.median(G, 0) > 3; m = np.log(G[:, u]); n = m.shape[1]; g = np.random.default_rng(0)
    def best(q): p = np.polyfit(K, q, 3); x = np.linspace(-.6, 0, 601); return x[np.polyval(p, x).argmax()]
    b = [best(m[:, np.concatenate([np.arange(s, min(s + 12, n)) for s in g.integers(0, max(1, n - 12), n // 12)])].mean(1)) for _ in range(300)]; print(f"   sharpness (mean log) by k1 {dict(zip(K, m.mean(1).round(3)))}: best k1 {best(m.mean(1)):.3f} +- {np.std(b):.3f} ({n} pictures)", flush=True)
    if real:
        for d in ((8, 0), (-8, 0), (0, 8), (0, -8)): c = C0 + d; O = collect(im, t, path, -.265 / 165**2, c, 4); f, tau, r, e = heading_fit(chosen(O), path, c); print(f"   middle {d}: f {f:.1f}, {100 * (np.abs(r) < 6).mean():.0f} % within 6 px", flush=True)
