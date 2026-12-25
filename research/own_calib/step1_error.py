"""Research only (docs/evidence/step1_error_rule.md): an honest error of step 1's focal length. The program's stated error takes every corner as independent. Here the pictures are grouped into blocks of 10 s, and how differently the blocks pull gives a second error,
widened for few blocks (Student's t). The candidate is both together (root of the sum of squares).
usage: step1_error.py sim <plain|any> <recording> <first seed> <seeds>   simulated corners, the answer is known
       step1_error.py table <file>...                                     how often the answer lies within 2 errors
       step1_error.py pair <run folder> <run folder>                      two real runs of step 1 with one camera"""
import json, os, sys; sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from again import *
from scipy.stats import t as student
BLOCK = 10.

def errors(r, free):  # -> focal length, stated error, block error (widened), candidate; px
    q, _, C, _, _ = solve(r, free, size=1e9, most=60, block=BLOCK); mean = lambda C: float(np.sqrt(max(0., C[0, 0] + C[1, 1] + 2 * C[0, 1]) / 4)); n = len(np.unique(((r.t - r.t[0]) // BLOCK).astype(int)))
    k = np.repeat(np.arange(len(q.t)), q.n); Y = (q.R[k] @ (q.X - q.p[k])[..., None])[..., 0]; u, J = project_d(q.cam, Y, q.fish); e = u - q.px; names = FISH if q.fish else VALUES; T = np.zeros((9, len(free))); T[[names[c] for c in free], range(len(free))] = 1
    N, _ = normal(q.off, e, np.concatenate([np.cross(Y[:, None], J), J, lens_d(q.cam, Y, q.fish) @ T], 2), 1e9); A, B, D = N[:, :6, :6], N[:, :6, 6:], N[:, 6:, 6:]; S = (D - B.transpose(0, 2, 1) @ np.linalg.solve(A, B)).sum(0); s2 = (e**2).sum() / (2 * len(e) - 6 * len(q.t) - len(free))
    s = mean(np.linalg.inv(S) * s2); b = mean(C) * student.ppf(.975, n - 1) / 1.96 if n > 1 else np.inf; return float(q.cam[:2].mean()), s, b, float(np.hypot(s, b))

if __name__ == "__main__" and sys.argv[1] == "sim":
    kind, name, first, many = sys.argv[2], sys.argv[3], int(sys.argv[4]), int(sys.argv[5]); r = poses(Rec(name), 4)
    for i in range(first, first + many): q, f = made(r, kind, i); f0, s, b, c = errors(step1(q, F4)[2], F4); print(json.dumps(dict(kind=kind, name=name, seed=i, off=f0 / f - 1, stated=s / f, block=b / f, candidate=c / f)), flush=True)
elif __name__ == "__main__" and sys.argv[1] == "table":
    R = [json.loads(l) for f in sys.argv[2:] for l in open(f) if l.startswith("{")]
    for k in sorted({r["kind"] for r in R}):
        for n in ["ALL"] + sorted({r["name"] for r in R}):
            S = [r for r in R if r["kind"] == k and n in ("ALL", r["name"])]; o = np.abs([r["off"] for r in S]); a, c = (np.array([r[w] for r in S]) for w in ("stated", "candidate")); print(f"{k:5s} {n:20s} {len(S):3d}: within 2 errors stated {100 * (o < 2 * a).mean():.0f} %, candidate {100 * (o < 2 * c).mean():.0f} %; error (middle) {100 * np.median(a):.3f} -> {100 * np.median(c):.3f} %, {np.median(c / a):.1f} times; off (middle) {100 * np.median(o):.3f} %")
elif __name__ == "__main__":
    X = [errors(r, FE if r.fish else F5 if r.cam[8] else F4) for r in map(of_run, sys.argv[2:4])]; d = abs(X[0][0] - X[1][0])
    for x in X: print(f"focal length {x[0]:.1f} px, stated {x[1]:.1f}, candidate {x[3]:.1f} px")
    print(f"apart {d:.1f} px = {d / np.hypot(X[0][1], X[1][1]):.1f} stated errors, {d / np.hypot(X[0][3], X[1][3]):.1f} of the candidate's")
