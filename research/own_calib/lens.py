"""Research only (docs/adr/0012, idea 6): the lens and the board's true shape from ALL pictures of a step 1 recording.
Three things are different from the program's step 1: every picture counts, not 36 to 49 of them; the lens has square pixels and no sideways distortion terms (p1 p2); the board may differ from its file.
The board's shape is eleven numbers. With s, t from -1 to 1 along its x and y, in mm at the edge: x moves by q0 s2 + q1 st + q2 t2, y by q3 s2 + q4 st + q5 t2, out of the plane q6 s2 + q7 st + q8 t2, q9 longer in x and shorter in y, q10 the sides not square.
Its size cannot be seen in pictures. usage: lens.py <recording>...   whole, halves, and what the shape is worth"""
import copy, os, sys; sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from chain import *
VALUES = dict(fx=0, fy=1, cx=2, cy=3, k1=4, k2=5, p1=6, p2=7, k3=8); FISH = dict(VALUES, k3=6, k4=7)
SHAPE = list(range(11))
def free_of(fish): return ("f", "cx", "cy", "k1", "k2", "k3") + (("k4",) if fish else ())

def edge(X): m = (X.max(0) + X.min(0)) / 2; return m, np.abs(X - m)[:, :2].max()
def moves(X):  # how each corner moves with each of the eleven numbers (m per mm)
    m, h = edge(X); s, t = ((X - m) / h)[:, :2].T; Q = np.stack([s * s, s * t, t * t], 1); D = np.zeros((len(X), 3, 11)); D[:, 0, 0:3] = Q; D[:, 1, 3:6] = Q; D[:, 2, 6:9] = Q; D[:, 0, 9] = s; D[:, 1, 9] = -t; D[:, 0, 10] = t; D[:, 1, 10] = s; return D * 1e-3
def bent(X, q, size=1.): m, _ = edge(X); return m + size * (X + moves(X) @ q - m)

def lens_d(cam, Y, fish):  # how a corner's pixel moves with each of the nine camera values
    z = 1 / Y[:, 2]; a, b = Y[:, 0] * z, Y[:, 1] * z; q = a * a + b * b; J = np.zeros((len(Y), 2, 9)); fx, fy = cam[0], cam[1]; u = project(cam, Y, fish); J[:, 0, 0] = (u[:, 0] - cam[2]) / fx; J[:, 1, 1] = (u[:, 1] - cam[3]) / fy; J[:, 0, 2] = 1; J[:, 1, 3] = 1
    if fish:
        r = np.sqrt(q) + 1e-12; th = np.arctan(r)
        for j in range(4): J[:, 0, 4 + j] = fx * a / r * th**(3 + 2 * j); J[:, 1, 4 + j] = fy * b / r * th**(3 + 2 * j)
    else:
        for c, v in ((4, q), (5, q * q), (8, q**3)): J[:, 0, c] = fx * a * v; J[:, 1, c] = fy * b * v
        J[:, 0, 6], J[:, 1, 6], J[:, 0, 7], J[:, 1, 7] = fx * 2 * a * b, fy * (q + 2 * b * b), fx * (q + 2 * a * a), fy * 2 * a * b
    return J

def part(r, k):  # some pictures of a recording
    q = copy.copy(r); q.t, q.R, q.p, q.n = r.t[k], r.R[k], r.p[k], r.n[k]; c = np.concatenate([np.arange(r.off[i], r.off[i + 1]) for i in k]); q.ids, q.px, q.X = r.ids[c], r.px[c], r.X[c]; q.off = np.r_[0, np.cumsum(q.n)]; q.cam = r.cam.copy(); return q

def solve(r, free, cols=(), at=None, most=25, size=3., block=10.):
    """Camera values `free` ("f": one focal length), board numbers `cols`, every picture's pose. at: the board's shape to start from; numbers not in cols stay there.
    -> recording with camera and poses solved, shape, covariance of (free, cols) from how far blocks of `block` seconds pull, misfit px (one coordinate, corners over 3 px count as 3), rounds"""
    r = copy.copy(r); r.R, r.p, r.cam = r.R.copy(), r.p.copy(), r.cam.copy(); names = FISH if r.fish else VALUES; T = np.zeros((9, len(free))); cols = list(cols); k = np.repeat(np.arange(len(r.t)), r.n); X0 = r.X; D = moves(X0); full = np.zeros(11) if at is None else np.array(at, float).copy(); nl = len(free)
    for j, n in enumerate(free): T[[0, 1] if n == "f" else names[n], j] = 1
    if "f" in free: r.cam[:2] = r.cam[:2].mean()
    for it in range(most):
        X = X0 + D @ full; Y = (r.R[k] @ (X - r.p[k])[..., None])[..., 0]; u, J = project_d(r.cam, Y, r.fish); e = u - r.px; P = np.concatenate([np.cross(Y[:, None], J), J], 2); L = np.concatenate([lens_d(r.cam, Y, r.fish) @ T, J @ (r.R[k] @ D[:, :, cols])], 2); N, g = normal(r.off, e, np.concatenate([P, L], 2), size)
        A, B, F, ga_, gl = N[:, :6, :6], N[:, :6, 6:], N[:, 6:, 6:], g[:, :6], g[:, 6:]; AB = np.linalg.solve(A, B); Ag = np.linalg.solve(A, ga_[..., None])[..., 0]; S = (F - B.transpose(0, 2, 1) @ AB).sum(0); h = gl - (B.transpose(0, 2, 1) @ Ag[..., None])[..., 0]; x = -np.linalg.solve(S, h.sum(0)); r.cam = r.cam + T @ x[:nl]; full[cols] += x[nl:]
        d = -(Ag + AB @ x); d *= np.minimum(1, .2 / np.maximum(np.abs(d).max(1), 1e-12))[:, None]; dR = Rot.from_rotvec(d[:, :3]).as_matrix(); t = -(r.R @ r.p[..., None]); r.R = dR @ r.R; t = (dR @ t)[..., 0] + d[:, 3:]; r.p = -(r.R.transpose(0, 2, 1) @ t[..., None])[..., 0]
        if it > 3 and np.abs(x / np.sqrt(np.diag(np.linalg.inv(S)))).max() < .02: break
    b = ((r.t - r.t[0]) // block).astype(int); Si = np.linalg.inv(S); H = np.stack([h[b == i].sum(0) for i in np.unique(b)]); return r, full, Si @ (H.T @ H) @ Si * len(H) / max(1, len(H) - 1), float(np.sqrt(np.mean(np.minimum((e**2).sum(1), 9)) / 2)), it + 1

def ready(name, half=True):  # corners with the inward number taken off, poses from the given camera without its sideways terms
    r = poses(Rec(name, half), 3)
    if r.tags and not (name.startswith("cb") or "checker" in name): r.inward = inward_number(r); r.px = r.px - shrink(r) * r.inward[0]; r = poses(r, 2)
    if not r.fish: r.cam = r.cam.copy(); r.cam[6:8] = 0; r = poses(r, 3)
    return r

def lens(r, believe=1.):
    """The lens with the board's shape as far as the pictures can tell it. believe: mm, by about how much a board may differ from its file. The shape found is drawn towards zero by its own error (from blocks) against that, then the camera is solved again with the shape kept: where the
    pictures cannot tell the shape, none is invented. believe = 0: the board is taken as in its file."""
    free = free_of(r.fish)
    if not believe: q, s, C, px, _ = solve(r, free); return q, s, C, px, s, np.zeros(11)
    q, s, C, px, _ = solve(r, free, SHAPE); Cs = C[len(free):, len(free):]; kept = believe**2 * np.linalg.solve(believe**2 * np.eye(11) + Cs, s); q2, _, C2, px2, _ = solve(q, free, at=kept); return q2, kept, C2, px2, s, np.sqrt(np.diag(Cs))

if __name__ == "__main__":
    for n in sys.argv[1:]:
        r = ready(n); T = (r.t - r.t[0]) / (r.t[-1] - r.t[0] + 1e-9); print(f"{n}: {len(r.t)} boards" + (f", inward {r.inward[0]:.2f} px" if hasattr(r, "inward") else ""))
        for name, b in (("board as in the file", 0.), ("shape as far as seen", 1.)):
            o = [lens(part(r, K), b) for K in (np.arange(len(r.t)), np.where(T < .5)[0], np.where(T >= .5)[0])]; q, s, C, px, raw, sd = o[0]; c = q.cam; e = np.sqrt(np.diag(C)); print(f"  {name}: f {c[0]:.1f} +- {e[0]:.1f}, middle {c[2]:.1f} {c[3]:.1f} +- {e[1]:.1f} {e[2]:.1f}, px {px:.4f}; halves f {o[1][0].cam[0]:.1f} {o[2][0].cam[0]:.1f}, middle {o[1][0].cam[2:4].round(1)} {o[2][0].cam[2:4].round(1)}")
            if b: print(f"     shape found {raw.round(2)}\n     its error   {sd.round(2)}\n     shape used  {s.round(2)}\n     halves used {o[1][1].round(2)}\n                 {o[2][1].round(2)}", flush=True)
