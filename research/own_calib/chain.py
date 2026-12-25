"""Research only (docs/adr/0012): the gyro attitude method on compact recordings, with the parts of our own that are on trial. Steps 1 to 3 are those of ../camera_imu/gyroatt.py, used as they are.
  prepared()  corners with the recording's own inward number taken off (idea 3, the simple form), every picture's pose from them
  start()     turning, bias and time shift from the pictures' turning; no result of another program is needed
  lever()     the last step with more unknowns: the focal length, the accelerometer's scale by the size of gravity, the time between accelerometer and gyro. Each is a switch"""
import copy, os, sys; sys.path[:0] = [os.path.dirname(os.path.abspath(__file__)), os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "camera_imu")]
from own import *
import gyroatt as ga
from scipy.spatial.transform import Rotation as Rot
ga.ROT_FLOOR, ga.LEVER_FLOOR = .02, .002  # as the program
G0 = dict(euroc=9.807, tum=9.8073)  # local gravity, m/s2; the rig's is 9.788
def gravity_of(name): return next((v for k, v in G0.items() if name.startswith(k)), 9.788)

def rows(r, cam):  # residual of every corner, px, and where it lies in the camera's frame
    k = np.repeat(np.arange(len(r.t)), r.n); Y = (r.R[k] @ (r.X - r.p[k])[..., None])[..., 0]; return project(cam, Y, r.fish) - r.px, Y

def normal(off, e, J, size=3.):  # each picture's normal equations; a corner counts less from `size` times the picture's middle misfit on
    N = np.empty((len(off) - 1, J.shape[2], J.shape[2])); g = np.empty((len(off) - 1, J.shape[2]))
    for k, c in groups(off):
        v = e[c]; m = np.sqrt((v * v).sum(2)); w = np.minimum(1, size * np.median(m, 1)[:, None] / np.maximum(m, 1e-9)); Q = J[c]; W = (Q * w[..., None, None]).reshape(len(k), -1, J.shape[2]).transpose(0, 2, 1); N[k] = W @ Q.reshape(len(k), -1, J.shape[2]); g[k] = (W @ v.reshape(len(k), -1, 1))[..., 0]
    return N, g

def poses(r, it=4):  # every picture's pose again, all at once, from the pose it has
    k = np.repeat(np.arange(len(r.t)), r.n)
    for _ in range(it):
        Y = (r.R[k] @ (r.X - r.p[k])[..., None])[..., 0]; u, J = project_d(r.cam, Y, r.fish); e = u - r.px; N, g = normal(r.off, e, np.concatenate([np.cross(Y[:, None], J), J], 2)); d = -np.linalg.solve(N, g[..., None])[..., 0]
        d *= np.minimum(1, .2 / np.maximum(np.abs(d).max(1), 1e-12))[:, None]; dR = Rot.from_rotvec(d[:, :3]).as_matrix(); T = -(r.R @ r.p[..., None]); r.R = dR @ r.R; T = (dR @ T)[..., 0] + d[:, 3:]; r.p = -(r.R.transpose(0, 2, 1) @ T[..., None])[..., 0]
    r.C = np.linalg.inv(N); r.rms = np.sqrt(np.add.reduceat((e**2).sum(1), r.off[:-1]) / (2 * r.n)); return r

def shrink(r):  # for each corner the way it moves when its tag's sides all move in by 1 px
    k = np.repeat(np.arange(len(r.t)), r.n); e = 1e-3; at = lambda X: project(r.cam, np.einsum("nij,nj->ni", r.R[k], X - r.p[k]), r.fish)
    u = at(r.X); a = at(r.X + [e, 0, 0]) - u; b = at(r.X + [0, e, 0]) - u; a /= np.linalg.norm(a, axis=1)[:, None]; b /= np.linalg.norm(b, axis=1)[:, None]; c = r.ids % 4; return a * SX[c][:, None] + b * SY[c][:, None]

def inward_number(r):  # px: the middle over the tags of whole boards, and its scatter
    e = rows(r, r.cam)[0]; D = shrink(r).reshape(-1, 4, 2); D = (D - D.mean(1, keepdims=True)).reshape(-1, 8); e = e.reshape(-1, 4, 2); e = (e - e.mean(1, keepdims=True)).reshape(-1, 8)
    s = (-(D * e).sum(1) / (D**2).sum(1))[np.repeat(r.n == r.n.max(), r.n // 4)]; return float(np.median(s)), float(1.4826 * np.median(np.abs(s - np.median(s))))

def prepared(r, number=True):  # number: the inward number taken off
    r = poses(r, 3)
    if number: r.inward = inward_number(r); r.px = r.px - shrink(r) * r.inward[0]; r = poses(r, 3)
    return r

def cumulative(t, W): return ga.attitude(t, W, np.zeros(3))[0]
def start(r, gap=.25):  # -> misfit (rad), shift, R_ci, gyro bias
    ti, W = r.imu[:, 0], r.imu[:, 1:4]; M = cumulative(ti, W); best = None; k = max(1, int(round(gap / r.dt))); a = np.arange(len(r.t) - k); a = a[(np.abs(r.t[a + k] - r.t[a] - k * r.dt) < .02) & (r.n[a] > 60) & (r.n[a + k] > 60)]
    c = -Rot.from_matrix(r.R[a + k] @ r.R[a].transpose(0, 2, 1)).as_rotvec(); h = r.t[a + k] - r.t[a]
    for sh in np.arange(-.06, .0601, .002):
        ok = (r.t[a] + sh > ti[0]) & (r.t[a + k] + sh < ti[-1]); j = [np.searchsorted(ti, r.t[q[ok]] + sh) for q in (a, a + k)]; v = Rot.from_matrix(M[j[0]].transpose(0, 2, 1) @ M[j[1]]).as_rotvec(); b = np.zeros(3); w = np.ones(ok.sum())
        for _ in range(6): R = Rot.align_vectors(c[ok], v - b * h[ok][:, None], weights=w)[0]; q = v - R.inv().apply(c[ok]); b = np.median(q / h[ok][:, None], 0); e = np.linalg.norm(q - b * h[ok][:, None], axis=1); w = 1 / np.maximum(e, np.median(e))
        if best is None or np.median(e) < best[0]: best = np.median(e), sh, R.as_matrix(), b
    return best

class Light:  # what gyroatt.py's turning fit and my last step read, taken from a recording whose poses are solved; all pictures at once
    def __init__(d, r, min_corners=12):
        k = np.where(r.n >= min_corners)[0]; d.k, d.t, d.Rtc, d.p, d.C, d.n = k, r.t[k], r.R[k].transpose(0, 2, 1), r.p[k], r.C[k], r.n[k]; d.ti, d.w, d.a, d.dt, d.f = r.imu[:, 0], r.imu[:, 1:4], r.imu[:, 4:7], float(r.dt), r.cam[:2].mean(); d.mid = (np.add.reduceat(r.X, r.off[:-1]) / r.n[:, None])[k]

def place(r, D, f, it=3):  # the camera's place with the attitude held, and its covariance per px^2, board's axes: gyroatt.place for all pictures at once, in the picture instead of on the ray
    K = D.k[f["I"]]; q = np.concatenate([np.arange(r.off[a], r.off[a + 1]) for a in K]); off = np.r_[0, np.cumsum(r.n[K])]; k = np.repeat(np.arange(len(K)), r.n[K]); X, px = r.X[q], r.px[q]; R = (f["R"] @ f["R_ci"].T).transpose(0, 2, 1); p = D.p[f["I"]].copy()
    for _ in range(it): u, J = project_d(r.cam, (R[k] @ (X - p[k])[..., None])[..., 0], r.fish); N, g = normal(off, u - px, -J @ R[k]); p = p - np.linalg.solve(N, g[..., None])[..., 0]
    return p, np.linalg.inv(N)

def held(r, guess=None, seg=10.):  # steps 1 and 2 -> data, fit of the turning, places, their covariances. guess: a fit of the turning to begin with
    D = Light(r); b, sh, R = (guess["bias"], guess["shift_s"], guess["R_ci"]) if guess else (lambda q: (q[3], q[1], q[2]))(start(r)); f = ga.fit_attitude(D, R, b, sh, seg=seg); p, C = place(r, D, f); return D, f, p, C

def changed(r, v):  # the same recording as if the camera's values had been given otherwise: focal length shorter by the share v["focal"], middle at cx - v["cx"], cy - v["cy"] (px), first distortion values less by v["k1"], v["k2"]; its poses again
    e = v.get("focal", 0.); q = copy.copy(r); q.cam = r.cam.copy(); q.cam[:2] /= 1 + e; q.cam[2] -= v.get("cx", 0.); q.cam[3] -= v.get("cy", 0.); q.cam[4] -= v.get("k1", 0.); q.cam[5] -= v.get("k2", 0.); m = np.add.reduceat(r.X, r.off[:-1]) / r.n[:, None]; z = ((m - r.p) * r.R[:, 2]).sum(1)
    d = np.stack([-v.get("cx", 0.) / r.cam[0] * z, -v.get("cy", 0.) / r.cam[1] * z, z * e / (1 + e)], 1); q.R, q.p = r.R.copy(), r.p + (d[:, None] @ r.R)[:, 0]; return poses(q, 3)

def triples(D, f, p, C, sel=None):  # the equations of step 3 as gyroatt.py sets them up: A (arm, gravity, bias), y, the three pictures of each, second differences of a path at the pictures
    o = ga.lever(D, f, p, C, raw=True, sel=sel); t = D.t[f["I"]]; ia, ib, ic = (np.searchsorted(t, o[k]) for k in ("ta", "tb", "tc")); D1, D2 = (o["tb"] - o["ta"])[:, None], (o["tc"] - o["tb"])[:, None]
    return o["A"], o["y"], (ia, ib, ic), (D1, D2), lambda z: (z[ic] - z[ib]) / D2 - (z[ib] - z[ia]) / D1

def lever(D, f, p, C, lens=None, g0=None, scale=0., delay=False, tilt=0., sel=None, prior=None, more=None):
    """Step 3. Every part is a switch:
    lens: name -> (h, the same four things worked out with that camera value less by h). Unknown: by how much the given value is too large ("focal": a share; "cx", "cy": px; "k1", "k2"). What a wrong one does to the places AND to the turning is taken from the difference of the two, so
          it holds for a wide lens as well. prior: name -> (value expected, about how far off that may be).
    g0: gravity's true size; the accelerometer then reads (1 + scale) times too much. scale: by about how much that may be, a share (0: anything goes). It matters where gravity hardly turns in the IMU: bias and scale cannot be told apart there.
    delay: s, the accelerometer's true time is later than its stamp by this much.
    tilt: deg. The attitude of each stretch comes from the pictures and may be off by about this much; the accelerometer, which feels where down is, corrects it. Turning a whole stretch (attitude and places) is the same as giving it a direction of gravity of its
          own, so that is what is solved for: two small angles for every stretch.
    more: name -> (what the accelerometer would read too much for one unit of it, a row for every IMU sample, m/s2; about how large it may be). See imu_faults().
    -> t_ci, place (mm, the camera in the IMU's axes), and for every unknown its value and its stated error (blocks of 2 s)"""
    A, y, (ia, ib, ic), (D1, D2), second = triples(D, f, p, C, sel); t = D.t[f["I"]]; A = [A]; names = []
    if g0: A.append((y + second(p))[..., None]); names.append("scale")
    if delay: A.append(((triples(shifted(D, .001), f, p, C, sel)[1] - triples(shifted(D, -.001), f, p, C, sel)[1]) / .002)[..., None]); names.append("delay")
    if more:
        E = object.__new__(type(D)); E.__dict__.update(D.__dict__); E.a = 0 * D.a; zero = triples(E, f, p, C, sel)[1]
        for n, (a, _) in more.items(): E.a = a; A.append((triples(E, f, p, C, sel)[1] - zero)[..., None]); names.append(n)
    lens = lens or {}; first = 9 + len(names); q = lambda I, a, c: I[a].astype(np.int64) * 1000000 + I[c]
    if lens:
        T = {n: triples(*O, sel=sel) for n, (h, O) in lens.items()}; K = {n: q(O[0].k[O[1]["I"]], T[n][2][0], T[n][2][2]) for n, (h, O) in lens.items()}; K0 = q(D.k[f["I"]], ia, ic); both = K0
        for v in K.values(): both = np.intersect1d(both, v)
        at = lambda k: (lambda o: o[np.searchsorted(k, both, sorter=o)])(np.argsort(k)); u = at(K0); A, y, ia, ib, ic, D1, D2 = [a[u] for a in A], y[u], ia[u], ib[u], ic[u], D1[u], D2[u]; dA = [(T[n][0][at(K[n])] - A[0]) / h for n, (h, _) in lens.items()]; dy = [(T[n][1][at(K[n])] - y) / h for n, (h, _) in lens.items()]; A.append(np.zeros((len(y), 3, len(lens)))); names += list(lens)
    n0 = 9 + len(names); G = f["g"][ia]; ns = G.max() + 1; A = np.concatenate(A, 2); s = lambda v: (v[:, 0]**2)[:, None, None]; Cy = s(1 / D1) * C[ia] + s(1 / D1 + 1 / D2) * C[ib] + s(1 / D2) * C[ic] + (ga.LEVER_FLOOR / ga.PX)**2 * np.eye(3); L = np.linalg.inv(np.linalg.cholesky(Cy)); A = L @ A; y = np.einsum("nij,nj->ni", L, y)
    dA, dy = ([L @ v for v in dA], [np.einsum("nij,nj->ni", L, v) for v in dy]) if lens else ([], [])
    w = np.ones(len(y)); x = last = None; A0 = A; many = max(1., len(y) / max(1., t[-1] - t[0])); m = 1.
    for _ in range(60):
        for j in range(len(lens)): A0[:, :, first + j] = 0 if x is None else np.einsum("nij,j->ni", dA[j], x[:9]) - dy[j]
        if tilt and x is not None:  # columns for the two angles of every stretch, square to gravity as found so far
            u = x[3:6] / np.linalg.norm(x[3:6]); E = np.linalg.svd(u[None])[2][1:].T; T = np.zeros((len(y), 3, 2 * ns)); T[np.arange(len(y))[:, None], :, 2 * G[:, None] + np.arange(2)] = (A0[:, :, 3:6] @ E * np.linalg.norm(x[3:6])).transpose(0, 2, 1); A = np.concatenate([A0, T], 2)
        N = np.einsum("n,nki,nkj->ij", w, A, A); b = np.einsum("n,nki,nk->i", w, A, y)
        if lens and x is None: N[range(first, n0), range(first, n0)] = 1
        sure = lambda size: many * (m / .888 / size)**2 / 3  # what is known beforehand, counted as often as the triples overlap
        if A.shape[2] > n0: j = np.arange(n0, A.shape[2]); N[j, j] += sure(np.radians(tilt))
        if g0 and scale: N[9, 9] += sure(scale)
        for n, (_, size) in (more or {}).items(): j = 9 + names.index(n); N[j, j] += sure(size)
        for j, n in enumerate(lens):
            if prior and n in prior and x is not None: at0, size = prior[n]; N[first + j, first + j] += sure(size); b[first + j] += sure(size) * at0
        if g0 and x is not None: u = np.zeros(len(b)); u[3:6] = x[3:6] / np.linalg.norm(x[3:6]); k = 1e6 * N[3, 3]; N = N + k * np.outer(u, u); b = b + k * u * g0  # the size of gravity is known, its direction is not
        x = np.linalg.solve(N, b); e = np.linalg.norm(np.einsum("nij,j->ni", A, x) - y, axis=1); m = np.median(e)
        if last is not None and len(last) == len(x) and np.abs(x - last)[:n0].max() < 1e-8: break
        last = x; w = np.minimum(1, 1.5 * m / np.maximum(e, 1e-12))  # weighed down, never left out (as the program since its 1.1): with a limit two answers millimetres apart can both hold
    Ni = np.linalg.inv(N); cov = Ni @ ga.blocks(np.einsum("n,nij,ni->nj", w, A, np.einsum("nij,j->ni", A, x) - y), t[ia], 2.0) @ Ni; sd = np.sqrt(np.diag(cov)); v = dict(zip(names, x[9:n0])); v.update(tilts=np.degrees(x[n0:]).reshape(-1, 2)) if tilt else None; v = {k: -q if k == "delay" else q for k, q in v.items()}
    return dict(t_ci=x[:3], place=-1e3 * f["R_ci"].T @ x[:3], place_std=1e3 * np.sqrt(np.diag(f["R_ci"].T @ cov[:3, :3] @ f["R_ci"])), gravity=float(np.linalg.norm(x[3:6])), g=x[3:6], accel_bias=x[6:9], left=float(m), n=len(y), sd=dict(zip(names, sd[9:n0])), **v)

def imu_faults(D, bias, axes=.005, size=.01):  # for `more`: the accelerometer's axes (each reading a share of another: nine shares, about `axes`), and its three sensors not in one place (y's and z's place against the middle of the three, m, about `size`)
    o = {}; w = D.w - bias; al = np.gradient(w, D.ti, axis=0); I = np.eye(3)
    if axes:
        for i in range(3):
            for j in range(3): o["axes_" + "xyz"[i] + "xyz"[j]] = (D.a[:, j:j + 1] * I[i], axes)
    if size:
        for j in range(3):
            v = np.cross(al, I[j]) + np.cross(w, np.cross(w, I[j]))  # what a sensor displaced by 1 m along axis j feels
            for i in (1, 2): o["size_" + "xyz"[i] + "xyz"[j]] = (v[:, i:i + 1] * I[i] - v[:, :1] * I[0], size)
    return o

STEP = dict(focal=.004, cx=5., cy=5., k1=.01, k2=.02); FINE = dict(focal=2e-4, cx=.3, cy=.3, k1=5e-4, k2=1e-3)
def found(r, what=("focal",), H=None, most=6, prior=None, **parts):  # prior: name -> about how far the given value may be off
    H = H or held(r); v = {n: 0. for n in what}
    add = lambda v, d: {n: (1 + v[n]) * (1 + d[n]) - 1 if n == "focal" else v[n] + d[n] for n in v}
    for k in range(most):
        O = {n: (STEP[n], held(changed(r, add(v, {m: STEP[n] * (m == n) for m in v})), H[1])) for n in v}; x = lever(*H, lens=O, prior={n: (-v[n], size) for n, size in (prior or {}).items() if n in v}, **parts); d = {n: float(x[n]) for n in v}; done = all(abs(d[n]) < FINE[n] for n in v)
        if done or k == most - 1: break
        v = add(v, d); H = held(changed(r, v), H[1])
    x.update(total=add(v, d), base=v, rounds=k + 1, settled=done); return x, H, O

def shifted(D, d):  # the accelerometer's values as they were at the time of the gyro's, if their true time is d later than their stamp
    if not d: return D
    E = object.__new__(type(D)); E.__dict__.update(D.__dict__); E.a = np.stack([np.interp(D.ti - d, D.ti, D.a[:, k]) for k in range(3)], 1); return E
