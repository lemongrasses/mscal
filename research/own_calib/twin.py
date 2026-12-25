"""Research only (docs/adr/0012): a simulated twin of a real recording. Same movement, same picture and IMU times, same corners in every picture, but made from an exact path, so the answer is known.
The gyro's rate is a smooth curve through the real one, and the attitude is that rate integrated in steps of 1 ms. So the simulated gyro is right by construction and no rate is ever worked out from two attitudes (KI-60). The IMU's place is one
spline of the 5th order; its second derivative gives the accelerometer. self_check() measures both against the path. Faults are added on purpose and named in make()."""
from chain import *
from scipy.interpolate import BSpline, make_interp_spline
from scipy.ndimage import gaussian_filter1d
from scipy.sparse import diags
from scipy.sparse.linalg import spsolve
import copy

class Twin:
    H = .001
    def __init__(s, name, half=True):
        r = Rec(name, half); u = np.arange(len(r.imu)); s.evened = bool(np.std(np.diff(r.imu[:, 0])) > .001)
        if s.evened: r.imu = r.imu.copy(); r.imu[:, 0] = np.polyval(np.polyfit(u, r.imu[:, 0], 1), u)  # stamps taken on arrival (KI-21), steps of 0.3 to 34 ms: no smooth rate goes through them. The movement stays, the fault goes
        r = s.r = prepared(r); D, f, p, C = held(r); x = lever(D, f, p, C); s.name = name; I = f["I"]
        s.R_ci, s.t_ci, s.shift, s.bg, s.ba, s.cam = f["R_ci"], x["t_ci"], f["shift_s"], np.array(f["bias"]), np.array(x["accel_bias"]), r.cam.copy(); s.g = x["g"] / np.linalg.norm(x["g"]) * gravity_of(name)
        ti, W, a = r.imu[:, 0], r.imu[:, 1:4] - s.bg, r.imu[:, 4:7] - s.ba; tp = D.t[I] + s.shift; s.t0, s.t1 = max(ti[0], tp[0] - .4) + .01, min(ti[-1], tp[-1] + .4) - .01; s.rate = make_interp_spline(ti, gaussian_filter1d(W, 1., axis=0), k=3); s.start = np.eye(3)
        u = np.r_[[s.t0] * 4, np.arange(s.t0 + 10, s.t1 - 5, 10), [s.t1 + .05] * 4]; n = len(u) - 4; c = np.zeros((n, 3)); s.slow = BSpline(u, c, 3)
        for _ in range(4):  # the pure integral drifts away from the pictures by some degrees: a slow turning is added to the rate, one knot in 10 s, so that it follows them (least squares, board's axes)
            s._integrate(); E = Rot.from_matrix(f["R"] @ s.attitude(tp).transpose(0, 2, 1)).as_rotvec(); t5 = s.tt[::5]; J = np.cumsum(s.Q[::5][:, :, None, :] * BSpline.design_matrix(np.minimum(t5, s.t1), u, 3).toarray()[:, None, :, None], 0) * 5 * s.H; J = J[np.clip(np.searchsorted(t5, tp) - 1, 0, len(t5) - 1)].reshape(len(tp), 3, -1); J = np.concatenate([J, np.repeat(np.eye(3)[None], len(tp), 0)], 2); w = np.ones(len(E))
            for _ in range(5): x = np.linalg.lstsq((J * w[:, None, None]).reshape(-1, J.shape[2]), (E * w[:, None]).ravel(), rcond=None)[0]; e = np.linalg.norm(E - J @ x, axis=1); w = 1 / np.sqrt(np.maximum(e, np.median(e)))
            c = c + x[:-3].reshape(n, 3); s.slow = BSpline(u, c, 3); s.start = Rot.from_rotvec(x[-3:]).as_matrix() @ s.start
        s._integrate(); u = np.r_[[s.t0] * 6, np.arange(s.t0 + .1, s.t1 - .05, .1), [s.t1] * 6]; k = (ti > s.t0) & (ti < s.t1); q = (tp > s.t0) & (tp < s.t1)
        B0 = BSpline.design_matrix(tp[q], u, 5); d1 = lambda u, n, o: diags([-o / (u[o + 1:o + n] - u[1:n]), o / (u[o + 1:o + n] - u[1:n])], [0, 1], shape=(n - 1, n)); n = len(u) - 6; B2 = BSpline.design_matrix(ti[k], u[2:-2], 3) @ d1(u[1:-1], n - 1, 4) @ d1(u, n, 5)
        P = p[q] + s.attitude(tp[q]) @ (s.R_ci.T @ s.t_ci); F = np.einsum("nij,nj->ni", s.attitude(ti[k]), a[k]) + s.g; w0, w2 = 1 / .001**2, 1 / .15**2; s.path = BSpline(u, spsolve((w0 * B0.T @ B0 + w2 * B2.T @ B2 + 1e-6 * diags([np.ones(n)], [0])).tocsc(), w0 * B0.T @ P + w2 * B2.T @ F), 5); s.acc = s.path.derivative(2)
    def w(s, t): return s.rate(t) + s.slow(np.clip(t, s.t0, s.t1))
    def _integrate(s): s.tt = np.arange(s.t0, s.t1 + .02, s.H); s.Q = s.start @ cumulative_mid(s.w(s.tt[:-1] + s.H / 2) * s.H)
    def attitude(s, t): i = np.clip(((t - s.t0) / s.H).astype(int), 0, len(s.tt) - 1); h = t - s.tt[i]; return s.Q[i] @ Rot.from_rotvec(s.w(s.tt[i] + h / 2) * h[:, None]).as_matrix()  # IMU to board
    def make(s, seed=0, corners=.15, smooth=.18, together=1., inward=(0., 0.), gyro=.001, accel=.01, scale=0., delay=0., focal=0., middle=(0., 0.), k1=0., bend=0., axes=(0., 0.)):
        """corners: px, drawn anew for each. smooth: px, a bend of the whole picture that keeps its form for about `together` seconds (0: anew in each picture). inward: px, middle and scatter over the tags. gyro, accel: noise of a sample. scale: the accelerometer
        reads (1 + scale) times. delay: s, its true time is later than its stamp. focal, middle: the calibration GIVEN is wrong by this share, by these px; k1: its first distortion value is off by this much; the pictures are made with the right one.
        bend: mm, the board's middle stands out by this much and nobody knows. axes: gyro and accelerometer read through a matrix whose nine entries are off by this much (shares: scale of each axis, and axes not square to each other)."""
        g = np.random.default_rng(seed); r = copy.copy(s.r); m = s.r.imu[(s.r.imu[:, 0] > s.t0) & (s.r.imu[:, 0] < s.t1 - max(delay, 0) - .001)]; ti = m[:, 0]; tq = ti + delay; f = np.einsum("nji,nj->ni", s.attitude(tq), s.acc(tq) - s.g)
        M = [np.eye(3) + v * np.random.default_rng([seed, 7, j]).standard_normal((3, 3)) for j, v in enumerate(axes)]; r.imu = np.c_[ti, s.w(ti) @ M[0].T + s.bg + gyro * g.standard_normal((len(ti), 3)), (1 + scale) * f @ M[1].T + s.ba + accel * g.standard_normal((len(ti), 3))]
        K = np.where((s.r.t + s.shift > s.t0) & (s.r.t + s.shift < s.t1))[0]; q = np.concatenate([np.arange(s.r.off[k], s.r.off[k + 1]) for k in K]); r.t, r.n, r.ids, r.X = s.r.t[K], s.r.n[K], s.r.ids[q], s.r.X[q]; r.off = np.r_[0, np.cumsum(r.n)]
        A = s.attitude(r.t + s.shift); r.R = s.R_ci @ A.transpose(0, 2, 1); r.p = s.path(r.t + s.shift) - A @ (s.R_ci.T @ s.t_ci); s.truth = r.R.copy(), r.p.copy(); k = np.repeat(np.arange(len(r.t)), r.n); r.cam = s.cam.copy(); c = (s.r.X.max(0) + s.r.X.min(0))[:2] / 2; e = (r.X[:, :2] - c) / np.abs(s.r.X[:, :2] - c).max(0)
        up = np.c_[np.zeros((len(e), 2)), -bend * 1e-3 * (1 - (e**2).sum(1) / 2) * np.sign(r.p[:, 2].mean())]; px = project(s.cam, np.einsum("nij,nj->ni", r.R[k], r.X - up - r.p[k]), r.fish); B = np.c_[e, e[:, 0] * e[:, 1], e**2]; Z = g.standard_normal((len(r.t), 5, 2))
        if together: Z = gaussian_filter1d(Z, together / r.dt / 2, axis=0, mode="wrap"); Z /= Z.std(0)
        if inward[0] or inward[1]: px = px + shrink(r) * np.repeat(inward[0] + inward[1] * g.standard_normal(len(px) // 4), 4)[:, None]
        r.px = px + corners * g.standard_normal(px.shape) + np.einsum("ni,nij->nj", B, Z[k]) * smooth / 2.2
        r.cam[:2] *= 1 + focal; r.cam[2:4] += middle; r.cam[4] += k1; return r
    def self_check(s):  # the rate against the attitude, the accelerometer against the path, both by plain differences over 1 ms
        t = np.linspace(s.t0 + .1, s.t1 - .1, 4000); h = .0005; w = Rot.from_matrix(s.attitude(t - h).transpose(0, 2, 1) @ s.attitude(t + h)).as_rotvec() / (2 * h); a = (s.path(t + .002) - 2 * s.path(t) + s.path(t - .002)) / .002**2
        still = np.linalg.norm(s.w(t), axis=1) < .05; return dict(rate_worst=float(np.abs(w - s.w(t)).max()), rate_slow_rows=int(still.sum()), rate_slow_zero=int((np.linalg.norm(w[still], axis=1) == 0).sum()), accel_worst=float(np.abs(a - s.acc(t)).max()))
    def like(s):  # how far the twin's path is from the recording's: places (mm), turning (deg)
        r = s.r; ok = (r.t + s.shift > s.t0) & (r.t + s.shift < s.t1) & (r.n == r.n.max()); A = s.attitude(r.t[ok] + s.shift); return float(np.median(np.linalg.norm(s.path(r.t[ok] + s.shift) - A @ (s.R_ci.T @ s.t_ci) - r.p[ok], axis=1)) * 1e3), float(np.degrees(np.median(Rot.from_matrix(r.R[ok] @ A @ s.R_ci.T).magnitude())))

def times(p, q):  # quaternions, x y z w
    a, b, c, d = np.moveaxis(p, -1, 0); x, y, z, w = np.moveaxis(q, -1, 0); return np.stack([d*x + a*w + b*z - c*y, d*y - a*z + b*w + c*x, d*z + a*y - b*x + c*w, d*w - a*x - b*y - c*z], -1)

def cumulative_mid(v):  # attitudes after each of the small turns v: products within blocks, all blocks at once, then the blocks one after the other
    m = int(np.ceil(np.sqrt(len(v)))); q = np.zeros((m * m, 4)); q[:, 3] = 1; q[:len(v)] = Rot.from_rotvec(v).as_quat(); q = q.reshape(m, m, 4)
    for j in range(1, m): q[:, j] = times(q[:, j - 1], q[:, j])
    a = np.array([[0, 0, 0, 1.]])
    for i in range(m): q[i] = times(np.repeat(a, m, 0), q[i]); a = q[i, -1:] / np.linalg.norm(q[i, -1])
    return Rot.from_quat(np.r_[[[0, 0, 0, 1.]], q.reshape(-1, 4)[:len(v)]]).as_matrix()
