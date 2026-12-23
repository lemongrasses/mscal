"""Research only. "Gyro attitude" method, linear apart from the attitude fit (docs/evidence/camera_imu_methods.md):
 1. every picture's rotation is compared with the attitude integrated from the gyro over SEG seconds (one free attitude per
    segment, one R_ci, one bias, one shift), weighed by the rotation's own covariance. Pictures lost in a swing cost nothing:
    the ones before and after still measure all of its turning.
 2. the board's place is solved again from the corners with that attitude held (3 unknowns instead of 6).
 3. the lever arm from pre-integrated triples as mscal does, each weighed by the place's covariance."""
import numpy as np, cv2
from scipy.spatial.transform import Rotation as Rot

def skew(v):
    v = np.asarray(v); O = np.zeros(v.shape[:-1])
    return np.stack([np.stack([O, -v[..., 2], v[..., 1]], -1), np.stack([v[..., 2], O, -v[..., 0]], -1), np.stack([-v[..., 1], v[..., 0], O], -1)], -2)

class Data:
    def __init__(s, d, min_corners=12, keep=None):
        c = d["camera"]; K = c["intrinsics"]; s.f = 0.5 * (K["fx"] + K["fy"])
        Km = np.array([[K["fx"], 0, K["cx"]], [0, K["fy"], K["cy"]], [0, 0, 1.0]]); D = np.array(c["distortion"]["coefficients"], float)
        P = [p for i, p in enumerate(d["poses"]) if len(p["ids"]) >= min_corners and (keep is None or keep[i])]
        s.t = np.array([p["t"] for p in P]); s.Rtc = np.array([p["R_ct"] for p in P]).transpose(0, 2, 1); s.p = np.array([p["p_tc"] for p in P])
        s.X = [np.array(p["X"]) for p in P]; s.n = np.array([len(p["ids"]) for p in P])
        fish = c["model"] == "pinhole-equi"
        s.x = []
        for p in P:
            px = np.array(p["px"], float).reshape(-1, 1, 2)
            s.x.append((cv2.fisheye.undistortPoints(px, Km, D) if fish else cv2.undistortPoints(px, Km, D))[:, 0])
        m = np.array(d["imu"]); s.ti, s.w, s.a = m[:, 0], m[:, 1:4], m[:, 4:7]
        s.dt = d["frame_dt"]
        # Covariance of each pose (camera frame: rotation, translation), per px^2 of corner noise.
        s.C = np.empty((len(P), 6, 6)); s.rms = np.empty(len(P))
        for i in range(len(P)):
            Y = (s.X[i] - s.p[i]) @ s.Rtc[i]  # points in the camera frame
            J, r = s._jac(i, Y)
            s.C[i] = np.linalg.inv(J.T @ J); s.rms[i] = np.sqrt((r ** 2).mean())
    def _jac(s, i, Y):
        # Tangent plane of the observed ray, in px; so it holds for a fisheye too.
        b = np.c_[s.x[i], np.ones(len(Y))]; b /= np.linalg.norm(b, axis=1)[:, None]
        h = np.where(np.abs(b[:, :1]) < 0.9, [[1.0, 0, 0]], [[0, 1.0, 0]])
        e1 = h - b * (b * h).sum(1)[:, None]; e1 /= np.linalg.norm(e1, axis=1)[:, None]; e2 = np.cross(b, e1)
        n = np.linalg.norm(Y, axis=1)
        E = np.stack([e1, e2], 1) * (s.f / n)[:, None, None]          # 2x3 per corner
        r = np.einsum("nij,nj->ni", E, Y)
        Jt = E; Jr = -np.einsum("nij,njk->nik", E, skew(Y))           # exp(n) Y
        return np.concatenate([Jr, Jt], 2).reshape(-1, 6), r.reshape(-1)

def blocks(g, t, size=1.0):
    _, k = np.unique(((t - t[0]) // size).astype(int), return_inverse=True); G = np.zeros((k.max() + 1, g.shape[1])); np.add.at(G, k, g)
    return G.T @ G

CONING = True
PX = 0.5              # corner error the floors are stated for
ROT_FLOOR = 0.0       # deg: what the integrated gyro is good for
LEVER_FLOOR = 0.0     # m/s: the same for a triple
def attitude(t, w, b):  # cumulative attitude and its integral at the gyro samples
    dt = np.diff(t); r = (0.5 * (w[1:] + w[:-1]) - b) * dt[:, None]
    if CONING: r = r + np.cross(w[:-1] - b, w[1:] - b) * (dt ** 2 / 12)[:, None]  # the axis turns between two samples (second Magnus term)
    q = Rot.from_rotvec(r).as_quat(); Q = np.empty((len(t), 4)); Q[0] = (0, 0, 0, 1)
    x, y, z, s = 0.0, 0.0, 0.0, 1.0
    for k, (a, b_, c, d) in enumerate(q.tolist()):
        x, y, z, s = s*a + x*d + y*c - z*b_, s*b_ - x*c + y*d + z*a, s*c + x*b_ - y*a + z*d, s*d - x*a - y*b_ - z*c
        Q[k + 1] = (x, y, z, s)
    M = Rot.from_quat(Q).as_matrix()
    S = np.zeros((len(t), 3, 3)); S[1:] = np.cumsum(0.5 * (M[1:] + M[:-1]) * dt[:, None, None], 0)
    return M, S

def at(D, M, S, b, tq):  # attitude, integral and rate at the times tq
    k = np.clip(np.searchsorted(D.ti, tq, "right") - 1, 0, len(D.ti) - 2)
    h = tq - D.ti[k]; u = h / (D.ti[k + 1] - D.ti[k]); w = D.w[k] + (D.w[k + 1] - D.w[k]) * u[:, None]
    Q = M[k] @ Rot.from_rotvec((0.5 * (D.w[k] + w) - b) * h[:, None]).as_matrix()
    return Q, S[k] + 0.5 * (M[k] + Q) * h[:, None, None], w - b

def fit_attitude(D, Rci, b, shift, seg=10.0, iters=12, huber=2.0, sel=None, bridge=True, floor_deg=None, hold_R=False):  # hold_R: R_ci is given, only bias, shift and the segments' attitudes are found
    floor_deg = ROT_FLOOR if floor_deg is None else floor_deg
    ok = (D.t + shift > D.ti[0] + 0.15) & (D.t + shift < D.ti[-1] - 0.15)
    if sel is not None: ok &= sel
    I = np.where(ok)[0]; g = ((D.t[I] - D.t[I[0]]) // seg).astype(int); _, g = np.unique(g, return_inverse=True)
    if not bridge: g = np.unique(g * 100000 + np.r_[0, np.cumsum(np.diff(D.t[I]) > 1.6 * D.dt)], return_inverse=True)[1]  # a new free attitude after every loss
    ns = g.max() + 1; Rci = np.array(Rci); b = np.array(b, float); R0 = None; sig = 1.0
    for it in range(iters):
        M, S = attitude(D.ti, D.w, b); Q, Si, w = at(D, M, S, b, D.t[I] + shift)
        A = D.Rtc[I] @ Rci @ Q.transpose(0, 2, 1)
        if R0 is None: R0 = np.array([Rot.from_matrix(A[g == j]).mean().as_matrix() for j in range(ns)])
        r = Rot.from_matrix(R0[g].transpose(0, 2, 1) @ A).as_rotvec()
        F = R0[g].transpose(0, 2, 1) @ D.Rtc[I]; Cr = F @ D.C[I][:, :3, :3] @ F.transpose(0, 2, 1) + (np.radians(floor_deg) / PX) ** 2 * np.eye(3)
        Lw = np.linalg.inv(np.linalg.cholesky(Cr))
        z = np.einsum("nij,nj->ni", Lw, r); m = np.linalg.norm(z, axis=1) / np.sqrt(3)
        sig = np.median(m) / 0.888; wt = np.minimum(1, huber * sig / np.maximum(m, 1e-12)); wt[m > 6 * sig] = 0
        J = np.zeros((len(I), 3, 7 + 3 * ns)); J[:, :, :3] = Q; J[:, :, 3:6] = Si - 0; J[:, :, 6] = -np.einsum("nij,nj->ni", Q, w)
        J[np.arange(len(I))[:, None], :, 7 + 3 * g[:, None] + np.arange(3)] = -np.eye(3)
        Jw = (np.einsum("nij,njk->nik", Lw, J) * np.sqrt(wt)[:, None, None]).reshape(-1, J.shape[2]); zw = (z * np.sqrt(wt)[:, None]).reshape(-1)
        if hold_R: Jw[:, :3] = 0
        N = Jw.T @ Jw + (np.diag(np.r_[np.ones(3), np.zeros(4 + 3 * ns)]) if hold_R else 0); dx = -np.linalg.solve(N + 1e-12 * np.eye(len(N)), Jw.T @ zw)
        Rci = Rci @ Rot.from_rotvec(dx[:3]).as_matrix(); b += dx[3:6]; shift += np.clip(dx[6], -.01, .01)
        R0 = R0 @ Rot.from_rotvec(dx[7:].reshape(-1, 3)).as_matrix()
        if it > 3 and np.abs(dx[:3]).max() < 1e-7 and abs(dx[6]) < 1e-7: break
    # Errors of neighbouring pictures are alike: the uncertainty from the scatter of BLOCK-second groups (sandwich), at least the plain one.
    Ni = np.linalg.inv(N); cov = np.maximum.reduce([Ni * sig ** 2]) ; plain = np.sqrt(np.diag(cov))[:7]
    gb = np.einsum("nij,ni->nj", np.einsum("nij,njk->nik", Lw, J) * np.sqrt(wt)[:, None, None], z * np.sqrt(wt)[:, None])
    cov = Ni @ blocks(gb, D.t[I]) @ Ni
    M, S = attitude(D.ti, D.w, b); Q, _, _ = at(D, M, S, b, D.t[I] + shift)
    return dict(I=I, g=g, R=R0[g] @ Q, R_ci=Rci, bias=b, shift_s=shift, sigma=sig, std=np.maximum(plain, np.sqrt(np.diag(cov))[:7]), std_plain=plain, cov=cov[:7, :7],
                res=r, used=wt > 0, M=M, S=S)

def place(D, fit):  # the camera's place with the attitude held; covariance in the target frame
    p = np.empty((len(fit["I"]), 3)); C = np.empty((len(p), 3, 3)); rms = np.empty(len(p))
    for k, i in enumerate(fit["I"]):
        Rtc = fit["R"][k] @ fit["R_ci"].T; q = D.p[i].copy()
        for _ in range(3):
            J, r = D._jac(i, (D.X[i] - q) @ Rtc); Jp = -J[:, 3:] @ Rtc.T
            a = np.abs(r); wt = np.minimum(1, 3 * np.median(a) / np.maximum(a, 1e-9)); H = (Jp * wt[:, None]).T @ Jp
            q -= np.linalg.solve(H, (Jp * wt[:, None]).T @ r)
        p[k] = q; C[k] = np.linalg.inv(H); rms[k] = np.sqrt((r ** 2).mean())
    return p, C, rms

def lever(D, fit, p, C, window=0.5, weight="cov", scale=None, sel=None, same_seg=True, floor=None, raw=False):
    """scale: None (held at 1), "camera" (as mscal: on the measured path), "imu" (the other way round)."""
    floor = (LEVER_FLOOR if floor is None else floor) / PX
    t, sh, b, I = D.t[fit["I"]], fit["shift_s"], fit["bias"], fit["I"]
    M = fit["M"]; dt = np.diff(D.ti)
    f = np.einsum("nij,nj->ni", M, D.a); z0 = z = lambda y: np.concatenate([np.zeros((1,) + y.shape[1:]), np.cumsum(y, 0)])
    V = z(0.5 * (f[1:] + f[:-1]) * dt[:, None]); P = z(V[:-1] * dt[:, None] + (2 * f[:-1] + f[1:]) / 6 * dt[:, None] ** 2)
    S = fit["S"]; G = z(S[:-1] * dt[:, None, None] + (2 * M[:-1] + M[1:]) / 6 * dt[:, None, None] ** 2)
    tq = t + sh; k = np.searchsorted(D.ti, tq, "right") - 1; h = (tq - D.ti[k]); u = (h / dt[k])[:, None]
    fq = f[k] + (f[k + 1] - f[k]) * u; Mq = M[k] + (M[k + 1] - M[k]) * u[..., None]; h1, h2 = h[:, None], h[:, None, None]
    Vq = V[k] + 0.5 * (f[k] + fq) * h1; Pq = P[k] + V[k] * h1 + (2 * f[k] + fq) / 6 * h1 ** 2
    Sq = S[k] + 0.5 * (M[k] + Mq) * h2; Gq = G[k] + S[k] * h2 + (2 * M[k] + Mq) / 6 * h2 ** 2
    Q = np.array([Rot.from_matrix(x).as_matrix() for x in fit["R"]])  # target <- IMU
    # target <- gyro attitude reference of the segment
    Mi, Si, _ = at(D, M, S, b, tq); R0 = Q @ Mi.transpose(0, 2, 1)
    Rtc = Q @ fit["R_ci"].T
    gap = np.concatenate([[0], np.cumsum(dt > 0.05)])
    ib = np.searchsorted(t, t + window - 1e-9); ok = ib < len(t)
    ic = np.where(ok, np.searchsorted(t, t[np.minimum(ib, len(t) - 1)] + window - 1e-9), len(t)); ok &= ic < len(t)
    ia = np.arange(len(t))[ok]; ib, ic = ib[ok], ic[ok]
    D1, D2 = t[ib] - t[ia], t[ic] - t[ib]
    use = (D1 < 1.5 * window) & (D2 < 1.5 * window) & (gap[k[ia]] == gap[k[ic] + 1])
    if same_seg: use &= fit["g"][ia] == fit["g"][ic]
    if sel is not None: use &= sel[ia] & sel[ic]
    ia, ib, ic, D1, D2 = ia[use], ib[use], ic[use], D1[use], D2[use]; D1_, D2_ = D1[:, None], D2[:, None]
    R = R0[ia]; ap = lambda y: np.einsum("nij,nj->ni", R, y)
    # (P_c - P_b - V_b D2)/D2 - (P_b - P_a - V_a D1)/D1 + (V_b - V_a), in the target frame
    acc = ap((Pq[ic] - Pq[ib]) / D2_ - (Pq[ib] - Pq[ia]) / D1_)
    Ab = R @ ((Gq[ic] - Gq[ib]) / D2_[..., None] - (Gq[ib] - Gq[ia]) / D1_[..., None])
    At = (Rtc[ic] - Rtc[ib]) / D2_[..., None] - (Rtc[ib] - Rtc[ia]) / D1_[..., None]
    dp = (p[ic] - p[ib]) / D2_ - (p[ib] - p[ia]) / D1_
    Ag = -0.5 * (D1 + D2)[:, None, None] * np.eye(3)
    A = np.concatenate([At, Ag, Ab], 2); y = acc - dp
    if scale == "camera": A = np.concatenate([A, dp[..., None]], 2); y = acc
    if scale == "imu": A = np.concatenate([-At, -Ag * 1, -Ab, acc[..., None]], 2); y = dp   # dp = k acc - ...: k g, k b, k t absorbed
    if scale == "focal":  # a focal length wrong by e stretches the distance along the view by e: the place moves by -Rtc z depth e
        z = -Rtc[:, :, 2] * np.array([float(np.mean(((D.X[i] - q) @ T)[:, 2])) for i, q, T in zip(I, p, Rtc)])[:, None]
        A = np.concatenate([A, -((z[ic] - z[ib]) / D2_ - (z[ib] - z[ia]) / D1_)[..., None]], 2)
    if scale == "both":  # focal length and the size of every distance (a board printed larger or smaller) together
        z = -Rtc[:, :, 2] * np.array([float(np.mean(((D.X[i] - q) @ T)[:, 2])) for i, q, T in zip(I, p, Rtc)])[:, None]
        A = np.concatenate([A, -((z[ic] - z[ib]) / D2_ - (z[ib] - z[ia]) / D1_)[..., None], -dp[..., None]], 2)   # dp measured = (1 + s) dp true
    if scale == "axes":  # the accelerometer's scale along each IMU axis, instead of the focal length
        Fq = np.einsum("nij,nj->ni", M, D.a); cols = []
        for j in range(3):
            f_ = M[:, :, j] * D.a[:, j:j + 1]; v_ = z0(0.5 * (f_[1:] + f_[:-1]) * dt[:, None]); p_ = z0(v_[:-1] * dt[:, None] + (2 * f_[:-1] + f_[1:]) / 6 * dt[:, None] ** 2)
            fk = f_[k] + (f_[k + 1] - f_[k]) * u; pq = p_[k] + v_[k] * h1 + (2 * f_[k] + fk) / 6 * h1 ** 2
            cols.append(ap((pq[ic] - pq[ib]) / D2_ - (pq[ib] - pq[ia]) / D1_))
        A = np.concatenate([A, -np.stack(cols, 2)], 2)
    if raw: return dict(A=A, y=y, ta=t[ia], tb=t[ib], tc=t[ic], turn=np.degrees(Rot.from_matrix(Rtc[ia].transpose(0, 2, 1) @ Rtc[ic]).magnitude()))
    if weight == "cov":
        c1, c2 = 1 / D1, 1 / D2; s = lambda v: (v ** 2)[:, None, None]
        Cy = s(c1) * C[ia] + s(c1 + c2) * C[ib] + s(c2) * C[ic] + floor ** 2 * np.eye(3)
        L = np.linalg.inv(np.linalg.cholesky(Cy)); A = L @ A; y = np.einsum("nij,nj->ni", L, y)
    w = np.ones(len(y))
    for _ in range(15):
        q = np.sqrt(w); N = np.einsum("n,nki,nkj->ij", w, A, A); x = np.linalg.solve(N, np.einsum("n,nki,nk->i", w, A, y))
        e = np.linalg.norm(np.einsum("nij,j->ni", A, x) - y, axis=1); m = np.median(e); w = np.minimum(1, 1.5 * m / np.maximum(e, 1e-12)); w[e > 5 * m] = 0
    overlap = max(1.0, 2 * window / D.dt * len(t) * D.dt / (t[-1] - t[0]))
    s2 = (w * e ** 2).sum() / max(1, 3 * (w > 0).sum() - len(x)); cov = np.linalg.inv(N) * s2 * overlap
    ev = np.einsum("nij,j->ni", A, x) - y; Ni = np.linalg.inv(N); cb = Ni @ blocks(np.einsum("n,nij,ni->nj", w, A, ev), t[ia], 2.0) @ Ni
    out = dict(n=len(y), R_ci=fit["R_ci"], shift_s=fit["shift_s"], cov=cov, sigma=np.sqrt(s2), resid=e)
    if scale == "imu": kk = x[9]; x = np.r_[x[:9], kk]; out["scale"] = 1 / kk if kk else np.nan
    if scale == "camera": out["scale"] = x[9]
    if scale == "focal": out["focal"] = x[9]; out["focal_std"] = np.sqrt(max(cov[9, 9], cb[9, 9])); out["depth"] = np.percentile(np.linalg.norm(z, axis=1), [5, 95])
    if scale == "both": c2 = cb[9:11, 9:11]; out["both"] = x[9:11]; out["both_std"] = np.sqrt(np.maximum(np.diag(cov), np.diag(cb)))[9:11]; out["both_corr"] = c2[0, 1] / np.sqrt(c2[0, 0] * c2[1, 1])
    if scale == "axes": out["axes"] = x[9:12]; out["axes_std"] = np.sqrt(np.maximum(np.diag(cov), np.diag(cb)))[9:12]
    out.update(t_ci=x[:3], g=x[3:6], gravity=float(np.linalg.norm(x[3:6])), accel_bias=x[6:9], std=np.sqrt(np.maximum(np.diag(cov), np.diag(cb)))[:3], std_plain=np.sqrt(np.diag(cov))[:3])
    return out

def run(D, start, seg=10.0, window=0.5, sel=None, bridge=True, **kw):
    fit = fit_attitude(D, start["R_ci"], start["gyro_bias"], start["shift_s"], seg=seg, sel=sel, bridge=bridge)
    p, C, rms = place(D, fit)
    out = lever(D, fit, p, C, window, **kw)
    out["scale_cam"] = lever(D, fit, p, C, window, scale="camera", **kw)["scale"]; out["scale_imu"] = lever(D, fit, p, C, window, scale="imu", **kw)["scale"]
    out["fit"], out["p"], out["Cp"], out["rms"] = fit, p, C, rms
    return out
