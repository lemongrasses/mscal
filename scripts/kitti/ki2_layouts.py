"""KI-2: which property of a board layout tells whether LiDAR-camera translation can be trusted? Synthetic layouts with a
known pose, as fixed in docs/evidence/benchmark_plan.md, addendum 7. Analysis only: nothing here changes mscal.

Estimator: point-to-plane with equal board weights and a free distance scale, as lidar_camera.target_planes solves it
last, without its point selection (every point is on its board here).

usage: python3 -I scripts/kitti/ki2_layouts.py [--json <out>] [--seed <n>]
"""
import argparse
import json

import numpy as np

LAYOUTS, DRAWS, LIMIT = 200, 20, 0.05  # 5 cm
T = np.array([0.1, -0.2, 0.05])  # LiDAR position in the camera frame; R = identity (axes of the camera)


def unit(v):
    return v / np.linalg.norm(v)


def layout(g):
    """Boards (normal, distance d with n.x + d = 0, centre, points in the LiDAR frame)."""
    near, ratio, n = g.uniform(2, 6), g.uniform(1, 5), g.integers(4, 13)
    dist = np.r_[near, near * ratio, g.uniform(near, near * ratio, n - 2)]
    out = []
    for r in dist:
        az, el = np.radians(g.uniform(-40, 40)), np.radians(g.uniform(-15, 15))
        c = r * np.array([np.sin(az) * np.cos(el), np.sin(el), np.cos(az) * np.cos(el)])
        a = unit(np.cross(c, unit(g.normal(size=3))))  # tilt axis across the viewing direction
        th = np.radians(g.uniform(0, 45))
        nrm = unit(-unit(c) * np.cos(th) + np.cross(a, -unit(c)) * np.sin(th))
        ex = unit(np.cross([0, 1.0, 0], nrm))
        ey = np.cross(nrm, ex)
        # 1.0 x 0.7 m board, LiDAR lines every 0.4 deg, points every 0.2 deg along them
        s, w = np.radians(0.4) * r, np.radians(0.2) * r
        u, v = np.meshgrid(np.arange(-0.5, 0.5, w) + g.uniform(0, w), np.arange(-0.35, 0.35, s) + g.uniform(0, s))
        keep = (np.abs(u) <= 0.5) & (np.abs(v) <= 0.35)
        p = c + u[keep][:, None] * ex + v[keep][:, None] * ey - T
        if len(p) >= 30:
            out.append((nrm, -nrm @ c, c, p))
    return out


def equations(bs, pts, planes, R, t, s):
    H, h = np.zeros((7, 7)), np.zeros(7)
    for p, (n, d) in zip(pts, planes):
        q = p @ R.T
        J = np.column_stack([np.cross(q, n), np.tile(n, (len(q), 1)), np.full(len(q), d)])
        r = q @ n + n @ t + s * d
        H += J.T @ J / len(q)
        h += J.T @ r / len(q)
    return H, h


def rodrigues(w):
    a = np.linalg.norm(w)
    if a < 1e-12:
        return np.eye(3)
    k = w / a
    K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    return np.eye(3) + np.sin(a) * K + (1 - np.cos(a)) * K @ K


def errors(bs, g, size):
    """Error of one draw: translation, and the misplacement of points at the boards, 10 m and 20 m ahead [m]."""
    scale = 1 + g.normal(0, 0.01 * size)
    planes, pts = [], []
    for n, d, c, p in bs:
        a = unit(np.cross(n, g.normal(size=3)))
        m = rodrigues(a * np.radians(g.normal(0, 0.3 * size))) @ n
        planes.append((m, (-m @ c + g.normal(0, 0.005 * size)) * scale))
        r = np.linalg.norm(p, axis=1)
        pts.append(p * (1 + g.normal(0, 0.02 if size else 0.0, len(p)) / r)[:, None])
    R, t, s = np.eye(3), T.copy(), 1.0
    if not size:
        R, t = rodrigues(np.radians([1.2, 1.2, 1.2])), T + 0.058
    for _ in range(15):
        H, h = equations(bs, pts, planes, R, t, s)
        x = -np.linalg.lstsq(H, h, rcond=1e-12)[0]
        R, t, s = rodrigues(x[:3]) @ R, t + x[3:6], s + x[6]
        if np.abs(x).max() < 1e-9:
            break
    at = lambda q: np.linalg.norm(R @ (q - T) + t - q)
    return [np.linalg.norm(t - T), np.mean([at(c) for *_, c, _ in bs]), at(np.array([0, 0, 10.0])), at(np.array([0, 0, 20.0]))]


def metrics(bs):
    r = np.array([np.linalg.norm(c) for *_, c, _ in bs])
    planes = [(n, d) for n, d, *_ in bs]
    H, _ = equations(bs, [p for *_, p in bs], planes, np.eye(3), T, 1.0)
    Hi = np.linalg.pinv(H, rcond=1e-14)
    G = np.array([Hi @ np.r_[np.cross(p, n).mean(0), n, d] for n, d, _, p in bs])  # parameter change per metre of offset
    return {"far / near": -r.max() / r.min(), "spread / mean": -r.std() / r.mean(), "gain dt y": np.sqrt((G[:, 4] ** 2).sum()),
            "gain translation (added)": np.sqrt((G[:, 3:6] ** 2).sum())}  # larger = worse


def split(v, bad):
    """Threshold with the smallest worse side; (threshold, good flagged, bad let through)."""
    s = np.sort(v)
    best = min((max((v[~bad] > c).mean(), (v[bad] <= c).mean()), c) for c in (s[1:] + s[:-1]) / 2)
    return best[1]



def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--json")
    ap.add_argument("--seed", type=int, default=2026)
    args = ap.parse_args()
    g = np.random.default_rng(args.seed)
    layouts = []
    while len(layouts) < LAYOUTS:
        b = layout(g)
        if len(b) >= 4:
            layouts.append(b)
    M = [metrics(b) for b in layouts]
    exact = max(errors(b, np.random.default_rng(0), 0.0)[0] for b in layouts)
    print(f"check without any error, start 2 deg / 10 cm off: translation error at most {1e3 * exact:.4f} mm")
    res = {}
    for size in (1.0, 0.5, 2.0):
        e = np.array([[errors(b, np.random.default_rng([k, j]), size) for j in range(DRAWS)] for k, b in enumerate(layouts)])
        q = np.quantile(e, 0.95, axis=1)
        bad = q[:, 0] >= LIMIT
        print(f"## injected errors x {size}: 95 % error, median over layouts: translation {100 * np.median(q[:, 0]):.1f} cm, at the boards "
              f"{100 * np.median(q[:, 1]):.1f}, at 10 m {100 * np.median(q[:, 2]):.1f}, at 20 m {100 * np.median(q[:, 3]):.1f}; {bad.sum()} of {LAYOUTS} layouts at 5 cm or more")
        half = np.arange(LAYOUTS) < LAYOUTS // 2
        for name in M[0]:
            v = np.array([m[name] for m in M])
            rank = lambda x: np.argsort(np.argsort(x))
            rho = np.corrcoef(rank(v), rank(q[:, 0]))[0, 1]
            rho20 = np.corrcoef(rank(v), rank(q[:, 3]))[0, 1]
            if min(bad[half].sum(), (~bad[half]).sum(), bad[~half].sum(), (~bad[~half]).sum()) < 5:
                print(f"  {name:26s} rank correlation {rho:+.2f} (20 m: {rho20:+.2f}); too few layouts on one side to choose a threshold")
                continue
            c = split(v[half], bad[half])
            a, b = (v[~half & ~bad] > c).mean(), (v[~half & bad] <= c).mean()
            print(f"  {name:26s} rank correlation {rho:+.2f} (20 m: {rho20:+.2f}); threshold {abs(c):.2f}; other half: good flagged {100 * a:.0f} %, bad let through "
                  f"{100 * b:.0f} %  {'USABLE' if max(a, b) <= 0.1 else 'not usable'}")
            res[f"{name} x{size}"] = [float(abs(c)), float(a), float(b), float(rho)]
    if args.json:
        json.dump(res, open(args.json, "w"), indent=1)


if __name__ == "__main__":
    main()
