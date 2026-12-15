"""KI-3: where the vertical offset of LiDAR-camera on KITTI comes from. Offline port of the lidar_camera.target_planes 1.4
solver plus the tests of docs/evidence/benchmark_plan.md, addendum 7 (hypotheses and reading fixed there).

Analysis only: nothing here changes mscal. KITTI's calib_velo_to_cam is a toolbox output, not ground truth.

usage: python3 -I scripts/kitti/ki3_analysis.py <mscal> <kitti extracted root> <cache dir> <baseline dir> <step>...
  <baseline dir>/<method>/<drive>/runs: the `mscal run` results the port must reproduce (lidar_camera_drives.py)
  steps: port h1 h2 h3 h3s h4 h5 h6 h7 h8 h9
"""
import glob
import json
import os
import subprocess
import sys

import cv2
import numpy as np

MSCAL, ROOT, CACHE, BASE = sys.argv[1:5]
STEPS = sys.argv[5:]
DRIVES = ["2011_09_26_drive_0119", "2011_09_28_drive_0225", "2011_09_29_drive_0108", "2011_09_30_drive_0072",
          "2011_10_03_drive_0058"]
METHODS = ("point_to_plane", "board_normals")
PRIOR = (np.array([[0, -1, 0], [0, 0, -1], [1, 0, 0.0]]), np.array([0, -0.08, -0.27]))
MIN_POINTS = 30


def calib(path):
    out = {}
    for line in open(path):
        k, _, v = line.partition(":")
        try:
            out[k.strip()] = np.array([float(x) for x in v.split()])
        except ValueError:
            pass
    return out


def reference(drive, cam):
    """T_camx_lidar (unrectified camera x) and K_0x, D_0x."""
    date = drive[:10]
    c, v = calib(f"{ROOT}/{date}/calib_cam_to_cam.txt"), calib(f"{ROOT}/{date}/calib_velo_to_cam.txt")
    Rx, tx = c[f"R_0{cam}"].reshape(3, 3), c[f"T_0{cam}"]
    R0, t0 = c["R_00"].reshape(3, 3), c["T_00"]
    Rr, tr = Rx @ R0.T, tx - Rx @ R0.T @ t0
    R, t = v["R"].reshape(3, 3), v["T"]
    return Rr @ R, Rr @ t + tr, c[f"K_0{cam}"].reshape(3, 3), c[f"D_0{cam}"]


def baseline(drive, method):
    runs = sorted(glob.glob(f"{BASE}/{method}/{drive}/runs/run_*/run.json"))
    return json.load(open(runs[-1]))


def boards(drive, cam=0):
    """Board poses of one camera, as the algorithm poses them (>= 12 corners, reprojection RMS <= 1 px)."""
    *_, K, D = reference(drive, cam)
    frame = baseline(drive, METHODS[0])["diagnostics"]["camera_frame"]
    images = sorted(glob.glob(f"{ROOT}/{drive[:10]}/{drive}_extract/image_0{cam}/data/*.png"))
    out = f"{CACHE}/detect_{drive}_{cam}"
    js = f"{out}/{os.path.basename(images[frame])[:-4]}.json"
    if not os.path.exists(js):
        subprocess.run([MSCAL, "detect", images[frame], "--target", '{"type":"checkerboard_set","square_size_m":0.0995}', "--draw", out],
                       capture_output=True, check=True)
    per = {}
    for p in json.load(open(js))["points"]:
        per.setdefault(p["board"], ([], []))
        per[p["board"]][0].append(p["object"])
        per[p["board"]][1].append(p["image"])
    res = []
    for b, (o, i) in sorted(per.items()):
        o, i = np.array(o, float), np.array(i, float)
        if len(o) < 12:
            continue
        _, rv, tv = cv2.solvePnP(o, i, K, D, flags=cv2.SOLVEPNP_IPPE)
        _, rv, tv = cv2.solvePnP(o, i, K, D, rv, tv, True, cv2.SOLVEPNP_ITERATIVE)
        rms = np.sqrt(((cv2.projectPoints(o, rv, tv, K, D)[0][:, 0] - i) ** 2).sum(1).mean())
        if rms > 1:
            continue
        R, t = cv2.Rodrigues(rv)[0], tv.ravel()
        n = R[:, 2]
        d = -n @ t
        if d < 0:
            n, d = -n, -d
        lo, hi = o[:, :2].min(0), o[:, :2].max(0)
        res.append({"id": b, "R": R, "t": t, "n": n, "d": d, "mid": (lo + hi) / 2, "half": (hi - lo) / 2, "centre": R @ o.mean(0) + t, "rms": rms})
    return res


def lidar(drive):
    """Points the algorithm uses (same range, prior and stride): xyz, intensity, laser 0-63 (file order; 64 unknown), scan."""
    f = f"{CACHE}/{drive}.npz"
    if not os.path.exists(f):
        parts = []
        for k, p in enumerate(sorted(glob.glob(f"{ROOT}/{drive[:10]}/{drive}_extract/velodyne_points/data/*.txt"))):
            v = np.loadtxt(p, dtype=np.float32)
            az = np.arctan2(v[:, 1], v[:, 0])
            ring = np.r_[0, np.cumsum((az[1:] >= 0) & (az[:-1] < 0))]
            if ring.max() != 63:  # an incomplete scan: the algorithm uses its points, but their laser is unknown (64)
                print(f"  {os.path.basename(p)} of {drive}: {ring.max() + 1} lasers found, not 64; laser left unknown")
                ring[:] = 64
            r = np.linalg.norm(v[:, :3], axis=1)
            keep = (r >= 0.5) & (r <= 30) & ((v[:, :3] @ PRIOR[0].T + PRIOR[1])[:, 2] >= 0.1)
            parts.append(np.column_stack([v[keep], ring[keep], np.full(keep.sum(), k)]))
        a = np.concatenate(parts).astype(np.float32)
        np.savez(f, a=a[::len(a) // 1500000 + 1])
    a = np.load(f)["a"]
    return {"p": a[:, :3].astype(float), "i": a[:, 3], "ring": a[:, 4].astype(int), "scan": a[:, 5].astype(int)}


def near(bs, L, R, t, margin=0.5, gate=0.4):
    """Only the points that can ever be selected, for speed."""
    P = L["p"] @ R.T + t
    m = np.zeros(len(P), bool)
    for b in bs:
        q = (P - b["t"]) @ b["R"]
        m |= (np.abs(P @ b["n"] + b["d"]) < gate) & (np.abs(q[:, :2] - b["mid"]) < b["half"] + margin).all(1)
    return {k: v[m] for k, v in L.items()}


def select(bs, p, R, t, gate, s=1.0):
    P = p @ R.T + t
    out = []
    for b in bs:
        ok = np.abs(P @ b["n"] + s * b["d"]) <= gate
        idx = np.flatnonzero(ok)
        q = (P[idx] - b["t"]) @ b["R"]
        out.append(idx[(np.abs(q[:, :2] - b["mid"]) <= b["half"]).all(1)])
    return out


def rodrigues(w):
    return cv2.Rodrigues(np.asarray(w, float).reshape(3, 1))[0]


def normal_equations(bs, p, sel, R, t, s):
    """J^T J, J^T r for (rotation, translation, distance scale), every board equally."""
    H, g = np.zeros((7, 7)), np.zeros(7)
    used = [k for k in range(len(bs)) if len(sel[k])]
    for k in used:
        n, d = bs[k]["n"], bs[k]["d"]
        q = p[sel[k]] @ R.T
        J = np.column_stack([np.cross(q, n), np.tile(n, (len(q), 1)), np.full(len(q), d)])
        r = q @ n + n @ t + s * d
        H += J.T @ J / len(q)
        g += J.T @ r / len(q)
    return H / len(used), g / len(used)


def refine(bs, p, sel, R, t, s=1.0, scale=False):
    m = 7 if scale else 6
    for _ in range(50):
        H, g = normal_equations(bs, p, sel, R, t, s)
        x = np.zeros(7)
        x[:m] = -np.linalg.solve(H[:m, :m], g[:m])
        R, t, s = rodrigues(x[:3]) @ R, t + x[3:6], s + x[6]
        if np.abs(x).max() < 1e-9:
            break
    return R, t, s


def plane(p, trim=3):
    for k in range(trim + 1):
        c = p.mean(0)
        n = np.linalg.eigh(np.cov((p - c).T))[1][:, 0]
        e = (p - c) @ n
        keep = np.abs(e) <= 2.5 * np.sqrt((e**2).mean())
        if k == trim or keep.all() or keep.sum() <= MIN_POINTS:
            return n, -n @ c
        p = p[keep]


def normals_solve(bs, p, sel, R0):
    M = np.zeros((3, 3))
    for b, i in zip(bs, sel):
        n = plane(p[i])[0]
        M += np.outer(b["n"], n * np.sign((R0 @ n) @ b["n"]))
    U, _, Vt = np.linalg.svd(M)
    R = U @ np.diag([1, 1, np.linalg.det(U @ Vt)]) @ Vt
    H, g = normal_equations(bs, p, sel, R, np.zeros(3), 0.0)
    x = -np.linalg.solve(H[3:, 3:], g[3:])
    return R, x[:3], x[3]


def solve(bs, p, method, R, t):
    """The 1.4 solver from a start pose: (R, t, scale, boards used, points per board)."""
    def picked(R, t, gate, s=1.0):
        sel = select(bs, p, R, t, gate, s)
        k = [j for j in range(len(bs)) if len(sel[j]) >= MIN_POINTS]
        return [bs[j] for j in k], [sel[j] for j in k]

    for gate in (0.10, 0.06, 0.05):
        b, sel = picked(R, t, gate)
        R, t, _ = refine(b, p, sel, R, t)
    s = 1.0
    for gate in (0.15, 0.10, 0.06, 0.05):
        b, sel = picked(R, t, gate, s)
        R, t, s = refine(b, p, sel, R, t, s, scale=True)
    if method == "board_normals":
        for _ in range(3):
            b, sel = picked(R, t, 0.05, s)
            R, t, s = normals_solve(b, p, sel, R)
    return R, t, s, b, sel


def diff(R, t, Rr, tr):
    return np.degrees(np.arccos(np.clip((np.trace(Rr.T @ R) - 1) / 2, -1, 1))), (t - tr) * 100


DATA = {}


def data(drive, cam=0):
    if (drive, cam) not in DATA:
        Rr, tr, *_ = reference(drive, cam)
        bs = boards(drive, cam)
        DATA[drive, cam] = (bs, near(bs, lidar(drive), Rr, tr), Rr, tr)
    return DATA[drive, cam]


def both(drive, change=None, keep=None, cam=0):
    """dt y [cm] and rotation [deg] against the reference for both methods, with the points changed or restricted."""
    bs, L, Rr, tr = data(drive, cam)
    p = L["p"] if change is None else change(L)
    if keep is not None:
        p = p[keep(L)]
    out = {}
    for m in METHODS:
        try:
            R, t, s, *_ = solve(bs, p, m, Rr, tr)
            rot, dt = diff(R, t, Rr, tr)
            out[m] = (dt[1], rot, s, R, t)
        except (np.linalg.LinAlgError, ValueError):
            out[m] = (np.nan, np.nan, np.nan, None, None)
    return out


def step_port():
    print("## port against `mscal run`")
    ok = True
    for d in DRIVES:
        for m in METHODS:
            j = baseline(d, m)["result"]["T_cam_lidar"]
            bs, L, Rr, tr = data(d)
            R, t, s, b, sel = solve(bs, L["p"], m, Rr, tr)
            rot, dt = diff(R, t, np.array(j["rotation"]), np.array(j["translation"]))
            rr, dr = diff(R, t, Rr, tr)
            good = rot < 0.1 and np.linalg.norm(dt) < 1
            ok &= good
            print(f"  {d[:10]} {m:15s} port - mscal {rot:.3f} deg {np.linalg.norm(dt):.2f} cm {'ok' if good else 'DIFFERENT'};"
                  f"  against the reference {rr:.2f} deg, dt {dr.round(1)} cm, s {s:.4f}, {len(b)} boards")
    print("  port reproduces the algorithm:", ok)
    return ok


def step_h1():
    print("## H1 weak geometry")
    for d in DRIVES:
        bs, L, Rr, tr = data(d)
        R, t, s, b, sel = solve(bs, L["p"], METHODS[0], Rr, tr)
        Rn, tn, sn, *_ = solve(bs, L["p"], METHODS[1], Rr, tr)
        H, _ = normal_equations(b, L["p"], sel, R, t, s)
        H = np.asarray(H)
        unit = np.array([1 / 6.0] * 3 + [1.0] * 3 + [1 / 6.0])  # rotation and scale expressed in metres at 6 m
        w, V = np.linalg.eigh(H * np.outer(unit, unit))
        weak = V[:, 0]
        x = np.r_[cv2.Rodrigues(Rn @ R.T)[0].ravel(), tn - t, sn - s] / unit
        cos = abs(weak @ x) / np.linalg.norm(x)
        # Gain: shift of t_y per metre of plane offset of one board (all others exact), worst and RMS over boards.
        Hi = np.linalg.inv(H)
        gain = []
        for k in range(len(b)):
            q = L["p"][sel[k]] @ R.T
            J = np.column_stack([np.cross(q, b[k]["n"]), np.tile(b[k]["n"], (len(q), 1)), np.full(len(q), b[k]["d"])])
            gain.append(-(Hi @ J.mean(0) / len(b))[4])
        gain = np.array(gain)
        rss = np.sqrt((gain**2).sum())
        print(f"  {d[:10]} residual RMS in the weakest direction per metre: {np.sqrt(w[0]):.4f} (next {np.sqrt(w[1]):.4f}); weakest direction"
              f" rot {np.degrees(weak[:3] * unit[:3]).round(2)} deg, t {weak[3:6].round(2)}, scale {weak[6] * unit[6]:.3f}")
        print(f"             difference of the methods along it: cosine {cos:.3f}; misfit per board for 15 cm of dt y:"
              f" {150 / rss:.1f} mm (independent boards), {150 / np.abs(gain).max():.1f} mm (worst single board, id {b[int(np.abs(gain).argmax())]['id']})")


def step_h2(seeds=20):
    print("## H2 method bias: points exactly on the boards along the real rays, 2 cm range noise")
    for d in DRIVES:
        bs, L, Rr, tr = data(d)
        sel = select(bs, L["p"], Rr, tr, 0.4)
        rays, hits = [], []
        for b, i in zip(bs, sel):
            p = L["p"][i]
            u = p / np.linalg.norm(p, axis=1)[:, None]
            rng = -(b["d"] + b["n"] @ tr) / ((u @ Rr.T) @ b["n"])
            rays.append(u), hits.append(rng)
        u, r = np.concatenate(rays), np.concatenate(hits)
        e = {m: [] for m in METHODS}
        for k in range(seeds):
            n = np.random.default_rng(k).normal(0, 0.02, len(r))
            for m in METHODS:
                R, t, *_ = solve(bs, u * (r + n)[:, None], m, Rr, tr)
                rot, dt = diff(R, t, Rr, tr)
                e[m].append((dt[1], rot))
        print(f"  {d[:10]} " + "; ".join(f"{m}: dt y {np.mean([x[0] for x in v]):+.2f} +- {np.std([x[0] for x in v]):.2f} cm, rot {np.mean([x[1] for x in v]):.2f} deg"
                                        for m, v in e.items()))


PRIOR_M, RING_NOISE_M = 0.015, 0.005  # expected size of an offset; what is left of a laser's mean on one board


def ring_offsets(drives):
    """Offset per laser [m], estimated without the camera: the mean residual of each laser on each board, with the
    board's plane free (3 parameters) and a prior of 15 mm on the offsets. A trend over the lasers looks like tilted
    boards and cannot be told from them; the prior keeps it small instead of inventing it."""
    rows = []
    boards_seen = 0
    for d in drives:
        bs, L, Rr, tr = data(d)
        for b, i in zip(bs, select(bs, L["p"], Rr, tr, 0.15)):
            if len(i) < 300:
                continue
            p = L["p"][i]
            n, dd = plane(p)
            e, k = p @ n + dd, L["ring"][i]
            a1 = np.cross(n, [0, 0, 1.0] if abs(n[2]) < 0.9 else [1.0, 0, 0])
            a1 /= np.linalg.norm(a1)
            a2, q, c = np.cross(n, a1), p - p.mean(0), (p @ n) / np.linalg.norm(p, axis=1)
            for r in np.setdiff1d(k, [64]):
                m = (k == r) & (np.abs(e) < 0.08)
                if m.sum() >= 20:
                    rows.append((boards_seen, r, e[m].mean(), c[m].mean(), q[m].mean(0) @ a1, q[m].mean(0) @ a2))
            boards_seen += 1
    A = np.zeros((len(rows) + 64, 64 + 3 * boards_seen))
    y = np.zeros(len(A))
    for j, (b, r, e, c, x1, x2) in enumerate(rows):
        A[j, int(r)] = c / RING_NOISE_M
        A[j, 64 + 3 * b:67 + 3 * b] = np.array([x1, x2, 1]) / RING_NOISE_M
        y[j] = e / RING_NOISE_M
    A[len(rows):, :64] = np.eye(64) / PRIOR_M
    off = np.linalg.lstsq(A, y, rcond=None)[0][:64]
    seen = np.zeros(64, bool)
    seen[[int(r[1]) for r in rows]] = True
    return off, seen


def check_ring_offsets(seed=0):
    """Known answer: made-up offsets (15 mm) on ideal board points with 15 mm noise must come back."""
    rng = np.random.default_rng(seed)
    d = DRIVES[1]
    bs, L, Rr, tr = data(d)
    truth = rng.normal(0, 0.015, 65)
    truth[64] = 0
    p = L["p"].copy()
    for b, i in zip(bs, select(bs, L["p"], Rr, tr, 0.4)):
        u = p[i] / np.linalg.norm(p[i], axis=1)[:, None]
        p[i] = u * (-(b["d"] + b["n"] @ tr) / ((u @ Rr.T) @ b["n"]) + truth[L["ring"][i]] + rng.normal(0, 0.015, len(i)))[:, None]
    DATA["made", 0] = (bs, {**L, "p": p}, Rr, tr)
    off, seen = ring_offsets(["made"])
    del DATA["made", 0]
    # A board's plane hides the part of the offsets that looks like a shift or tilt of that board.
    return np.corrcoef(off[seen], truth[:64][seen])[0, 1], np.std(off[seen] - truth[:64][seen] + np.mean(truth[:64][seen]))


def shorten(L, off):
    r = np.linalg.norm(L["p"], axis=1)
    return L["p"] * ((r - np.r_[off, 0.0][L["ring"]]) / r)[:, None]


def gap_line(name, before, after):
    b = np.array([[before[d][m][0] for m in METHODS] for d in DRIVES])
    a = np.array([[after[d][m][0] for m in METHODS] for d in DRIVES])
    gap = np.nanmean(b[:, 1] - b[:, 0])
    moved = np.nanmean(a[:, 0] - b[:, 0])
    print(f"  {name}: mean dt y point_to_plane {np.nanmean(b[:, 0]):+.1f} -> {np.nanmean(a[:, 0]):+.1f} cm, board_normals {np.nanmean(b[:, 1]):+.1f} -> "
          f"{np.nanmean(a[:, 1]):+.1f} cm; point_to_plane moved {moved:+.1f} cm = {100 * moved / gap:+.0f} % of the gap")
    print("     per drive, point_to_plane: " + ", ".join(f"{x:+.1f} -> {y:+.1f}" for x, y in zip(b[:, 0], a[:, 0])) +
          ";  board_normals: " + ", ".join(f"{x:+.1f} -> {y:+.1f}" for x, y in zip(b[:, 1], a[:, 1])))


def step_h3(before):
    print("## H3 ranges per laser (LiDAR only)")
    c, e = np.mean([check_ring_offsets(k) for k in range(5)], axis=0)
    print(f"  check on made-up offsets (15 mm, 5 draws, one drive): correlation with the truth {c:.2f}, error {e * 1e3:.1f} mm")
    if c < 0.7:
        print("  the estimator does not recover made-up offsets: not used")
        return
    each = {d: ring_offsets([d]) for d in DRIVES}
    r = []
    for i, a in enumerate(DRIVES):
        for b in DRIVES[i + 1:]:
            m = each[a][1] & each[b][1]
            r.append(np.corrcoef(each[a][0][m], each[b][0][m])[0, 1])
    print(f"  offsets per laser: standard deviation {np.mean([each[d][0][each[d][1]].std() for d in DRIVES]) * 1e3:.1f} mm; lasers seen "
          f"{[int(each[d][1].sum()) for d in DRIVES]}; correlation of the 10 drive pairs {np.round(r, 2)} ({sum(x > 0.5 for x in r)} above 0.5)")
    after = {}
    for d in DRIVES:
        off, _ = ring_offsets([x for x in DRIVES if x != d])
        after[d] = both(d, change=lambda L, off=off: shorten(L, off))
    gap_line("H3x offsets of the other four drives removed", before, after)
    after = {d: both(d, change=lambda L, off=each[d][0]: shorten(L, off)) for d in DRIVES}
    gap_line("(same, the drive's own offsets)", before, after)


def step_h3s(draws=40):
    """Not in the plan (added after H1-H3 were seen): can laser offsets of the measured size cause the gap at all?"""
    print("## H3s made-up laser offsets (15 mm, independent per laser) on ideal boards, 15 mm noise: spread of dt y")
    for d in DRIVES:
        bs, L, Rr, tr = data(d)
        sel = np.unique(np.concatenate(select(bs, L["p"], Rr, tr, 0.4)))
        p, ring, best = L["p"][sel], L["ring"][sel], np.full(len(sel), np.inf)
        u = p / np.linalg.norm(p, axis=1)[:, None]
        rng = np.linalg.norm(p, axis=1).copy()
        for b in bs:  # each point belongs to the board it is nearest to
            q = (p @ Rr.T + tr - b["t"]) @ b["R"]
            off = np.abs((p @ Rr.T + tr) @ b["n"] + b["d"])
            m = (np.abs(q[:, :2] - b["mid"]) < b["half"] + 0.1).all(1) & (off < best)
            rng[m], best[m] = (-(b["d"] + b["n"] @ tr) / ((u @ Rr.T) @ b["n"]))[m], off[m]
        u, rng, ring = u[np.isfinite(best)], rng[np.isfinite(best)], ring[np.isfinite(best)]
        e = {m: [] for m in METHODS}
        for k in range(draws):
            g = np.random.default_rng(100 + k)
            o = np.r_[g.normal(0, 0.015, 64), 0]
            x = u * (rng + o[ring] + g.normal(0, 0.015, len(rng)))[:, None]
            for m in METHODS:
                R, t, *_ = solve(bs, x, m, Rr, tr)
                e[m].append(diff(R, t, Rr, tr)[1][1])
        print(f"  {d[:10]} " + "; ".join(f"{m}: dt y {np.mean(v):+.1f} +- {np.std(v):.1f} cm" for m, v in e.items()))


def step_h4(before):
    """Not as planned: the boards hit by both blocks do not fix a pose (amendment 7b)."""
    print("## H4 laser blocks (lasers 0-31 upper, 32-63 lower), all boards, points of one block; descriptive only")
    for d in DRIVES:
        bs, L, Rr, tr = data(d)
        res = []
        for name, f in (("upper", lambda L: L["ring"] < 32), ("lower", lambda L: (L["ring"] >= 32) & (L["ring"] < 64))):
            n = sum(len(i) >= MIN_POINTS for i in select(bs, L["p"][f(L)], Rr, tr, 0.05))
            x = both(d, keep=f)
            res.append(f"{name} ({n} boards) " + ", ".join(f"{m} {x[m][0]:+.1f}" for m in METHODS))
        print(f"  {d[:10]} dt y [cm]: " + "; ".join(res))


def step_h5(before):
    print("## H5 constant elevation error")
    for deg in (0.205, -0.205):
        def change(L, a=np.radians(deg)):
            p = L["p"]
            h = np.linalg.norm(p[:, :2], axis=1)
            el, r = np.arctan2(p[:, 2], h) + a, np.linalg.norm(p, axis=1)
            return np.column_stack([p[:, :2] * (r * np.cos(el) / h)[:, None], r * np.sin(el)])
        gap_line(f"elevation {deg:+.3f} deg", before, {d: both(d, change=change) for d in DRIVES})


def step_h6(before):
    print("## H6 bright and dark returns (LiDAR only)")
    cut = {}
    for d in DRIVES:
        bs, L, Rr, tr = data(d)
        row = []
        mid = np.full(len(L["p"]), np.nan)
        for b, i in zip(bs, select(bs, L["p"], Rr, tr, 0.15)):
            if len(i) < 300:
                continue
            p, v = L["p"][i], L["i"][i]
            lo, hi = np.percentile(v, [10, 90])
            mid[i] = (lo + hi) / 2
            if hi - lo < 0.1:
                continue
            n, dd = plane(p)
            e = (p @ n + dd) / ((p / np.linalg.norm(p, axis=1)[:, None]) @ n)
            g = np.abs(p @ n + dd) < 0.08
            # Same laser on the same board: the difference is then not one of position.
            k, dif, num = L["ring"][i], [], []
            for q in np.unique(k):
                a, c = g & (k == q) & (v > mid[i]), g & (k == q) & (v <= mid[i])
                if a.sum() >= 10 and c.sum() >= 10:
                    dif.append(e[a].mean() - e[c].mean()), num.append(min(a.sum(), c.sum()))
            if dif:
                row.append((b["id"], round(1e3 * np.average(dif, weights=num), 1)))
        cut[d] = mid
        print(f"  {d[:10]} bright minus dark, along the ray [mm] per board: {row}")
    for name, f in (("bright returns only", lambda v, m: v > m), ("dark returns only", lambda v, m: v <= m)):
        gap_line(name, before, {d: both(d, keep=lambda L, d=d: f(L["i"], cut[d]) | np.isnan(cut[d])) for d in DRIVES})


def step_h7():
    print("## H7 camera side: tilt of each board about the horizontal axis, camera normal - LiDAR normal under the reference [deg]")
    for d in DRIVES:
        rows = {}
        for cam in range(4):
            bs, L, Rr, tr = data(d, cam)
            R0, t0, *_ = reference(d, 0)
            for b, i in zip(bs, select(bs, L["p"], Rr, tr, 0.15)):
                if len(i) < 300:
                    continue
                n = Rr @ plane(L["p"][i])[0]
                n = n * np.sign(n @ b["n"])
                down = np.array([0, 1.0, 0])
                tilt = np.degrees(np.arcsin(b["n"] @ down) - np.arcsin(n @ down))
                c = R0 @ (Rr.T @ (b["centre"] - tr)) + t0  # the board's place in camera 0 identifies it in all cameras
                key = next((k for k in rows if np.linalg.norm(np.array(k) - c) < 0.3), tuple(c.round(2)))
                rows.setdefault(key, {})[cam] = tilt
        both_cams = {k: v for k, v in rows.items() if len(v) == 4}
        M = np.array([[v[c] for c in range(4)] for v in both_cams.values()])
        res = [both(d, cam=c) for c in range(4)]
        cc = np.corrcoef(M.T)[np.triu_indices(4, 1)]
        print(f"  {d[:10]} dt y per camera: p2p {[round(r[METHODS[0]][0], 1) for r in res]}, normals {[round(r[METHODS[1]][0], 1) for r in res]}")
        print(f"             {len(M)} boards in all four; tilt, mean over cameras {M.mean(1).round(2)}, spread over cameras {M.std(1).round(2)}, "
              f"correlation between cameras {cc.round(2)}")


SHIFTS = np.arange(-0.08, 0.0801, 0.005)


def image_of(drive, cam=0):
    frame = baseline(drive, METHODS[0])["diagnostics"]["camera_frame"]
    f = sorted(glob.glob(f"{ROOT}/{drive[:10]}/{drive}_extract/image_0{cam}/data/*.png"))[frame]
    return cv2.GaussianBlur(cv2.imread(f, cv2.IMREAD_GRAYSCALE).astype(np.float32), (0, 0), 1.5)


def sample(img, uv):
    """Bilinear; pixels beyond the border take the border's value."""
    u, v = np.clip(uv[:, 0], 0, img.shape[1] - 1.001), np.clip(uv[:, 1], 0, img.shape[0] - 1.001)
    x, y = u.astype(int), v.astype(int)
    a, b = u - x, v - y
    return ((1 - a) * (1 - b) * img[y, x] + a * (1 - b) * img[y, x + 1] + (1 - a) * b * img[y + 1, x] + a * b * img[y + 1, x + 1]).astype(float)


def pattern_shift(bs, p, value, ring, img, K, D, R, t):
    """Per board: (id, shift down [cm], shift right [cm], correlation) that best lays the returns' brightness over the
    image. A shift down of +x means: the extrinsic puts the points x too high."""
    out = []
    for b, i in zip(bs, select(bs, p, R, t, 0.15)):
        i = i[ring[i] < 64]
        if len(i) < 300:
            continue
        axes = []
        for e in ([0, 1.0, 0], [1.0, 0, 0]):  # down, right in the camera, within the board's plane
            a = np.array(e) - (np.array(e) @ b["n"]) * b["n"]
            axes.append(a / np.linalg.norm(a))
        axes[1] = np.cross(b["n"], axes[0]) * np.sign(np.cross(b["n"], axes[0]) @ axes[1] or 1.0)  # orthogonal to "down"
        P = p[i] @ R.T + t
        proj = lambda X: cv2.projectPoints(X, np.zeros(3), np.zeros(3), K, D)[0][:, 0]
        uv = proj(P)
        d = [(proj(P + 0.01 * a) - proj(P - 0.01 * a)) / 0.02 for a in axes]
        # Each laser has its own intensity scale: compare within a laser only.
        _, k = np.unique(ring[i], return_inverse=True)
        n = np.bincount(k)
        centred = lambda v: v - (np.bincount(k, v) / n)[k]
        y = centred(value[i])
        y /= np.linalg.norm(y) + 1e-12
        C = np.empty((len(SHIFTS), len(SHIFTS)))
        for g, dn in enumerate(SHIFTS):
            for h, rt in enumerate(SHIFTS):
                x = centred(sample(img, uv + dn * d[0] + rt * d[1]))
                C[g, h] = (x @ y) / (np.linalg.norm(x) + 1e-12)
        g, h = np.unravel_index(C.argmax(), C.shape)
        if C[g, h] < 0.3 or g in (0, len(SHIFTS) - 1) or h in (0, len(SHIFTS) - 1):
            continue
        fine = lambda a, b0, c: 0.5 * (a - c) / (a - 2 * b0 + c)
        dn = SHIFTS[g] + 0.005 * fine(C[g - 1, h], C[g, h], C[g + 1, h])
        rt = SHIFTS[h] + 0.005 * fine(C[g, h - 1], C[g, h], C[g, h + 1])
        out.append((b["id"], 100 * dn, 100 * rt, C[g, h]))
    return out


def step_h8():
    print("## H8 checkerboard pattern: shift of the points on the boards that fits the image best (no plane distances)")
    won = {"reference": 0, "point_to_plane": 0}
    for d in DRIVES:
        bs, L, Rr, tr = data(d)
        *_, K, D = reference(d, 0)
        img = image_of(d)
        # Known answer: brightness taken from the image along the real rays, 20 % noise, then 0 and 4 cm imposed.
        P = L["p"] @ Rr.T + tr
        ideal = sample(img, cv2.projectPoints(P, np.zeros(3), np.zeros(3), K, D)[0][:, 0])
        ideal += np.random.default_rng(0).normal(0, 0.2 * np.ptp(np.percentile(ideal, [5, 95])), len(ideal))
        known = [np.median([x[1] for x in pattern_shift(bs, L["p"], ideal, L["ring"], img, K, D, Rr, tr - np.array([0, y, 0]))]) for y in (0, 0.04)]
        ok = abs(known[0]) < 1 and abs(known[1] - 4) < 1
        print(f"  {d[:10]} known answer 0 / 4 cm: found {known[0]:+.2f} / {known[1]:+.2f} cm {'ok' if ok else 'NOT USABLE'}")
        off, _ = ring_offsets([x for x in DRIVES if x != d])
        q = shorten(L, off)
        poses = {"reference": (Rr, tr)}
        for m in METHODS:
            poses[m] = solve(bs, L["p"], m, Rr, tr)[:2]
        for m in METHODS:
            poses[m + ", lasers corrected"] = solve(bs, q, m, Rr, tr)[:2]
        med = {}
        for name, (R, t) in poses.items():
            x = pattern_shift(bs, L["p"], L["i"], L["ring"], img, K, D, R, t)
            if not x:
                print(f"    {name:34s} no board with a clear pattern")
                continue
            med[name] = np.median([abs(v[1]) for v in x])
            print(f"    {name:34s} down: median |shift| {med[name]:.1f} cm, mean {np.mean([v[1] for v in x]):+.1f}; right: median |shift| "
                  f"{np.median([abs(v[2]) for v in x]):.1f}; per board (id: down) " + " ".join(f"{v[0]}:{v[1]:+.1f}" for v in x) +
                  f"; correlation {np.median([v[3] for v in x]):.2f}")
        if ok and len(med) == len(poses):
            a, b = med["reference"], med["point_to_plane"]
            won["reference"] += a < b - 1
            won["point_to_plane"] += b < a - 1
    print(f"  drives won by more than 1 cm: {won}")


def camera_residuals(drive):
    """Per board and laser: mean along-ray residual [m] against the camera's board plane under the reference."""
    bs, L, Rr, tr = data(drive)
    out = []
    for b, i in zip(bs, select(bs, L["p"], Rr, tr, 0.15)):
        if len(i) < 300:
            continue
        p = L["p"][i]
        r = np.linalg.norm(p, axis=1)
        un = (p / r[:, None] @ Rr.T) @ b["n"]
        e = r + (b["d"] + b["n"] @ tr) / un
        k = L["ring"][i]
        rows = [(int(q), np.median(e[k == q])) for q in np.setdiff1d(k, [64]) if (k == q).sum() >= 20]
        out.append({"board": b, "place": Rr.T @ (b["centre"] - tr), "idx": i, "rows": rows})
    return out


def offsets_from(entries):
    """Offset per laser with one free constant per board and the 15 mm prior."""
    rows = [(j, q, e) for j, x in enumerate(entries) for q, e in x["rows"]]
    A = np.zeros((len(rows) + 64, 64 + len(entries)))
    y = np.zeros(len(A))
    for n, (j, q, e) in enumerate(rows):
        A[n, q] = A[n, 64 + j] = 1 / RING_NOISE_M
        y[n] = e / RING_NOISE_M
    A[len(rows):, :64] = np.eye(64) / PRIOR_M
    return np.linalg.lstsq(A, y, rcond=None)[0][:64]


def tilt_test(names):
    """(drive, board, lasers, tilt before, tilt predicted) [deg] of every board hit by at most 15 lasers."""
    res = {d: camera_residuals(d) for d in names}
    down, out = np.array([0, 1.0, 0]), []
    for d in names:
        bs, L, Rr, tr = data(d)
        for x in res[d]:
            if len(x["rows"]) > 15:
                continue
            others = [y for e in names if e != d for y in res[e] if np.linalg.norm(y["place"] - x["place"]) > 1.0]
            sub = {k: v[x["idx"]] for k, v in L.items()}

            def tilt(p):
                n = Rr @ plane(p)[0]
                n = n * np.sign(n @ x["board"]["n"])
                return np.degrees(np.arcsin(x["board"]["n"] @ down) - np.arcsin(n @ down))

            before = tilt(sub["p"])
            out.append((d, x["board"]["id"], len(x["rows"]), before, before - tilt(shorten(sub, offsets_from(others)))))
    return out


def read_tilt(out):
    """The rule of amendment 7b: (verdict, text)."""
    def stat(v):
        a, b = np.array([x[3] for x in v]), np.array([x[4] for x in v])
        return np.corrcoef(a, b)[0, 1], np.sqrt((a**2).mean()), np.sqrt(((a - b) ** 2).mean())

    c, a, b = stat(out)
    per = [stat([x for x in out if x[0] == d]) for d in dict.fromkeys(x[0] for x in out)]
    good = sum(p[0] > 0.7 and p[2] <= 0.7 * p[1] for p in per)
    verdict = "supported" if c > 0.7 and b <= 0.7 * a and good >= 4 else "excluded" if c < 0.3 or b >= a else "undecided"
    return verdict, (f"{verdict}: {len(out)} boards, correlation {c:.2f}, RMS tilt {a:.2f} -> {b:.2f} deg; {good} of {len(per)} drives meet it ("
                     + ", ".join(f"{p[0]:.2f}: {p[1]:.1f} -> {p[2]:.1f}" for p in per) + ")")


def made_up(kind, seed):
    """Ideal board points of all drives with laser offsets, or with tilted board places; names to pass to tilt_test."""
    g = np.random.default_rng(seed)
    off = np.r_[g.normal(0, 0.015, 64), 0]
    places, names = [], []
    for d in DRIVES:
        bs, L, Rr, tr = data(d)
        p = L["p"].copy()
        for b, i in zip(bs, select(bs, L["p"], Rr, tr, 0.4)):
            c = Rr.T @ (b["centre"] - tr)
            at = next((a for q, a in places if np.linalg.norm(q - c) < 1.0), None)
            if at is None:
                at = np.radians(g.normal(0, 3))
                places.append((c, at))
            n, dist = b["n"], b["d"]
            if kind == "tilts":
                axis = np.cross(n, [0, 1.0, 0])
                n = rodrigues(axis / np.linalg.norm(axis) * at) @ n
                dist = -n @ b["centre"]
            u = p[i] / np.linalg.norm(p[i], axis=1)[:, None]
            r = -(dist + n @ tr) / ((u @ Rr.T) @ n) + g.normal(0, 0.015, len(i))
            p[i] = u * (r + (off[L["ring"][i]] if kind == "lasers" else 0))[:, None]
        DATA[kind + d, 0] = (bs, {**L, "p": p}, Rr, tr)
        names.append(kind + d)
    return names


def step_h9():
    print("## H9 laser offsets and the tilt of boards that few lasers hit (amendments 7b, 7c: only \"supported\" counts)")
    found = {}
    for kind in ("lasers", "tilts"):
        v = []
        for seed in range(100, 120):
            names = made_up(kind, seed)
            v.append(read_tilt(tilt_test(names))[0])
            for n in names:
                del DATA[n, 0]
        found[kind] = v.count("supported")
        print(f"  control, made-up {kind}, 20 draws: " + ", ".join(f"{v.count(x)} {x}" for x in ("supported", "undecided", "excluded")))
    if found["tilts"] > 1:
        print("  false alarms: the test is not used")
        return
    out = tilt_test(DRIVES)
    for d in DRIVES:
        print(f"  {d[:10]} id (lasers): tilt, predicted [deg]  " + "  ".join(f"{x[1]} ({x[2]}): {x[3]:+.1f}, {x[4]:+.1f}" for x in out if x[0] == d))
    print("  " + read_tilt(out)[1])
    res = {d: camera_residuals(d) for d in DRIVES}
    better = {m: 0 for m in METHODS}
    for d in DRIVES:
        bs, L, Rr, tr = data(d)
        *_, K, D = reference(d, 0)
        img = image_of(d)
        q = shorten(L, offsets_from([x for e in DRIVES if e != d for x in res[e]]))
        for m in METHODS:
            a, b = solve(bs, L["p"], m, Rr, tr)[:2], solve(bs, q, m, Rr, tr)[:2]
            sa, sb = (np.median([abs(v[1]) for v in pattern_shift(bs, L["p"], L["i"], L["ring"], img, K, D, *x)] or [np.nan]) for x in (a, b))
            better[m] += sb < sa - 1
            print(f"  {d[:10]} {m:15s} dt y {diff(*a, Rr, tr)[1][1]:+.1f} -> {diff(*b, Rr, tr)[1][1]:+.1f} cm; pattern shift {sa:.1f} -> {sb:.1f} cm")
    print(f"  pattern shift better by more than 1 cm on: {better}")


os.makedirs(CACHE, exist_ok=True)
np.seterr(all="ignore")
if "port" in STEPS and not step_port():
    sys.exit("the port does not reproduce the algorithm: the tests are not run")
if "h1" in STEPS:
    step_h1()
if "h2" in STEPS:
    step_h2()
if "h3s" in STEPS:
    step_h3s()
base = {d: both(d) for d in DRIVES} if set(STEPS) & {"h3", "h4", "h5", "h6"} else None
for name in ("h3", "h4", "h5", "h6"):
    if name in STEPS:
        globals()[f"step_{name}"](base)
if "h7" in STEPS:
    step_h7()
if "h8" in STEPS:
    step_h8()
if "h9" in STEPS:
    step_h9()
