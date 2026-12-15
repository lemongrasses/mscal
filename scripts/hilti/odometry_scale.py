"""Scale of a lidar_imu run's LiDAR odometry against a reference trajectory (KI-4 baseline; method and reading
fixed in docs/evidence/benchmark_plan.md, addendum 6).

Reference: --groundtruth LAB_Survey_2_imu.txt (position of the alphasense IMU), or --bag ..._Run_2.bag (Vicon pose of
the prism, /vicon/phasma; the prism's place from /tf_static). The odometry is moved to that point with the
provider calibration. Scale: windows without overlap, one similarity fit per window with the reference as the
regressor, pooled numerators / denominators (odometry noise does not bias it); 95 % bootstrap over the windows.

The Hilti ground-truth file repeats each pose 3-4 times with one stamp and interleaves a second copy of the same
trajectory stamped about 35 ms later; the repeated series is used (--series single for the other one).

usage: python3 -I scripts/hilti/odometry_scale.py --run <run dir> --scans <lidar0/data.csv> --calibration <yaml>
         (--groundtruth <txt> [--series repeated|single] | --bag <bag> --pkgs <dir with rosbags>)
       ... --selftest   (known scale, offset, noise and drift injected into the reference; no odometry needed)
"""
import argparse
import json
import sys

import numpy as np
import yaml

ap = argparse.ArgumentParser()
ap.add_argument("--run")
ap.add_argument("--scans", required=True)
ap.add_argument("--calibration", required=True)
ap.add_argument("--groundtruth")
ap.add_argument("--series", default="repeated", choices=["repeated", "single"])
ap.add_argument("--bag")
ap.add_argument("--pkgs")
ap.add_argument("--selftest", action="store_true")
ap.add_argument("--json", help="also write the numbers here")
args = ap.parse_args()
if bool(args.groundtruth) == bool(args.bag) or not (args.run or args.selftest):
    sys.exit("give --groundtruth or --bag, and --run or --selftest")
RATE = 10  # scans per second


def rot(q):
    x, y, z, w = np.asarray(q, float) / np.linalg.norm(q)
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def pose(entry):
    M = np.eye(4)
    M[:3, :3], M[:3, 3] = rot(entry["extrinsics"]["quaternion"]), entry["extrinsics"]["translation"]
    return M


def load_groundtruth(path, series, origin):
    """(t, position) of one of the two interleaved series, mean position per 10 ms stamp."""
    groups = {}
    with open(path) as f:
        for line in f:
            if not line.startswith("#"):
                v = line.split()
                sec, _, frac = v[0].partition(".")
                stamp = (int(sec) * 10**9 + int(frac.ljust(9, "0")) - origin) * 1e-9
                groups.setdefault(tuple(v[1:]), []).append(stamp)
    rows, odd = [], 0
    for values, stamps in groups.items():
        u, c = np.unique(np.round(stamps, 6), return_counts=True)
        if series == "repeated" and c.max() >= 2:
            rows.append((u[c.argmax()], *map(float, values[:3])))
            odd += len(u) > 1
        elif series == "single" and len(stamps) == 1:
            rows.append((u[0], *map(float, values[:3])))
    a = np.array(rows)
    t, inv, n = np.unique(a[:, 0], return_inverse=True, return_counts=True)
    print(f"ground truth, {series} series: {len(a)} poses ({odd} with one more copy at another stamp) -> {len(t)} stamps, "
          f"{t[-1] - t[0]:.1f} s, longest gap {np.diff(t).max() * 1e3:.0f} ms")
    return t, np.stack([np.bincount(inv, a[:, k]) / n for k in (1, 2, 3)], 1)


def load_vicon(path, pkgs, origin, t0, t1):
    if pkgs:
        sys.path.append(pkgs)
    from rosbags.rosbag1 import Reader
    from rosbags.typesys import Stores, get_types_from_msg, get_typestore
    ts = get_typestore(Stores.ROS1_NOETIC)
    points, t, p = {}, [], []
    with Reader(path) as r:
        tf = [c for c in r.connections if c.topic == "/tf_static"]
        ts.register(get_types_from_msg(tf[0].msgdef.data if hasattr(tf[0].msgdef, "data") else tf[0].msgdef, tf[0].msgtype))
        for c, _, raw in r.messages(connections=tf):
            for m in ts.deserialize_ros1(raw, c.msgtype).transforms:
                v, q = m.transform.translation, m.transform.rotation
                M = np.eye(4)
                M[:3, :3], M[:3, 3] = rot([q.x, q.y, q.z, q.w]), [v.x, v.y, v.z]
                points[m.child_frame_id.lstrip("/")] = (m.header.frame_id.lstrip("/"), M)
        vicon = [c for c in r.connections if c.topic == "/vicon/phasma"]
        for c, _, raw in r.messages(connections=vicon, start=origin + int((t0 - 1) * 1e9), stop=origin + int((t1 + 1) * 1e9)):
            m = ts.deserialize_ros1(raw, c.msgtype)
            t.append((m.header.stamp.sec * 10**9 + m.header.stamp.nanosec - origin) * 1e-9)
            p.append([m.pose.position.x, m.pose.position.y, m.pose.position.z])
    def in_imu(name):
        M = np.eye(4)
        while name != "imu":
            if name not in points:
                sys.exit(f"'{name}' is not connected to the IMU in /tf_static")
            name, M = points[name][0], points[name][1] @ M
        return M[:3, 3]

    if len(t) < 100:
        sys.exit("no Vicon poses in the recording")
    t, p = np.array(t), np.array(p)
    back, same = int((np.diff(t) < 0).sum()), int((np.diff(p, axis=0) == 0).all(1).sum())
    print(f"Vicon: {len(t)} poses, {t[-1] - t[0]:.1f} s, median step {np.median(np.diff(t)) * 1e3:.1f} ms, longest gap "
          f"{np.diff(t).max() * 1e3:.0f} ms, stamps running backwards {back}, pose repeated {same}")
    order = np.argsort(t, kind="stable")
    t, p = t[order], p[order]
    keep = np.r_[True, np.diff(t) > 0]
    return t[keep], p[keep], {"prism": in_imu("prism"), "optitrack_marker": in_imu("optitrack_marker")}


def at(t, tr, pr):
    return np.stack([np.interp(t, tr, pr[:, k]) for k in range(3)], 1)


def fits(p, q, inside, width):
    """Similarity fit p = s R q + t per window: (first scan, R, numerator, denominator, residual sum, n)."""
    out = []
    for i in range(0, len(p) - width, width):
        w = slice(i, i + width + 1)
        if not inside[w].all() or np.linalg.norm(np.diff(q[w], axis=0), axis=1).sum() < 0.5:
            continue
        a, b = p[w] - p[w].mean(0), q[w] - q[w].mean(0)
        U, _, Vt = np.linalg.svd(a.T @ b)
        R = U @ np.diag([1, 1, np.sign(np.linalg.det(U @ Vt))]) @ Vt
        rb = b @ R.T
        num, den = (a * rb).sum(), (b * b).sum()
        out.append((i, R, num, den, ((a - num / den * rb) ** 2).sum(), width + 1))
    return out


def pooled(f):
    return sum(x[2] for x in f) / sum(x[3] for x in f)


def evaluate(t, p, R_body, tr, pr):
    """Offset, scale with its interval, scale by window length and by rotation."""
    def cost(off, width=10 * RATE):
        q, ins = at(t + off, tr, pr), (t + off >= tr[0]) & (t + off <= tr[-1])
        f = fits(p, q, ins, width)
        return sum(x[4] for x in f) / sum(x[5] for x in f), f, q

    grid = np.arange(-0.2, 0.2001, 0.005)
    c = np.array([cost(o)[0] for o in grid])
    k = int(np.clip(c.argmin(), 1, len(grid) - 2))
    bend = c[k - 1] - 2 * c[k] + c[k + 1]
    off = grid[k] + (0.005 * 0.5 * (c[k - 1] - c[k + 1]) / bend if bend > 0 else 0.0)
    msq, f, q = cost(off)
    num, den = np.array([x[2] for x in f]), np.array([x[3] for x in f])
    pick = np.random.default_rng(1).integers(0, len(f), (10000, len(f)))
    boot = num[pick].sum(1) / den[pick].sum(1)
    res = {"offset_ms": off * 1e3, "scale": pooled(f), "ci95": np.percentile(boot, [2.5, 97.5]).tolist(), "windows": len(f),
           "residual_rms_mm": np.sqrt(msq) * 1e3, "window_scales": (num / den).round(4).tolist(),
           "scale_at_zero_offset": pooled(cost(0.0)[1]),
           "scale_5s": pooled(cost(off, 5 * RATE)[1]), "scale_20s": pooled(cost(off, 20 * RATE)[1])}
    # 1 s displacements along the reference's direction (linear in the odometry), by rotation in that second.
    rows = []
    for i, R, *_ in f:
        for j in range(i, i + 10 * RATE - RATE + 1):
            dp, dq = p[j + RATE] - p[j], R @ (q[j + RATE] - q[j])
            turn = np.degrees(np.arccos(np.clip((np.trace(R_body[j].T @ R_body[j + RATE]) - 1) / 2, -1, 1)))
            rows.append((turn, dp @ dq, dq @ dq, np.linalg.norm(dp), np.linalg.norm(dq)))
    r = np.array(rows)
    moving = r[:, 4] > 0.2
    res["norm_ratio_earlier_metric"] = float(np.median(r[moving, 3] / r[moving, 4]))
    bins = {}
    for lo, hi in ((0, 10), (10, 20), (20, 40), (40, 400), (0, 40)):
        m = (r[:, 0] >= lo) & (r[:, 0] < hi)
        if m.sum() >= 10:
            bins[f"{lo}-{hi}"] = (int(m.sum()), float(r[m, 1].sum() / r[m, 2].sum()))
    res["by_rotation_deg_per_s"] = bins
    return res


def fit_point(t, R_all, x_all, start, R_body, tr, pr, width=10 * RATE):
    """The point of the LiDAR frame whose trajectory fits the reference best (Gauss-Newton on the windows' residuals)."""
    x = np.array(start, float)
    r = evaluate(t, R_all @ x + x_all, R_body, tr, pr)
    for _ in range(8):
        off = r["offset_ms"] * 1e-3
        q, ins = at(t + off, tr, pr), (t + off >= tr[0]) & (t + off <= tr[-1])
        p, A, b = R_all @ x + x_all, [], []
        for i, R, num, den, *_ in fits(p, q, ins, width):
            w = slice(i, i + width + 1)
            A.append((R_all[w] - R_all[w].mean(0)).reshape(-1, 3))  # the window's fit removes the mean
            b.append((num / den * (q[w] - q[w].mean(0)) @ R.T - (p[w] - p[w].mean(0))).reshape(-1))
        step = np.linalg.lstsq(np.concatenate(A), np.concatenate(b), rcond=None)[0]
        x = x + step
        r = evaluate(t, R_all @ x + x_all, R_body, tr, pr)
        if np.linalg.norm(step) < 1e-4:
            break
    return x, r


def show(name, r):
    print(f"{name}: scale {r['scale']:.4f} (95 % {r['ci95'][0]:.4f}-{r['ci95'][1]:.4f}, {r['windows']} windows of 10 s), offset "
          f"{r['offset_ms']:+.1f} ms, residual {r['residual_rms_mm']:.1f} mm RMS")
    print(f"  5 s {r['scale_5s']:.4f}, 20 s {r['scale_20s']:.4f}; at zero offset {r['scale_at_zero_offset']:.4f}; "
          f"earlier metric (median norm ratio, 1 s) {r['norm_ratio_earlier_metric']:.4f}")
    print("  by rotation [deg/s]: " + "; ".join(f"{k} n={n} {s:.4f}" for k, (n, s) in r["by_rotation_deg_per_s"].items()))


stamps = np.loadtxt(args.scans, delimiter=",", skiprows=1, usecols=0, dtype=np.int64)
origin = int(stamps[0])
t_scan = (stamps - origin) * 1e-9
s = yaml.safe_load(open(args.calibration))["sensors"]
T_lidar_imu = np.linalg.inv(pose(s["os_lidar"]) @ pose(s["os_sensor"]))
points_imu = {"imu": np.zeros(3)}  # the LAB ground truth is the IMU's own trajectory
if args.groundtruth:
    tr, pr = load_groundtruth(args.groundtruth, args.series, origin)
else:
    tr, pr, points_imu = load_vicon(args.bag, args.pkgs, origin, t_scan[0], t_scan[-1])
candidates = {k: T_lidar_imu[:3, :3] @ v + T_lidar_imu[:3, 3] for k, v in points_imu.items()}

if args.selftest:
    rng, bad = np.random.default_rng(7), False
    t = t_scan[(t_scan > tr[0] + 0.3) & (t_scan < tr[-1] - 0.3)]
    for truth in (0.98, 1.0):
        yaw = np.radians(0.05) * t + 0.7
        R = [np.array([[np.cos(a), -np.sin(a), 0], [np.sin(a), np.cos(a), 0], [0, 0, 1]]) for a in yaw]
        q = at(t + 0.035, tr, pr)
        dq = np.diff(q, axis=0, prepend=q[:1])
        p = truth * np.cumsum([m @ d for m, d in zip(R, dq)], axis=0) + rng.normal(0, 0.01, q.shape)
        r = evaluate(t, p, R, tr, pr)
        ok = abs(r["scale"] - truth) < 1e-3 and abs(r["offset_ms"] - 35) < 3
        bad |= not ok
        show(f"selftest, injected {truth} / +35 ms / 10 mm: {'ok' if ok else 'FAILED'}", r)
    sys.exit(int(bad))

odo = np.loadtxt(f"{args.run}/artifacts/lidar_trajectory.csv", delimiter=",", skiprows=1)
# One row per scan; the printed time (6 digits) only checks which scan is the first.
steps = np.diff(odo[:, 0])
first = [k for k in range(len(t_scan) - len(odo) + 1) if np.abs(np.diff(t_scan[k:k + len(odo)]) - steps).max() < 1.1e-3]
if len(first) != 1:
    sys.exit(f"the trajectory's {len(odo)} rows match {len(first)} places in the scan list; need exactly one")
t = t_scan[first[0]:first[0] + len(odo)]
R_body = [rot(q) for q in odo[:, 4:8]]
R_all, x_all = np.array(R_body), odo[:, 1:4]


def track(point):
    return R_all @ point + x_all


print(f"odometry: {len(t)} scans, {t[-1] - t[0]:.1f} s")
results = {}
for name, point in candidates.items():
    results[name] = evaluate(t, track(point), R_body, tr, pr) | {"point_lidar_m": point.round(4).tolist()}
    show(f"point '{name}' {np.round(point, 3)} m in the LiDAR frame", results[name])
if args.bag:  # which point the reference follows: fitted from the better candidate, then shown beside both
    best = min(results, key=lambda k: results[k]["residual_rms_mm"])
    x, r = fit_point(t, R_all, x_all, candidates[best], R_body, tr, pr)
    results["fitted"] = r | {"point_lidar_m": x.round(4).tolist()}
    show(f"fitted point {np.round(x, 3)} m in the LiDAR frame", r)
    print("  distance of the fitted point: " + ", ".join(f"{np.linalg.norm(x - c) * 1e3:.0f} mm from {k}" for k, c in candidates.items()))
    # The same fit on a made-up recording with these rotations and a known point: how well can it be found here?
    rng = np.random.default_rng(3)
    for name, c in candidates.items():
        q = at(t + 0.02, tr, pr)
        made = 0.99 * q + rng.normal(0, 0.01, q.shape) - R_all @ c  # the LiDAR position that puts point c at 0.99 q
        y, ry = fit_point(t, R_all, made, np.mean(list(candidates.values()), axis=0), R_body, tr, pr)
        print(f"  check of the fit: made with '{name}', scale 0.99: found {np.linalg.norm(y - c) * 1e3:.1f} mm from it, scale {ry['scale']:.4f}")
if args.json:
    with open(args.json, "w") as f:
        json.dump(results, f, indent=1)
