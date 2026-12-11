"""Compare a lidar_imu run's LiDAR odometry (artifacts/lidar_trajectory.csv) with a Hilti 2021 ground-truth
trajectory of the IMU (e.g. ground_truth/LAB_Survey_2_imu.txt: "timestamp_s tx ty tz qx qy qz qw", trajectory
of the alphasense IMU frame) over the same time window (KI-4).

The odometry (LiDAR poses) is turned into an IMU trajectory with the provider calibration (calibration.yaml:
os_lidar and os_sensor poses relative to the IMU, ROS tf convention), so both describe the same point; then the
displacement norms and rotation angles over 1 s windows are compared (norms and angles, so the unknown
odometry-world to ground-truth rotation does not matter). Diagnostics as odometry_vs_vicon.py: the time offset that
best aligns the speeds, and the ratio binned by the window's rotation and speed.

usage: python3 -I scripts/hilti/odometry_vs_groundtruth.py --run <run dir> --origin-ns <IMU origin ns of the run's
         IMU stream> --calibration <calibration.yaml> --groundtruth <..._imu.txt>
"""
import argparse

import numpy as np
import yaml

ap = argparse.ArgumentParser()
ap.add_argument("--run", required=True)
ap.add_argument("--origin-ns", type=int, required=True)
ap.add_argument("--calibration", required=True)
ap.add_argument("--groundtruth", required=True)
ap.add_argument("--window-scans", type=int, default=10, help="scans per comparison window (10 = 1 s)")
args = ap.parse_args()


def quat(q):
    x, y, z, w = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def T(entry):
    M = np.eye(4)
    M[:3, :3] = quat(entry["extrinsics"]["quaternion"])
    M[:3, 3] = entry["extrinsics"]["translation"]
    return M


def angle(Ra, Rb):
    return np.degrees(np.arccos(np.clip((np.trace(Ra.T @ Rb) - 1) / 2, -1, 1)))


odo = np.loadtxt(f"{args.run}/artifacts/lidar_trajectory.csv", delimiter=",", skiprows=1)
t_odo = odo[:, 0] + args.origin_ns * 1e-9  # absolute s
p_odo, q_odo = odo[:, 1:4], odo[:, 4:8]
s = yaml.safe_load(open(args.calibration))["sensors"]
T_imu_lidar = T(s["os_lidar"]) @ T(s["os_sensor"])
T_lidar_imu = np.linalg.inv(T_imu_lidar)
# IMU pose in the odometry world: T_wl T_l_imu.
R_lw = [quat(q) for q in q_odo]
p_imu_odo = np.array([R @ T_lidar_imu[:3, 3] + p for R, p in zip(R_lw, p_odo)])
R_imu_odo = [R @ T_lidar_imu[:3, :3] for R in R_lw]

gt = np.loadtxt(args.groundtruth, comments="#")
tg, pg, qg = gt[:, 0], gt[:, 1:4], gt[:, 4:8]
order = np.argsort(tg, kind="stable")
tg, pg, qg = tg[order], pg[order], qg[order]
keep = np.concatenate([[True], np.diff(tg) > 0])
tg, pg, qg = tg[keep], pg[keep], qg[keep]
print(f"ground truth {len(tg)} poses over {tg[-1] - tg[0]:.1f} s (median step {np.median(np.diff(tg)) * 1e3:.1f} ms); "
      f"odometry {len(t_odo)} scans over {t_odo[-1] - t_odo[0]:.1f} s")


def gt_at(t):
    p = np.stack([np.interp(t, tg, pg[:, k]) for k in range(3)], 1)
    idx = np.clip(np.searchsorted(tg, t), 0, len(tg) - 1)  # nearest-after pose for the rotation (5 ms steps)
    return p, [quat(qg[i]) for i in idx]


def compare(off):
    t = t_odo + off
    inside = (t >= tg[0]) & (t <= tg[-1])
    p, R = gt_at(t)
    return inside, p, R


step = args.window_scans
inside, pg_i, Rg_i = compare(0.0)
both = inside[step:] & inside[:-step]
seg = lambda p: np.linalg.norm(np.diff(p[inside], axis=0), axis=1).sum()
print(f"window {t_odo[inside][-1] - t_odo[inside][0]:.1f} s; IMU path length odometry {seg(p_imu_odo):.2f} m, "
      f"ground truth {seg(pg_i):.2f} m")

# Time offset: maximise the correlation of 0.1 s speeds.
sp_odo = np.linalg.norm(np.diff(p_imu_odo, axis=0), axis=1)
best = (0.0, -1.0)
for off in np.arange(-0.5, 0.5001, 0.005):
    ins, p, _ = compare(off)
    sp = np.linalg.norm(np.diff(p, axis=0), axis=1)
    m = ins[1:] & ins[:-1]
    c = np.corrcoef(sp_odo[m], sp[m])[0, 1]
    if c > best[1]:
        best = (off, c)
print(f"best ground-truth time offset {best[0] * 1e3:+.0f} ms (speed correlation {best[1]:.3f})")

for label, off in (("as stamped", 0.0), ("after the offset", best[0])):
    ins, p, R = compare(off)
    bw = ins[step:] & ins[:-step]
    d_odo = np.linalg.norm(p_imu_odo[step:] - p_imu_odo[:-step], axis=1)[bw]
    d_gt = np.linalg.norm(p[step:] - p[:-step], axis=1)[bw]
    rot_odo = np.array([angle(R_imu_odo[i], R_imu_odo[i + step]) for i in range(len(R_imu_odo) - step)])[bw]
    rot_gt = np.array([angle(R[i], R[i + step]) for i in range(len(R) - step)])[bw]
    mv = d_gt > 0.2
    ratio = d_odo / np.maximum(d_gt, 1e-9)
    turning = rot_gt > 5
    print(f"{label}: displacement over {step / 10:.0f} s (> 0.2 m, n={mv.sum()}): median ratio odometry/ground truth "
          f"{np.median(ratio[mv]):.4f} (IQR {np.percentile(ratio[mv], 25):.4f}-{np.percentile(ratio[mv], 75):.4f}), "
          f"median |difference| {np.median(np.abs(d_odo - d_gt)[mv]) * 1e3:.1f} mm; rotation (> 5 deg, n={turning.sum()}): "
          f"median ratio {np.median(rot_odo[turning] / rot_gt[turning]):.4f}")
    for name, v, edges in (("rotation per window [deg]", rot_gt, [0, 10, 20, 40, 400]),
                           ("IMU speed [m/s]", d_gt * 10 / step, [0.2, 0.4, 0.6, 1.0, 5])):
        cells = []
        for lo, hi in zip(edges[:-1], edges[1:]):
            m = mv & (v >= lo) & (v < hi)
            if m.sum() >= 10:
                cells.append(f"[{lo},{hi}) n={m.sum()} {np.median(ratio[m]):.3f}")
        print(f"  ratio by {name}: " + "; ".join(cells))
