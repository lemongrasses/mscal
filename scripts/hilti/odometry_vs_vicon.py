"""Compare a lidar_imu run's LiDAR odometry (artifacts/lidar_trajectory.csv) with the bag's Vicon
poses (/vicon/phasma: the prism, ground truth for the tracking area) over the same time window.

The odometry is turned into a prism trajectory (p_prism_w = R_wl p_prism_l + p_wl) with the prism's
position in the LiDAR frame from the provider calibration: /tf_static imu -> prism and
calibration.yaml's os_sensor pose (both ROS tf convention), so both trajectories describe the same
point; then path lengths and displacements over 1 s windows are compared (norms, so the unknown
odometry-world to Vicon rotation does not matter). Diagnostics for a shortfall: the Vicon-LiDAR time
offset that best aligns the speeds, and the ratio binned by the window's rotation and speed.

usage: python3 -I scripts/hilti/odometry_vs_vicon.py --pkgs <dir with rosbags> --bag <bag> --run <run dir>
         --origin-ns <IMU origin ns of the run's IMU stream> --calibration <calibration.yaml>
"""
import argparse
import sys

ap = argparse.ArgumentParser()
ap.add_argument("--pkgs")
ap.add_argument("--bag", required=True)
ap.add_argument("--run", required=True)
ap.add_argument("--origin-ns", type=int, required=True)
ap.add_argument("--calibration", required=True)
args = ap.parse_args()
if args.pkgs:
    sys.path.insert(0, args.pkgs)
import numpy as np  # noqa: E402
import yaml  # noqa: E402
from rosbags.rosbag1 import Reader  # noqa: E402
from rosbags.typesys import Stores, get_types_from_msg, get_typestore  # noqa: E402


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


odo = np.loadtxt(f"{args.run}/artifacts/lidar_trajectory.csv", delimiter=",", skiprows=1)
t_odo = odo[:, 0] + args.origin_ns * 1e-9  # absolute s
p_odo, q_odo = odo[:, 1:4], odo[:, 4:8]
s = yaml.safe_load(open(args.calibration))["sensors"]
T_imu_lidar = T(s["os_lidar"]) @ T(s["os_sensor"])
ts = get_typestore(Stores.ROS1_NOETIC)
tv, pv = [], []
p_prism_imu = None
with Reader(args.bag) as r:
    tf = [c for c in r.connections if c.topic == "/tf_static"][0]
    ts.register(get_types_from_msg(tf.msgdef.data if hasattr(tf.msgdef, "data") else tf.msgdef, tf.msgtype))
    for c, _, raw in r.messages(connections=[tf]):
        for tr in ts.deserialize_ros1(raw, c.msgtype).transforms:
            if tr.header.frame_id == "imu" and tr.child_frame_id == "prism":
                v = tr.transform.translation
                p_prism_imu = np.array([v.x, v.y, v.z])
        if p_prism_imu is not None:
            break
    conn = [c for c in r.connections if c.topic == "/vicon/phasma"]
    for c, _, raw in r.messages(connections=conn, start=int((t_odo[0] - 1) * 1e9), stop=int((t_odo[-1] + 1) * 1e9)):
        m = ts.deserialize_ros1(raw, c.msgtype)
        tv.append(m.header.stamp.sec + m.header.stamp.nanosec * 1e-9)
        pv.append([m.pose.position.x, m.pose.position.y, m.pose.position.z])
if p_prism_imu is None:
    sys.exit("no imu -> prism in /tf_static")
tv, pv = np.array(tv), np.array(pv)
if len(tv) < 10:
    sys.exit("no Vicon poses in the window (the stamps may use another clock)")
p_prism_l = np.linalg.inv(T_imu_lidar) @ np.append(p_prism_imu, 1.0)
prism_odo = np.array([quat(q) @ p_prism_l[:3] + p for q, p in zip(q_odo, p_odo)])
pv_i = np.stack([np.interp(t_odo, tv, pv[:, k]) for k in range(3)], 1)
inside = (t_odo >= tv[0]) & (t_odo <= tv[-1])
seg = lambda p: np.linalg.norm(np.diff(p[inside], axis=0), axis=1).sum()
print(f"prism in the LiDAR frame {np.round(p_prism_l[:3], 4)} m")
print(f"window {t_odo[inside][-1] - t_odo[inside][0]:.1f} s; prism path length odometry {seg(prism_odo):.2f} m, "
      f"Vicon {seg(pv_i):.2f} m (includes Vicon jitter)")
step = 10  # scans = 1 s
both = inside[step:] & inside[:-step]
d_odo = np.linalg.norm(prism_odo[step:] - prism_odo[:-step], axis=1)[both]
d_vic = np.linalg.norm(pv_i[step:] - pv_i[:-step], axis=1)[both]
moving = d_vic > 0.2
print(f"prism displacement over 1 s (> 0.2 m, n={moving.sum()}): median ratio odometry/Vicon "
      f"{np.median(d_odo[moving] / d_vic[moving]):.4f}, median |difference| {np.median(np.abs(d_odo - d_vic)[moving]) * 1e3:.1f} mm")

# Time offset between the Vicon and LiDAR stamps: maximise the correlation of 0.1 s speeds.
sp_odo = np.linalg.norm(np.diff(prism_odo, axis=0), axis=1)
best = (0.0, -1.0)
for off in np.arange(-0.5, 0.5001, 0.005):
    pv_o = np.stack([np.interp(t_odo + off, tv, pv[:, k]) for k in range(3)], 1)
    sp_v = np.linalg.norm(np.diff(pv_o, axis=0), axis=1)
    c = np.corrcoef(sp_odo[inside[1:]], sp_v[inside[1:]])[0, 1]
    if c > best[1]:
        best = (off, c)
off = best[0]
pv_o = np.stack([np.interp(t_odo + off, tv, pv[:, k]) for k in range(3)], 1)
d_vo = np.linalg.norm(pv_o[step:] - pv_o[:-step], axis=1)[both]
ratio = d_odo / np.maximum(d_vo, 1e-9)
mv = d_vo > 0.2
print(f"best Vicon time offset {off * 1e3:+.0f} ms (speed correlation {best[1]:.3f}); ratio after it {np.median(ratio[mv]):.4f}")
# Rotation of the LiDAR over each window (from the odometry quaternions) and speed.
rot = []
for i in range(len(q_odo) - step):
    Ra, Rb = quat(q_odo[i]), quat(q_odo[i + step])
    rot.append(np.degrees(np.arccos(np.clip((np.trace(Ra.T @ Rb) - 1) / 2, -1, 1))))
rot = np.array(rot)[both]
for name, v, edges in (("rotation per s [deg]", rot, [0, 10, 20, 40, 400]), ("prism speed [m/s]", d_vo, [0.2, 0.6, 1.0, 1.4, 5])):
    cells = []
    for lo, hi in zip(edges[:-1], edges[1:]):
        m = mv & (v >= lo) & (v < hi)
        if m.sum() >= 10:
            cells.append(f"[{lo},{hi}) n={m.sum()} {np.median(ratio[m]):.3f}")
    print(f"ratio by {name}: " + "; ".join(cells))
