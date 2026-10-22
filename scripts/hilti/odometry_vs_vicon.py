"""Compare a lidar_imu run's LiDAR odometry (artifacts/lidar_trajectory.csv) with the bag's Vicon
poses (/vicon/phasma, the prism; ground truth for the tracking area) over the same time window:
path lengths, and relative motion over 1 s windows (the prism is rigidly mounted, so the rotation
angle and the length of the displacement of the rigid body agree up to the lever arm).

usage: python3 -I scripts/hilti/odometry_vs_vicon.py --pkgs <dir with rosbags> --bag <bag> --run <run dir>
         --origin-ns <IMU origin ns of the run's IMU stream>
"""
import argparse
import sys

ap = argparse.ArgumentParser()
ap.add_argument("--pkgs")
ap.add_argument("--bag", required=True)
ap.add_argument("--run", required=True)
ap.add_argument("--origin-ns", type=int, required=True)
args = ap.parse_args()
if args.pkgs:
    sys.path.insert(0, args.pkgs)
import numpy as np  # noqa: E402
from rosbags.rosbag1 import Reader  # noqa: E402
from rosbags.typesys import Stores, get_typestore  # noqa: E402

odo = np.loadtxt(f"{args.run}/artifacts/lidar_trajectory.csv", delimiter=",", skiprows=1)
t_odo = odo[:, 0] + args.origin_ns * 1e-9  # absolute s
p_odo = odo[:, 1:4]
ts = get_typestore(Stores.ROS1_NOETIC)
tv, pv, qv = [], [], []
with Reader(args.bag) as r:
    conn = [c for c in r.connections if c.topic == "/vicon/phasma"]
    for c, _, raw in r.messages(connections=conn, start=int((t_odo[0] - 1) * 1e9), stop=int((t_odo[-1] + 1) * 1e9)):
        m = ts.deserialize_ros1(raw, c.msgtype)
        tv.append(m.header.stamp.sec + m.header.stamp.nanosec * 1e-9)
        pv.append([m.pose.position.x, m.pose.position.y, m.pose.position.z])
tv, pv = np.array(tv), np.array(pv)
if len(tv) < 10:
    sys.exit("no Vicon poses in the window (the stamps may use another clock)")
pv_i = np.stack([np.interp(t_odo, tv, pv[:, k]) for k in range(3)], 1)
inside = (t_odo >= tv[0]) & (t_odo <= tv[-1])
seg = lambda p: np.linalg.norm(np.diff(p[inside], axis=0), axis=1).sum()
print(f"window {t_odo[inside][-1] - t_odo[inside][0]:.1f} s; path length odometry {seg(p_odo):.2f} m, Vicon {seg(pv_i):.2f} m,"
      f" ratio {seg(p_odo) / seg(pv_i):.4f}")
step = 10  # scans = 1 s
d_odo = np.linalg.norm(p_odo[step:] - p_odo[:-step], axis=1)[inside[step:] & inside[:-step]]
d_vic = np.linalg.norm(pv_i[step:] - pv_i[:-step], axis=1)[inside[step:] & inside[:-step]]
moving = d_vic > 0.2
print(f"1 s displacements (> 0.2 m, n={moving.sum()}): median ratio odometry/Vicon {np.median(d_odo[moving] / d_vic[moving]):.4f}")
