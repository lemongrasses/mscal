"""Compare lidar_imu runs on a Hilti SLAM Challenge 2021 recording with the provider's calibration.yaml
(reference-tool comparison, not ground truth).

calibration.yaml lists each frame's pose in its parent (ROS tf convention, p_parent = R p_child + t,
quaternions x y z w; checked on real data: the Ouster IMU vs the alphasense IMU rotation matches this
reading to 0.17 deg, the inverse to 0.56 deg). The Ouster points are in os_sensor, the child of
os_lidar, so the reference is T_imu_os_sensor = T_imu_os_lidar * T_os_lidar_os_sensor; for the
Ouster IMU, T_os_imu_os_sensor = T_imu_os_imu^-1 * T_imu_os_sensor.

usage: python3 -I scripts/hilti/compare_lidar_imu.py <workspace> <calibration.yaml> [n_runs]
"""
import glob
import json
import os
import sys

import numpy as np
import yaml

ws, cal = sys.argv[1], sys.argv[2]
n_runs = int(sys.argv[3]) if len(sys.argv) > 3 else 2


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


def angle(A, B):
    return np.degrees(np.arccos(np.clip((np.trace(A.T @ B) - 1) / 2, -1, 1)))


s = yaml.safe_load(open(cal))["sensors"]
T_imu_sensor = T(s["os_lidar"]) @ T(s["os_sensor"])
refs = {"imu": T_imu_sensor, "os_imu": np.linalg.inv(T(s["os_imu"])) @ T_imu_sensor}
sensors = {x["id"]: x["name"] for x in json.load(open(f"{ws}/workspace.json"))["sensors"]}
runs = sorted(glob.glob(f"{ws}/runs/run_*/run.json"), key=os.path.getmtime)[-n_runs:]
for path in runs:
    r = json.load(open(path))
    imu = sensors.get(r["sensors"][1], r["sensors"][1])
    ref = refs["os_imu" if imu == "os_imu" else "imu"]
    if r["status"] != "succeeded":
        print(f"{imu}: run {r['status']}: {r['message']}")
        continue
    Ti = np.eye(4)
    Ti[:3, :3] = np.array(r["result"]["T_imu_lidar"]["rotation"])
    Ti[:3, 3] = r["result"]["T_imu_lidar"]["translation"]
    d = r["diagnostics"]
    dt = (Ti[:3, 3] - ref[:3, 3]) * 1e3
    print(f"ouster vs {imu}: rotation {angle(Ti[:3, :3], ref[:3, :3]):.3f} deg, translation {np.linalg.norm(dt):.1f} mm "
          f"({dt[0]:+.1f} {dt[1]:+.1f} {dt[2]:+.1f}), time shift {r['result']['timeshift_lidar_imu_s'] * 1e3:+.2f} ms")
    print(f"   t_imu_lidar {np.round(Ti[:3, 3], 4)}  reference {np.round(ref[:3, 3], 4)}")
    print(f"   odometry {d['odometry']}, excitation {np.round(d['excitation_rad_s'], 3)},"
          f" angular acceleration {np.round(d['angular_acceleration_excitation_rad_s2'], 3)}")
    print(f"   accel {d['accel']}\n   segments {d['segments']}")
