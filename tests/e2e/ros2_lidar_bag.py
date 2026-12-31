"""Synthetic ROS 2 bags with an Ouster-like LiDAR, an IMU and a camera, for test_convert_rosbag2_lidar.py. Nothing is stored:
a test makes its bag. What went in is returned as arrays, so that a test compares with those and not with what a converter read.

The scene is the one of tests/unit/lidar_imu_scene.hpp (a room with boxes, turning about every axis, every point measured at its own
time), here with the clouds as the Ouster driver sends them: rows x columns, destaggered (so the rows' times differ), a place without
a return is there too. Field names, types and offsets of the two layouts follow the driver's own headers
(github.com/ouster-lidar/ouster-ros, branch ros2 at bbe9a89, read 2026-12-24: os_point.h, sensor_point_types.h); the offsets are those
of the structs with their padding. `ring_u8` is the ring's type in the Koide recording of 2023.

Clocks: everything happens on the host's time. A sensor's stamp is that time minus its clock's zero, and a scan's stamp is that of its
first column. Truth of the extrinsic: p_imu = R_IL p_lidar + T_IL."""

import os
import shutil

import numpy as np

T0 = 1_700_000_000_000_000_000  # host time at the start
UPTIME0 = T0 - 1_743_000_000_000  # the zero of a LiDAR clock that counts from power-on
SWEEP_NS = 100_000_000
U8, U16, U32, F32 = 2, 4, 6, 7  # sensor_msgs/PointField datatypes
NUMPY = {U8: "<u1", U16: "<u2", U32: "<u4", F32: "<f4"}
XYZ = [("x", 0, F32), ("y", 4, F32), ("z", 8, F32)]
LAYOUTS = {  # name, offset, datatype; every point takes 48 bytes
    "original": XYZ + [("intensity", 16, F32), ("t", 20, U32), ("reflectivity", 24, U16), ("ring", 26, U16), ("ambient", 28, U16),
                       ("range", 32, U32)],
    "ring_u8": XYZ + [("intensity", 16, F32), ("t", 20, U32), ("reflectivity", 24, U16), ("ring", 26, U8), ("ambient", 28, U16),
                      ("range", 32, U32)],
    "native": XYZ + [("t", 16, U32), ("ring", 20, U16), ("range", 24, U32), ("signal", 28, U16), ("reflectivity", 30, U8),
                     ("flags", 31, U8), ("near_ir", 32, U16), ("window", 34, U8)],
    "xyzir": XYZ + [("intensity", 16, F32), ("ring", 20, U16)],
    "xyzi": XYZ + [("intensity", 16, F32)],
}


def rotation(v):
    """Rotation matrices of rotation vectors (..., 3)."""
    v = np.asarray(v, float)
    a = np.linalg.norm(v, axis=-1)[..., None, None]
    k = np.zeros(v.shape[:-1] + (3, 3))
    k[..., 0, 1], k[..., 0, 2], k[..., 1, 2] = -v[..., 2], v[..., 1], -v[..., 0]
    k -= np.swapaxes(k, -1, -2)
    small = a < 1e-12
    b = np.where(small, 1.0, a)
    return np.eye(3) + np.where(small, 1.0, np.sin(b) / b) * k + np.where(small, 0.5, (1 - np.cos(b)) / b ** 2) * (k @ k)


R_IL = rotation([0.03, -0.05, 0.08]) @ rotation([np.pi, 0, 0])
T_IL = np.array([0.05, -0.03, 0.12])


def pose(t):
    """The IMU in the room at the times t [s]: rotations and places."""
    t = np.asarray(t, float)
    p = np.stack([0.6 * np.sin(0.7 * t), 0.5 * np.sin(0.9 * t + 1), 1.5 + 0.25 * np.sin(1.3 * t + 2)], -1)
    return rotation(np.stack([0.5 * np.sin(1.5 * t), 0.45 * np.sin(1.3 * t + 0.5), 0.9 * np.sin(0.9 * t + 1)], -1)), p


BOXES = np.array([[[2, 1, 0], [3, 2.2, 1.5]], [[-3.5, -2.5, 0], [-2.2, -1.2, 2.2]], [[-0.5, 2.8, 0], [0.4, 3.5, 4]],
                  [[3.5, -3, 0.8], [4.5, -2, 2.5]]])


def cast(o, d):
    """Distance along the rays o + r d to the room's walls or a box."""
    with np.errstate(divide="ignore", invalid="ignore"):
        r = ((np.where(d > 0, [6, 4, 4], [-6, -4, 0]) - o) / d)
        r = np.where(np.abs(d) < 1e-12, np.inf, r).min(-1)
        for lo, hi in BOXES:
            a, b = (lo - o) / d, (hi - o) / d
            near, far = np.minimum(a, b).max(-1), np.maximum(a, b).min(-1)
            r = np.where((near > 0) & (near <= far), np.minimum(r, near), r)
    return r


def scan(start_s, rows, columns, rng):
    """One scan whose first column is measured at start_s: a dict of rows x columns arrays, all fields any layout needs.
    About one place in ten has no return."""
    shift = np.array([3, 1, -1, -3])[np.arange(rows) % 4]  # destaggered: the time of a place depends on the row too
    col = (np.arange(columns)[None] - shift[:, None]) % columns
    column_ns = (np.arange(columns, dtype=np.int64) * SWEEP_NS) // columns
    R, p = pose(start_s + column_ns * 1e-9)
    az = 2 * np.pi * np.arange(columns) / columns
    el = np.radians(np.linspace(22.5, -22.5, rows))[:, None]
    d = np.stack([np.cos(el) * np.cos(az), np.cos(el) * np.sin(az), np.sin(el) * np.ones(columns)], -1)
    r = cast(R[col] @ T_IL + p[col], np.einsum("...ij,...j->...i", R[col] @ R_IL, d)) + rng.normal(0, 0.01, col.shape)
    hit = rng.random(col.shape) > 0.1
    out = {k: ((r * d[..., i]).astype(np.float32)) for i, k in enumerate("xyz")}
    signal = rng.integers(1, 60000, col.shape)
    out.update(intensity=signal.astype(np.float32), signal=signal.astype(np.uint16), t=column_ns[col].astype(np.uint32),
               ring=np.repeat(np.arange(rows, dtype=np.uint16)[:, None], columns, 1), range=(r * 1000).astype(np.uint32),
               reflectivity=rng.integers(0, 256, col.shape), ambient=rng.integers(0, 65536, col.shape), near_ir=rng.integers(0, 65536, col.shape),
               flags=rng.integers(0, 2, col.shape), window=rng.integers(0, 2, col.shape), hit=hit)
    return out


def cloud_bytes(s, layout, no_return):
    """The scan as the bytes of a PointCloud2. no_return: "nan" (driver of today) or "zero" (older)."""
    fields = LAYOUTS[layout]
    pts = np.zeros(s["hit"].shape, np.dtype({"names": [f[0] for f in fields], "formats": [NUMPY[f[2]] for f in fields],
                                             "offsets": [f[1] for f in fields], "itemsize": 48}))
    for name, _, _ in fields:
        pts[name] = s[name]
    for k in "xyz":
        pts[k][~s["hit"]] = np.nan if no_return == "nan" else 0
    return pts.tobytes()


def write_bag(path, pkgs_store, seconds=1.0, rows=32, columns=512, layout="original", no_return="nan", storage="sqlite3", lidar_zero=0,
              imu_zero=0, seed=1, first_s=0.0, change=None, imu_change=None, image_change=None, imu_messages=True, g_units=False, lidar_topic="/ouster/points", metadata=None,
              clouds=True, extra=()):
    """Writes a bag of `seconds`: clouds at 10 Hz, an IMU at 200 Hz, 64 x 48 mono8 pictures at 10 Hz. *_zero: host time [ns] at which the
    sensor's clock was 0. change(k, scan, stamp) may alter scan k before it is written and returns its stamp; imu_change(i, stamp) and
    image_change(i, stamp) return the stamp of IMU message i and of picture i.
    clouds: False leaves them out. extra: more messages, (receive time, topic, type, bytes).
    Returns {"scans": [(stamp, receive time, arrays)], "imu": [(stamp, receive time, six values)], "images": [(stamp, receive time, picture)]}."""
    from rosbags.rosbag2 import StoragePlugin, Writer

    ts = pkgs_store
    t = ts.types
    rng = np.random.default_rng(seed)
    head = lambda ns, frame: t["std_msgs/msg/Header"](
        stamp=t["builtin_interfaces/msg/Time"](sec=int(ns // 10**9), nanosec=int(ns % 10**9)), frame_id=frame)
    vec, cov = t["geometry_msgs/msg/Vector3"], np.zeros(9)
    fields = [t["sensor_msgs/msg/PointField"](name=n, offset=o, datatype=d, count=1) for n, o, d in LAYOUTS[layout]]
    begin = T0 + round(first_s * 1e9)
    truth, queue = {"scans": [], "imu": [], "images": []}, []

    for k in range(round(seconds * 10)):
        start = begin + k * SWEEP_NS
        s = scan((start - T0) * 1e-9, rows, columns, rng)
        stamp = start - lidar_zero
        if change:
            stamp = change(k, s, stamp)
        receive = start + SWEEP_NS + 4_000_000  # sent when the sweep is over
        m = t["sensor_msgs/msg/PointCloud2"](
            header=head(stamp, "os_lidar"), height=rows, width=columns, fields=fields, is_bigendian=False, point_step=48,
            row_step=48 * columns, data=np.frombuffer(cloud_bytes(s, layout, no_return), np.uint8), is_dense=False)
        truth["scans"].append((stamp, receive, s))
        if clouds:
            queue.append((receive, "lidar", ts.serialize_cdr(m, "sensor_msgs/msg/PointCloud2")))
        picture = rng.integers(0, 256, (48, 64), dtype=np.uint8)
        shown = image_change(k, start) if image_change else start
        m = t["sensor_msgs/msg/Image"](header=head(shown, "basler"), height=48, width=64, encoding="mono8", is_bigendian=0, step=64,
                                       data=picture.reshape(-1))
        truth["images"].append((shown, start + 3_000_000, picture))
        queue.append((start + 3_000_000, "image", ts.serialize_cdr(m, "sensor_msgs/msg/Image")))

    host = begin + np.arange(round(seconds * 200)) * 5_000_000
    at, h = (host - T0) * 1e-9, 1e-4
    (R0, p0), (R, p), (R1, p1) = pose(at - h), pose(at), pose(at + h)
    dR = np.swapaxes(R0, 1, 2) @ R1
    w = np.stack([dR[:, 2, 1] - dR[:, 1, 2], dR[:, 0, 2] - dR[:, 2, 0], dR[:, 1, 0] - dR[:, 0, 1]], 1) / 2 / (2 * h)
    w += rng.normal(0, 1e-3, w.shape)
    f = np.einsum("nji,nj->ni", R, (p1 - 2 * p + p0) / h ** 2 + [0, 0, 9.81]) + rng.normal(0, 1e-2, (len(at), 3))
    f /= 9.80665 if g_units else 1
    for i, now in enumerate(host.tolist() if imu_messages else []):
        stamp = imu_change(i, now - imu_zero) if imu_change else now - imu_zero
        m = t["sensor_msgs/msg/Imu"](
            header=head(stamp, "imu_link"), orientation=t["geometry_msgs/msg/Quaternion"](x=0.0, y=0.0, z=0.0, w=1.0),
            orientation_covariance=cov, angular_velocity=vec(*map(float, w[i])), angular_velocity_covariance=cov,
            linear_acceleration=vec(*map(float, f[i])), linear_acceleration_covariance=cov)
        truth["imu"].append((stamp, now + 1_000_000, np.concatenate([w[i], f[i]])))
        queue.append((now + 1_000_000, "imu", ts.serialize_cdr(m, "sensor_msgs/msg/Imu")))
    if metadata is not None:  # the driver sends it once, at its start
        queue.append((begin + 1, "metadata", ts.serialize_cdr(t["std_msgs/msg/String"](data=metadata), "std_msgs/msg/String")))

    with Writer(path, version=8, storage_plugin=StoragePlugin.MCAP if storage == "mcap" else StoragePlugin.SQLITE3) as out:
        topics = {"lidar": (lidar_topic, "sensor_msgs/msg/PointCloud2"), "imu": ("/openrtk330/imu/data_raw", "sensor_msgs/msg/Imu"),
                  "image": ("/basler/image_raw", "sensor_msgs/msg/Image")}
        if metadata is not None:
            topics["metadata"] = ("/ouster/metadata", "std_msgs/msg/String")
        for receive, topic, kind, raw in extra:
            topics[topic] = (topic, kind)
            queue.append((receive, topic, raw))
        conn = {k: out.add_connection(name, kind, typestore=ts) for k, (name, kind) in topics.items()}
        for receive, k, raw in sorted(queue, key=lambda q: q[0]):
            out.write(conn[k], receive, raw)
    return truth


def bag_files(path):
    return sorted(os.path.join(path, f) for f in os.listdir(path) if f != "metadata.yaml")


def join_split(first, second, out):
    """Two bags with the same topics, the second beginning after the last message of the first, as one bag of two files, the way
    rosbag2 splits a recording."""
    from ruamel.yaml import YAML

    yaml = YAML(typ="safe")
    os.makedirs(out)
    infos = []
    for i, b in enumerate((first, second)):
        with open(os.path.join(b, "metadata.yaml")) as f:
            infos.append(yaml.load(f)["rosbag2_bagfile_information"])
        (src,) = bag_files(b)
        name = os.path.basename(out) + f"_{i}" + os.path.splitext(src)[1]
        shutil.copyfile(src, os.path.join(out, name))
        infos[i]["files"] = [dict(infos[i]["files"][0], path=name)]
        infos[i]["relative_file_paths"] = [name]
    a, b = infos
    a["files"] += b["files"]
    a["relative_file_paths"] += b["relative_file_paths"]
    a["message_count"] += b["message_count"]
    a["duration"]["nanoseconds"] = (b["starting_time"]["nanoseconds_since_epoch"] + b["duration"]["nanoseconds"]
                                    - a["starting_time"]["nanoseconds_since_epoch"])
    for x, y in zip(a["topics_with_message_count"], b["topics_with_message_count"]):
        x["message_count"] += y["message_count"]
    with open(os.path.join(out, "metadata.yaml"), "w") as f:
        yaml.dump({"rosbag2_bagfile_information": a}, f)
