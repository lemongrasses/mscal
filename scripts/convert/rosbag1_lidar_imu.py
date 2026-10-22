"""Offline conversion of a ROS 1 bag (e.g. Hilti SLAM Challenge 2021) into mscal's EuRoC-ASL-style
LiDAR/IMU layout. Development tool, not part of mscal; needs the `rosbags` package (pip), which
also reads bz2/lz4-compressed chunks.

    <out>/sequence.json                provenance: bag, sha256, topics, frame_ids, window, converter
    <out>/mav0/<imu>/data.csv          #timestamp [ns],w_RS_S_x [rad s^-1],...,a_RS_S_z [m s^-2]
    <out>/mav0/<imu>/sensor.yaml       sensor_type: imu, rate_hz, comment (frame_id)
    <out>/mav0/<lidar>/data.csv        #timestamp [ns],filename   (timestamp = header stamp)
    <out>/mav0/<lidar>/data/<ns>.xyzit float32 per point: x y z intensity t[s from the header stamp]
    <out>/mav0/<lidar>/sensor.yaml     sensor_type: lidar, comment (frame_id, per-point time field)

Points stay in the message frame (no transform); returns closer than --min-range are dropped.
Header stamps are used throughout (the bag's receive time is not).

usage: python3 -I scripts/convert/rosbag1_lidar_imu.py --pkgs <dir with rosbags> --bag <bag> --out <dir>
         --lidar /os_cloud_node/points=lidar0 --imu /alphasense/imu=imu0 [--imu /os_cloud_node/imu=imu1]
         [--start 10] [--duration 60] [--min-range 0.3]
"""
import argparse
import hashlib
import json
import os
import sys
import time

CONVERTER = "rosbag1_lidar_imu 1.0"

ap = argparse.ArgumentParser()
ap.add_argument("--pkgs", help="directory with the rosbags package (prepended to sys.path)")
ap.add_argument("--bag", required=True)
ap.add_argument("--out", required=True)
ap.add_argument("--lidar", action="append", default=[], help="topic=stream (sensor_msgs/PointCloud2)")
ap.add_argument("--imu", action="append", default=[], help="topic=stream (sensor_msgs/Imu)")
ap.add_argument("--start", type=float, default=0.0, help="seconds after the first message")
ap.add_argument("--duration", type=float, default=0.0, help="seconds (0 = to the end)")
ap.add_argument("--min-range", type=float, default=0.3)
args = ap.parse_args()
if args.pkgs:
    sys.path.insert(0, args.pkgs)

import numpy as np  # noqa: E402
from rosbags.rosbag1 import Reader  # noqa: E402
from rosbags.typesys import Stores, get_typestore  # noqa: E402

FLOAT32, FLOAT64, UINT32 = 7, 8, 6


def pairs(items):
    out = {}
    for it in items:
        topic, _, stream = it.partition("=")
        if not stream:
            sys.exit(f"expected topic=stream, got {it!r}")
        out[topic] = stream
    return out


def sha256(path):
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for block in iter(lambda: f.read(1 << 24), b""):
            h.update(block)
    return h.hexdigest()


def stamp_ns(header):
    return int(header.stamp.sec) * 1_000_000_000 + int(header.stamp.nanosec)


lidars, imus = pairs(args.lidar), pairs(args.imu)
mav0 = os.path.join(args.out, "mav0")
if os.path.exists(mav0):
    sys.exit(f"{mav0} exists; choose a new --out")
ts = get_typestore(Stores.ROS1_NOETIC)
meta = {"converter": CONVERTER, "bag": os.path.abspath(args.bag), "bag_bytes": os.path.getsize(args.bag),
        "window": {"start_s": args.start, "duration_s": args.duration}, "min_range_m": args.min_range,
        "streams": {}, "converted_at": time.strftime("%Y-%m-%dT%H:%M:%S%z")}
with Reader(args.bag) as r:
    conns = [c for c in r.connections if c.topic in lidars or c.topic in imus]
    missing = (set(lidars) | set(imus)) - {c.topic for c in conns}
    if missing:
        sys.exit(f"topics not in the bag: {sorted(missing)}")
    t0 = r.start_time + int(args.start * 1e9)
    t1 = t0 + int(args.duration * 1e9) if args.duration > 0 else r.end_time + 1
    files, counts, info = {}, {}, {}
    for topic, stream in {**lidars, **imus}.items():
        d = os.path.join(mav0, stream)
        os.makedirs(os.path.join(d, "data") if topic in lidars else d)
        f = open(os.path.join(d, "data.csv"), "w")
        f.write("#timestamp [ns],filename\n" if topic in lidars else
                "#timestamp [ns],w_RS_S_x [rad s^-1],w_RS_S_y [rad s^-1],w_RS_S_z [rad s^-1],"
                "a_RS_S_x [m s^-2],a_RS_S_y [m s^-2],a_RS_S_z [m s^-2]\n")
        files[topic], counts[topic], info[topic] = f, 0, {"stream": stream, "topic": topic}
    for conn, _, raw in r.messages(connections=conns, start=t0, stop=t1):
        m = ts.deserialize_ros1(raw, conn.msgtype)
        ns = stamp_ns(m.header)
        topic = conn.topic
        info[topic].setdefault("frame_id", m.header.frame_id)
        info[topic].setdefault("first_ns", ns)
        info[topic]["last_ns"] = ns
        if topic in imus:
            w, a = m.angular_velocity, m.linear_acceleration
            files[topic].write(f"{ns},{w.x!r},{w.y!r},{w.z!r},{a.x!r},{a.y!r},{a.z!r}\n")
        else:
            fo = {f.name: (f.offset, f.datatype) for f in m.fields}
            buf = np.frombuffer(m.data, np.uint8).reshape(-1, m.point_step)
            col = lambda name, dt, np_t: buf[:, fo[name][0]:fo[name][0] + np.dtype(np_t).itemsize].copy().view(np_t).ravel()
            xyz = np.stack([col(k, FLOAT32, np.float32) for k in "xyz"], axis=1)
            inten = col("intensity", FLOAT32, np.float32) if "intensity" in fo else np.zeros(len(xyz), np.float32)
            if "t" in fo and fo["t"][1] == UINT32:  # Ouster: ns from the header stamp
                tt = col("t", UINT32, np.uint32).astype(np.float64) * 1e-9
                info[topic]["point_time"] = "field t (uint32 ns from header stamp)"
            elif "time" in fo and fo["time"][1] == FLOAT32:  # Velodyne driver convention: s from the stamp
                tt = col("time", FLOAT32, np.float32).astype(np.float64)
                info[topic]["point_time"] = "field time (float32 s from header stamp)"
            else:
                tt = np.zeros(len(xyz))
                info[topic]["point_time"] = "none (0 for every point)"
            keep = np.isfinite(xyz).all(axis=1) & (np.linalg.norm(xyz, axis=1) >= args.min_range)
            rec = np.empty((int(keep.sum()), 5), np.float32)
            rec[:, :3], rec[:, 3], rec[:, 4] = xyz[keep], inten[keep], tt[keep]
            name = f"{ns}.xyzit"
            rec.tofile(os.path.join(mav0, lidars[topic], "data", name))
            files[topic].write(f"{ns},{name}\n")
        counts[topic] += 1
    for topic, f in files.items():
        f.close()
        i = info[topic]
        i["messages"] = counts[topic]
        if counts[topic] > 1:
            i["rate_hz"] = (counts[topic] - 1) / ((i["last_ns"] - i["first_ns"]) * 1e-9)
        kind = "lidar" if topic in lidars else "imu"
        with open(os.path.join(mav0, i["stream"], "sensor.yaml"), "w") as y:
            y.write(f"sensor_type: {kind}\ncomment: \"{topic} frame_id {i.get('frame_id', '?')}"
                    f"{'; point time: ' + i['point_time'] if kind == 'lidar' else ''}\"\n")
            if "rate_hz" in i:
                y.write(f"rate_hz: {i['rate_hz']:.3f}\n")
        meta["streams"][i["stream"]] = i
meta["bag_sha256"] = sha256(args.bag)
with open(os.path.join(args.out, "sequence.json"), "w") as f:
    json.dump(meta, f, indent=1)
print(json.dumps({s: {k: v for k, v in i.items() if k in ("topic", "frame_id", "messages", "rate_hz")}
                  for s, i in meta["streams"].items()}, indent=1))
