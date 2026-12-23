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

Time of each point: the field `t` (uint32 ns) or `time` (float32 s) of the cloud. A cloud with neither needs an
option, or the conversion stops before anything is written: --point-column FIELD --columns-per-turn N --sweep-s S
(a spinning LiDAR that numbers its columns: time = column / N * S, so the header stamp is taken as the time of
column 0), or --point-time-zero (0 for every point, i.e. the motion during a sweep is not known to mscal).
The options are not used for a cloud that has a time field.

usage: python3 -I scripts/convert/rosbag1_lidar_imu.py --pkgs <dir with rosbags> --bag <bag> --out <dir>
         --lidar /os_cloud_node/points=lidar0 --imu /alphasense/imu=imu0 [--imu /os_cloud_node/imu=imu1]
         [--start 10] [--duration 60] [--min-range 0.3]
         [--point-column colIdx --columns-per-turn 2048 --sweep-s 0.1 | --point-time-zero]
"""
import argparse
import hashlib
import json
import os
import sys
import time

CONVERTER = "rosbag1_lidar_imu 1.1"

ap = argparse.ArgumentParser()
ap.add_argument("--pkgs", help="directory with the rosbags package (prepended to sys.path)")
ap.add_argument("--bag", required=True)
ap.add_argument("--out", required=True)
ap.add_argument("--lidar", action="append", default=[], help="topic=stream (sensor_msgs/PointCloud2)")
ap.add_argument("--imu", action="append", default=[], help="topic=stream (sensor_msgs/Imu)")
ap.add_argument("--start", type=float, default=0.0, help="seconds after the first message")
ap.add_argument("--duration", type=float, default=0.0, help="seconds (0 = to the end)")
ap.add_argument("--min-range", type=float, default=0.3)
ap.add_argument("--point-column", metavar="FIELD", help="cloud without a time field: the field with the column number")
ap.add_argument("--columns-per-turn", type=int, help="columns in one full turn (with --point-column)")
ap.add_argument("--sweep-s", type=float, help="seconds for one full turn (with --point-column)")
ap.add_argument("--point-time-zero", action="store_true", help="cloud without a time field: write 0 for every point")
args = ap.parse_args()
column_opts = [args.point_column is not None, args.columns_per_turn is not None, args.sweep_s is not None]
if any(column_opts) and not all(column_opts):
    ap.error("--point-column, --columns-per-turn and --sweep-s go together")
if any(column_opts) and args.point_time_zero:
    ap.error("--point-column and --point-time-zero exclude each other")
if all(column_opts) and not (args.columns_per_turn > 0 and 0 < args.sweep_s < float("inf")):
    ap.error("--columns-per-turn and --sweep-s must be above 0")
if args.pkgs:
    sys.path.insert(0, args.pkgs)

import numpy as np  # noqa: E402
from rosbags.rosbag1 import Reader  # noqa: E402
from rosbags.typesys import Stores, get_typestore  # noqa: E402

FLOAT32, UINT32 = 7, 6
INTEGERS = {1: np.int8, 2: np.uint8, 3: np.int16, 4: np.uint16, 5: np.int32, 6: np.uint32}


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


def column(m, name, np_t):
    buf = np.frombuffer(m.data, np.uint8).reshape(-1, m.point_step)
    offset = next(f.offset for f in m.fields if f.name == name)
    return buf[:, offset:offset + np.dtype(np_t).itemsize].copy().view(np_t).ravel()


def point_times(m, topic):
    """Seconds from the header stamp for every point, and where they come from; stops when that is not known."""
    types = {f.name: f.datatype for f in m.fields}
    if types.get("t") == UINT32:  # Ouster: ns from the header stamp
        return column(m, "t", np.uint32).astype(np.float64) * 1e-9, "field t (uint32 ns from header stamp)"
    if types.get("time") == FLOAT32:  # Velodyne driver convention: s from the stamp
        return column(m, "time", np.float32).astype(np.float64), "field time (float32 s from header stamp)"
    fields = ", ".join(types)
    if args.point_time_zero:
        return np.zeros(m.width * m.height), "none (0 for every point, --point-time-zero)"
    if args.point_column is None:
        sys.exit(f"{topic}: no known time field (t as uint32 ns, or time as float32 s) in the cloud; its fields: {fields}. "
                 "If one of them numbers the columns of a turn, give --point-column FIELD --columns-per-turn N --sweep-s S; "
                 "to write 0 for every point, give --point-time-zero.")
    if types.get(args.point_column) not in INTEGERS:
        sys.exit(f"{topic}: --point-column {args.point_column} is not a whole-number field of the cloud; "
                 f"its fields: {fields}")
    c = column(m, args.point_column, INTEGERS[types[args.point_column]]).astype(np.float64)
    if len(c) and not (c.min() >= 0 and c.max() < args.columns_per_turn):
        sys.exit(f"{topic}: {args.point_column} goes from {c.min():.0f} to {c.max():.0f}, "
                 f"outside 0..{args.columns_per_turn - 1} (--columns-per-turn {args.columns_per_turn})")
    return (c / args.columns_per_turn * args.sweep_s,
            f"field {args.point_column} / {args.columns_per_turn} columns per turn * {args.sweep_s:g} s from header stamp")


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
    for c in conns:  # the first cloud of each LiDAR, before anything is written
        if c.topic in lidars:
            for _, _, raw in r.messages(connections=[c], start=t0, stop=t1):
                point_times(ts.deserialize_ros1(raw, c.msgtype), c.topic)
                break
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
            xyz = np.stack([column(m, k, np.float32) for k in "xyz"], axis=1)
            has_intensity = any(f.name == "intensity" for f in m.fields)
            inten = column(m, "intensity", np.float32) if has_intensity else np.zeros(len(xyz), np.float32)
            tt, info[topic]["point_time"] = point_times(m, topic)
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
print(json.dumps({s: {k: v for k, v in i.items() if k in ("topic", "frame_id", "messages", "rate_hz", "point_time")}
                  for s, i in meta["streams"].items()}, indent=1))
