"""ROS 1 bag -> LiDAR/IMU sequence (scripts/convert/rosbag1_lidar_imu.py) on synthetic bags: where the time of each
point comes from. A known time field is used as it is, also when an option is given; a column number needs the
option; with neither the conversion stops, names the fields and the options, and writes nothing; 0 for every point
only when asked for. The converted sequence is then imported by the CLI (synthetic evidence).

usage: test_convert_rosbag1.py <path to mscal>   (needs MSCAL_ROSBAGS_PKGS or an importable `rosbags`)
"""

import json
import os
import subprocess
import sys

from mscal_e2e import SKIP, Cli, check

try:
    import numpy as np
except ImportError:
    print("python3 numpy not available; skipping")
    sys.exit(SKIP)
pkgs = os.environ.get("MSCAL_ROSBAGS_PKGS", "")
if pkgs:
    sys.path.append(pkgs)
try:
    from rosbags.rosbag1 import Writer
    from rosbags.typesys import Stores, get_typestore
except ImportError:
    print("rosbags not available (set MSCAL_ROSBAGS_PKGS); skipping")
    sys.exit(SKIP)

CONVERT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "scripts", "convert", "rosbag1_lidar_imu.py")
T0 = 1_700_000_000_000_000_000
N, SCANS, COLUMNS, SWEEP = 64, 5, 2048, 0.1
XYZ = [("x", 7, "<f4"), ("y", 7, "<f4"), ("z", 7, "<f4"), ("intensity", 7, "<f4")]
POINT_COLUMN = (np.arange(N) * 27).astype(np.uint16)  # 0..1701
OPTION = ["--point-column", "colIdx", "--columns-per-turn", str(COLUMNS), "--sweep-s", str(SWEEP)]


def write_bag(path, extra):
    """`extra`: (name, PointField datatype, numpy type, values) of one more field, or None."""
    ts = get_typestore(Stores.ROS1_NOETIC)
    t = ts.types
    header = lambda ns, frame: t["std_msgs/msg/Header"](
        seq=0, stamp=t["builtin_interfaces/msg/Time"](sec=ns // 10**9, nanosec=ns % 10**9), frame_id=frame)
    vec = t["geometry_msgs/msg/Vector3"]
    # A gap before the extra field, as drivers leave one: offsets must be read, not assumed.
    fields = XYZ + ([extra[:3]] if extra else [])
    dtype = np.dtype({"names": [f[0] for f in fields], "formats": [f[2] for f in fields],
                      "offsets": [0, 4, 8, 16, 22][:len(fields)], "itemsize": 32})
    pts = np.zeros(N, dtype)
    angle = np.arange(N) * 0.1
    pts["x"], pts["y"], pts["z"], pts["intensity"] = 5 * np.cos(angle), 5 * np.sin(angle), 0.5, np.arange(N)
    pts["x"][3], pts["x"][7:8], pts["y"][7:8], pts["z"][7:8] = np.nan, 0.1, 0.0, 0.0  # dropped: not finite, too near
    if extra:
        pts[extra[0]] = extra[3]
    point_fields = [t["sensor_msgs/msg/PointField"](name=f[0], offset=dtype.fields[f[0]][1], datatype=f[1], count=1)
                    for f in fields]
    with Writer(path) as w:
        lidar = w.add_connection("/points", "sensor_msgs/msg/PointCloud2", typestore=ts)
        imu = w.add_connection("/imu", "sensor_msgs/msg/Imu", typestore=ts)
        for i in range(SCANS * 10):
            ns = T0 + i * 10_000_000
            m = t["sensor_msgs/msg/Imu"](
                header=header(ns, "imu"), orientation=t["geometry_msgs/msg/Quaternion"](x=0.0, y=0.0, z=0.0, w=1.0),
                orientation_covariance=np.zeros(9), angular_velocity=vec(x=0.1, y=0.2, z=0.3),
                angular_velocity_covariance=np.zeros(9), linear_acceleration=vec(x=0.0, y=0.0, z=9.81),
                linear_acceleration_covariance=np.zeros(9))
            w.write(imu, ns, ts.serialize_ros1(m, "sensor_msgs/msg/Imu"))
            if i % 10 == 0:
                m = t["sensor_msgs/msg/PointCloud2"](
                    header=header(ns, "lidar"), height=1, width=N, fields=point_fields, is_bigendian=False,
                    point_step=32, row_step=32 * N, data=np.frombuffer(pts.tobytes(), np.uint8), is_dense=False)
                w.write(lidar, ns, ts.serialize_ros1(m, "sensor_msgs/msg/PointCloud2"))


def main():
    cli = Cli(sys.argv[1], "convert_rosbag1")
    root = cli.root

    def convert(bag, name, *options):
        out = os.path.join(root, name)
        r = subprocess.run([sys.executable, "-I", CONVERT, *(["--pkgs", pkgs] if pkgs else []), "--bag", bag, "--out", out,
                            "--lidar", "/points=lidar0", "--imu", "/imu=imu0", *options], capture_output=True, text=True)
        return out, r

    def converted(bag, name, *options):
        out, r = convert(bag, name, *options)
        check(r.returncode == 0, f"{name}: converts ({r.stderr.strip()[-300:]})")
        scans = [np.fromfile(os.path.join(out, "mav0", "lidar0", "data", f"{T0 + i * 100_000_000}.xyzit"), "<f4").reshape(-1, 5)
                 for i in range(SCANS)]
        check(all(len(s) == N - 2 for s in scans), f"{name}: every scan, without the point that is not finite and the near one")
        check(np.array_equal(scans[0][:, 3], np.delete(np.arange(N), [3, 7])), f"{name}: the points keep their order")
        with open(os.path.join(out, "sequence.json")) as f:
            return out, scans, json.load(f)["streams"]["lidar0"]["point_time"]

    def refused(bag, name, words, *options):
        out, r = convert(bag, name, *options)
        check(r.returncode != 0, f"{name}: refused")
        check(all(w in r.stderr for w in words), f"{name}: the message has {words}: {r.stderr.strip()[-600:]}")
        check(not os.path.exists(out), f"{name}: nothing is written")

    keep = np.delete(np.arange(N), [3, 7])
    bags = {k: os.path.join(root, f"{k}.bag") for k in ("t", "time", "column", "plain")}
    ns = (np.arange(N) * 1_000_003).astype(np.uint32)
    s = np.linspace(-0.0995, 0.0013, N).astype(np.float32)
    write_bag(bags["t"], ("t", 6, "<u4", ns))
    write_bag(bags["time"], ("time", 7, "<f4", s))
    write_bag(bags["column"], ("colIdx", 4, "<u2", POINT_COLUMN))
    write_bag(bags["plain"], None)

    # 1. Known time fields, with and without the options.
    want = {"t": (ns * 1e-9).astype(np.float32)[keep], "time": s[keep]}
    text = {"t": "field t (uint32 ns from header stamp)", "time": "field time (float32 s from header stamp)"}
    for k in want:
        for name, options in ((k, []), (k + "_option", OPTION), (k + "_zero", ["--point-time-zero"])):
            _, scans, source = converted(bags[k], "known_" + name, *options)
            check(all(np.array_equal(x[:, 4], want[k]) for x in scans), f"known_{name}: the field's times")
            check(source == text[k], f"known_{name}: point_time says {source}")

    # 2. The column number.
    out, scans, source = converted(bags["column"], "column", *OPTION)
    check(np.allclose(scans[0][:, 4], POINT_COLUMN[keep] / COLUMNS * SWEEP, rtol=0, atol=1e-8), "column: time = column / turn * sweep")
    check(all(w in source for w in ("colIdx", "2048", "0.1 s")), f"column: point_time says {source}")
    cli("init", cli.ws)
    cli("sensor", "add", "ouster", "--role", "lidar")
    cli("sensor", "add", "imu0", "--role", "imu")
    cli("dataset", "import", out, "--bind", "lidar0=ouster", "--bind", "imu0=imu0")

    # 3. Neither: stops before writing, and says what is there and what to give.
    refused(bags["column"], "no_option", ["colIdx", "intensity", "--point-column", "--columns-per-turn", "--sweep-s", "--point-time-zero"])
    refused(bags["plain"], "no_field", ["x, y, z, intensity", "--point-time-zero"])
    refused(bags["column"], "wrong_name", ["columnIndex", "colIdx"], "--point-column", "columnIndex", *OPTION[2:])
    refused(bags["column"], "not_whole", ["intensity"], "--point-column", "intensity", *OPTION[2:])
    refused(bags["column"], "too_few_columns", ["1701", "1024"], *OPTION[:3], "1024", *OPTION[4:])
    refused(bags["column"], "half_an_option", ["go together"], "--point-column", "colIdx")
    refused(bags["column"], "both", ["exclude"], *OPTION, "--point-time-zero")

    # 4. Zero, asked for.
    _, scans, source = converted(bags["plain"], "zero", "--point-time-zero")
    check(all((x[:, 4] == 0).all() for x in scans), "zero: 0 for every point")
    check("0 for every point" in source, f"zero: point_time says {source}")
    cli.cleanup()
    print("ok")


if __name__ == "__main__":
    main()
