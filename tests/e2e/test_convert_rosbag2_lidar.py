"""LiDAR scans from a ROS 2 bag (scripts/convert/rosbag2_camera_imu.py --lidar) on synthetic bags (ros2_lidar_bag.py), and the
LiDAR + IMU step on what comes out. Synthetic evidence; no recording of the rig's LiDAR exists yet.

The rule, written before the converter: x, y, z and intensity come out bit by bit; ring, t [ns] and place are the same in the side file; the time
in .xyzit is float32(t * 1e-9); no return is missing and none is added. Compared with the arrays the bag was made from.

usage: test_convert_rosbag2_lidar.py <path to mscal>   (needs MSCAL_ROSBAGS_PKGS or an importable `rosbags`)
"""

import json
import os
import shutil
import subprocess
import sys

from mscal_e2e import SKIP, Cli, check, rosbags_or_skip

try:
    import cv2
    import numpy as np
except ImportError:
    print("python3 OpenCV not available; skipping")
    sys.exit(SKIP)
pkgs = os.environ.get("MSCAL_ROSBAGS_PKGS", "")
_, Stores, get_typestore = rosbags_or_skip()
from ros2_lidar_bag import LAYOUTS, NUMPY, R_IL, SWEEP_NS, T0, T_IL, UPTIME0, bag_files, join_split, write_bag  # noqa: E402

CONVERT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "scripts", "convert", "rosbag2_camera_imu.py")
STORE = get_typestore(Stores.ROS2_HUMBLE)
LIDAR, IMU, IMAGE = "/ouster/points", "/openrtk330/imu/data_raw", "/basler/image_raw"
ALL = ["--lidar", LIDAR + "=lidar0", "--imu", IMU + "=imu0", "--image", IMAGE + "=cam0"]


class Test:
    topics = ALL  # what is converted when a test does not say

    def __init__(self, cli):
        self.cli, self.root = cli, cli.root

    def path(self, name):
        return os.path.join(self.root, name)

    def bag(self, name, **options):
        return self.path(name), write_bag(self.path(name), STORE, **options)

    def convert(self, bag, name, *options, topics=None):
        out = self.path(name)
        topics = self.topics if topics is None else topics
        r = subprocess.run([sys.executable, "-I", CONVERT, *(["--pkgs", pkgs] if pkgs else []), *(["--bag", bag] if bag else []), "--out", out, *topics, *options],
                           capture_output=True, text=True)
        return out, r

    def converted(self, bag, name, *options, topics=None):
        out, r = self.convert(bag, name, *options, topics=topics)
        check(r.returncode == 0, f"{name}: converts ({r.stderr.strip()[-500:]})")
        with open(os.path.join(out, "sequence.json")) as f:
            return out, json.load(f)

    def refused(self, bag, name, words, *options, topics=None, written=False):
        out, r = self.convert(bag, name, *options, topics=topics)
        check(r.returncode != 0, f"{name}: refused")
        check("Traceback" not in r.stderr, f"{name}: {r.stderr[-800:]}")
        check(all(w in r.stderr for w in words), f"{name}: the message has {words}: {r.stderr.strip()[-800:]}")
        check(written or not os.path.exists(out), f"{name}: nothing is written")
        check(not os.path.exists(os.path.join(out, "sequence.json")), f"{name}: no sequence.json")


def same_scans(out, scans, layout, constant=0, intensity="intensity", faulty=(), time_zero=False):
    """The rule. `scans`: what the bag was made from, each with the number of its message."""
    d = os.path.join(out, "mav0", "lidar0")
    with open(os.path.join(d, "data.csv")) as f:
        listed = [line.strip().split(",") for line in f if not line.startswith("#")]
    good = [(n, s) for n, s in scans if n not in faulty]
    check([(int(t), n) for t, n in listed] == [(s[0] + constant, f"{s[0] + constant}.xyzit") for _, s in good], f"{out}: data.csv lists {listed}")
    check(len(os.listdir(os.path.join(d, "data"))) == len(good), f"{out}: files in data/")
    names = [f[0] for f in LAYOUTS[layout]]
    types = {n: np.dtype(NUMPY[k]) for n, _, k in LAYOUTS[layout]}
    for number, (stamp, _, s) in scans:
        hit = s["hit"].reshape(-1)
        side = np.load(os.path.join(d, "points", f"faulty_{number:06d}.npy" if number in faulty else f"{stamp + constant}.npy"))
        check(np.array_equal(side["place"], np.flatnonzero(hit)), f"scan {number}: the places with a return")
        for k in names:
            if k in "xyz":
                check(k not in side.dtype.names, "x, y, z are not there twice")
                continue
            check(side.dtype[k] == types[k], f"{k}: type {side.dtype[k]}")
            check(np.array_equal(side[k], s[k].reshape(-1)[hit].astype(types[k])), f"scan {number}: {k}")
        if number in faulty:
            continue
        rec = np.fromfile(os.path.join(d, "data", f"{stamp + constant}.xyzit"), "<u4").reshape(-1, 5)
        light = np.zeros(hit.shape) if intensity == "none" else s[intensity]
        for i, v in enumerate([s["x"], s["y"], s["z"], light]):
            check(np.array_equal(rec[:, i], v.reshape(-1)[hit].astype("<f4").view("<u4")), f"scan {number}: column {i} bit by bit")
        t = s["t"].reshape(-1)[hit] * 1e-9 * (0 if time_zero else 1)
        check(np.array_equal(rec[:, 4], t.astype("<f4").view("<u4")), f"scan {number}: time")
    return len(good)


def same_others(out, truth, constant_imu=0, constant_cam=0):
    with open(os.path.join(out, "mav0", "imu0", "data.csv")) as f:
        rows = [line.split(",") for line in f if not line.startswith("#")]
    check([int(r[0]) for r in rows] == [s + constant_imu for s, _, _ in truth["imu"]], "IMU times")
    check(np.allclose([[float(v) for v in r[1:]] for r in rows], [v for _, _, v in truth["imu"]], rtol=1e-8, atol=0), "IMU values")
    for s, _, picture in truth["images"]:
        got = cv2.imread(os.path.join(out, "mav0", "cam0", "data", f"{s + constant_cam}.png"), cv2.IMREAD_UNCHANGED)
        check(got is not None and np.array_equal(got, picture), f"picture {s}")


def stamps(out, stream):
    with open(os.path.join(out, "mav0", stream, "stamps.csv")) as f:
        return [tuple(int(v) if v.strip() else None for v in line.split(",")) for line in f if not line.startswith("#")]


def numbered(truth, first=0):
    return list(enumerate(truth["scans"], first))


def whole_bags(t):
    """One clock, no option: all three sensors, as today."""
    bag, truth = t.bag("host")
    out, seq = t.converted(bag, "host_out")
    same_scans(out, numbered(truth), "original")
    same_others(out, truth)
    lidar = seq["streams"]["lidar0"]
    check(seq["schema"] == "mscal.sequence/2" and seq["clock"]["mode"] == "header stamps" and seq["damaged"] is None, seq)
    check(seq["warnings"] == [] and lidar["faulty_scans"] == [] and lidar["incomplete_scans"] == [], seq["warnings"])
    check((lidar["rows"], lidar["columns"], lidar["received"], lidar["messages"]) == (32, 512, 10, 10), lidar)
    returns = sum(int(s["hit"].sum()) for _, _, s in truth["scans"])
    check(lidar["points"] == returns and lidar["places_without_return"] == 10 * 32 * 512 - returns, lidar)
    for stream, key in (("lidar0", "scans"), ("imu0", "imu"), ("cam0", "images")):
        check(stamps(out, stream) == [(s, r, s) for s, r, *_ in truth[key]], f"{stream}: stamps.csv")
    _, r = t.convert(bag, "host_out")
    check(r.returncode != 0 and "exists" in r.stderr, f"an --out that is there: {r.stderr}")

    # Older cloud: no return is 0, 0, 0; ring in one byte. mcap. A bag of two files, of either kind.
    bag, truth = t.bag("old", layout="ring_u8", no_return="zero", storage="mcap")
    same_scans(t.converted(bag, "old_out")[0], numbered(truth), "ring_u8")
    for storage in ("sqlite3", "mcap"):
        a, first = t.bag("first_" + storage, seconds=0.5, storage=storage)
        b, second = t.bag("second_" + storage, seconds=0.5, storage=storage, first_s=0.8, seed=2)
        join_split(a, b, t.path("split_" + storage))
        both = {k: first[k] + second[k] for k in first}
        out, _ = t.converted(t.path("split_" + storage), "split_out_" + storage)
        check(same_scans(out, numbered(both), "original") == 10, "both files of the split bag")
        same_others(out, both)
    print("every point, ring and time of the synthetic bags unchanged (original, one-byte ring; sqlite3, mcap, split): OK")


def clocks(t):
    """The LiDAR counts from power-on, the others know the date."""
    text = json.dumps({"sensor_info": {"prod_line": "OS-1-32"}})
    bag, truth = t.bag("uptime", seconds=2.0, lidar_zero=UPTIME0, layout="native", metadata=text)
    signal = ["--intensity-field", "signal"]
    t.refused(bag, "uptime_no", ["1743.0 s", "2023-11-14 22:13:20 UTC", "--common-clock", "--keep-clocks", "--clock-limit-ms 100", "Nothing was written"], *signal)
    out, seq = t.converted(bag, "uptime_common", "--common-clock", *signal)
    # The last of 512 columns is 511/512 of a sweep after the stamp, and the scan came 4 ms after the sweep.
    remains = SWEEP_NS + 4_000_000 - 511 * SWEEP_NS // 512
    clock = seq["clock"]["streams"]
    check({k: v["constant_ns"] for k, v in clock.items()} == {"lidar0": UPTIME0 + remains, "imu0": 1_000_000, "cam0": 3_000_000}, clock)
    check(abs(clock["lidar0"]["drift_ppm"]) < 0.1 and seq["clock"]["mode"] == "common clock", clock)
    same_scans(out, numbered(truth), "native", UPTIME0 + remains, "signal")
    same_others(out, truth, 1_000_000, 3_000_000)
    check(stamps(out, "lidar0") == [(s, r, s + UPTIME0 + remains) for s, r, _ in truth["scans"]], "stamps.csv has the recorded stamps")
    check(any("--common-clock" in w for w in seq["warnings"]) and any("field signal" in w for w in seq["warnings"]), seq["warnings"])
    with open(os.path.join(out, "mav0", "lidar0", "driver_metadata.json")) as f:
        check(f.read() == text, "the driver's metadata as sent")
    out, seq = t.converted(bag, "uptime_keep", "--keep-clocks", *signal)
    same_scans(out, numbered(truth), "native", 0, "signal")
    check(any("--keep-clocks" in w for w in seq["warnings"]), seq["warnings"])

    # The IMU's stamps stand still, from the start or from the middle on.
    bag, truth = t.bag("still", imu_change=lambda i, s: T0)
    t.refused(bag, "still_no", ["stand still", "--use-receive-time " + IMU])
    out, seq = t.converted(bag, "still_receive", "--use-receive-time", IMU)
    check(stamps(out, "imu0") == [(T0, r, r) for _, r, _ in truth["imu"]], "IMU by receive time")
    check(any("imu0: timed by when the messages came" in w for w in seq["warnings"]) and seq["choices"]["use_receive_time"] == [IMU], seq["warnings"])
    same_scans(out, numbered(truth), "original")
    bag, _ = t.bag("still_later", imu_change=lambda i, s: min(s, T0 + 100 * 5_000_000))
    t.refused(bag, "still_later_no", ["repeats", "--use-receive-time " + IMU, "not complete"], written=True)
    # The LiDAR by receive time: the time of the first column, not of the message.
    out, seq = t.converted(bag, "lidar_receive", "--use-receive-time", LIDAR, topics=ALL[:2])
    check([x[2] for x in stamps(out, "lidar0")] == [T0 + k * SWEEP_NS + remains for k in range(10)], stamps(out, "lidar0"))
    # A picture whose stamp repeats, sorted out as asked: one file, and stamps.csv has the repeat without a time.
    bag, truth = t.bag("repeat", image_change=lambda i, s: s - (SWEEP_NS if i == 4 else 0))
    out, _ = t.converted(bag, "repeat_out", "--common-clock", "--allow-nonmonotonic")
    check([x[2] is None for x in stamps(out, "cam0")] == [i == 4 for i in range(10)], stamps(out, "cam0"))
    check(len(os.listdir(os.path.join(out, "mav0", "cam0", "data"))) == 9, "one file for each picture that is listed")
    kept = cv2.imread(os.path.join(out, "mav0", "cam0", "data", f"{T0 + 3 * SWEEP_NS + 3_000_000}.png"), cv2.IMREAD_UNCHANGED)
    check(np.array_equal(kept, truth["images"][3][2]), "the first of the two pictures is the one that is there")
    # A clock that jumps ahead in the middle, and one that runs 200 ppm fast.
    bag, _ = t.bag("jump", seconds=2.0, imu_change=lambda i, s: s + (2_000_000_000 if i >= 250 else 0))
    _, seq = t.converted(bag, "jump_out")
    off = seq["clock"]["streams"]["imu0"]["off_by_more_than_limit"]
    check((off["messages"], off["largest_ms"]) in ((250, 2000.0), (150, 2000.0)) and any("the clock jumped" in w for w in seq["warnings"]), (off, seq["warnings"]))
    bag, _ = t.bag("fast", seconds=60.0, rows=4, columns=16, change=lambda k, s, stamp: stamp + k * 20_000)
    _, seq = t.converted(bag, "fast_out", "--common-clock")
    drift = seq["clock"]["streams"]["lidar0"]["drift_ppm"]
    check(abs(drift - 200) < 1 and any("lidar0 vs imu0: relative drift" in w for w in seq["warnings"]), (drift, seq["warnings"]))
    # Accelerations in g: said before anything is written.
    bag, _ = t.bag("in_g", g_units=True)
    t.refused(bag, "in_g_no", ["g units", "--accel-scale"])
    # Without a LiDAR nothing is new: the form before the schema, and its words for a stream without stamps.
    bag, truth = t.bag("zero", imu_change=lambda i, s: 0)
    out, seq = t.converted(bag, "zero_out", "--receive-time", topics=ALL[2:])
    check("schema" not in seq and "clock" not in seq and seq["streams"]["imu0"]["time"] == "bag receive time (header stamps zero)", seq)
    check(sorted(os.listdir(os.path.join(out, "mav0", "imu0"))) == ["data.csv", "sensor.yaml"], "no new file without a LiDAR")
    print("clocks: refused before writing, one constant per stream, kept apart, receive time: OK")


def fields(t):
    """What the cloud does not have is said, and not made up."""
    for layout, words, first, options, more in (
            ("xyzir", ["no time for each point", "ring (uint16)", "--point-time-zero"], [], ["--point-time-zero"], {}),
            ("xyzi", ["no ring for each point", "intensity (float32)", "--no-ring"], ["--point-time-zero"], ["--point-time-zero", "--no-ring"], {}),
            ("native", ["no field 'intensity'", "signal (uint16)", "--intensity-field"], [], ["--intensity-field", "none"], {"intensity": "none"})):
        bag, truth = t.bag(layout, layout=layout, seconds=0.5)
        t.refused(bag, layout + "_no", words, *first)
        out, seq = t.converted(bag, layout + "_out", *options)
        same_scans(out, numbered(truth), layout, time_zero=layout != "native", **more)
        with open(os.path.join(out, "mav0", "lidar0", "sensor.yaml")) as f:
            yaml = f.read()
        for o in options:
            if o.startswith("--"):
                check(o in yaml and any(o in w for w in seq["warnings"]), f"{layout}: {o} is told by the dataset: {yaml} {seq['warnings']}")

    def dark(k, s, stamp):
        s["intensity"][:] = 0
        return stamp

    bag, truth = t.bag("dark", change=dark, seconds=0.5)
    out, seq = t.converted(bag, "dark_out")
    check(any("0 for every point" in w and "--intensity-field reflectivity" in w for w in seq["warnings"]), seq["warnings"])
    out, _ = t.converted(bag, "reflectivity", "--intensity-field", "reflectivity")
    same_scans(out, numbered(truth), "original", intensity="reflectivity")
    print("no time, no ring, no intensity, intensity 0: said, and written only when asked: OK")


def faulty_scans(t):
    """As in a real Ouster recording (Koide 2023): a stamp that goes back, point times that wrapped round in uint32, columns that did not come."""
    def change(k, s, stamp):
        if k == 0:  # the recording began in the middle of the turn: the first half's packets are missing
            s["hit"][:, :256] = False
            s["t"][:, :256] = 0
        if k == 3:
            return stamp - 100_000_000
        if k == 5:
            s["t"][:, 100:140] = 2**32 - 99_700_000
        if k == 6:  # the same, but only where nothing was measured: no point has a false time
            s["t"][:, 100:140] = 2**32 - 99_700_000
            s["hit"][:, 100:140] = False
        if k == 7:  # times before the stamp, as the driver of today writes them: 0
            s["t"][:, 100:140] = 0
        if k == 8:
            s["hit"][:] = False
        return stamp

    bag, truth = t.bag("faulty", change=change)
    out, seq = t.converted(bag, "faulty_out")
    same_scans(out, numbered(truth), "original", faulty=(3, 5, 7, 8))
    lidar = seq["streams"]["lidar0"]
    check([(f["message"], f["stamp_ns"]) for f in lidar["faulty_scans"]] == [(k, truth["scans"][k][0]) for k in (3, 5, 7, 8)], lidar["faulty_scans"])
    for f, word in zip(lidar["faulty_scans"], ("repeats the stamp", "4195.3 ms", "have the time 0", "no return")):
        check(word in f["why"], f)
    check([i["message"] for i in lidar["incomplete_scans"]] == [0], lidar["incomplete_scans"])
    check(any("4 of 10 scans are faulty" in w for w in seq["warnings"]) and any("lack more than a tenth" in w for w in seq["warnings"]), seq["warnings"])
    check([x[2] is None for x in stamps(out, "lidar0")] == [k in (3, 5, 7, 8) for k in range(10)], "stamps.csv: which are not in data.csv")
    bag, _ = t.bag("reset_far", change=lambda k, s, stamp: stamp - (900_000_000 if k >= 5 else 0))
    t.refused(bag, "reset_no", ["the clock was set back", "--start", "not complete"], topics=ALL[:2], written=True)
    print("faulty scans: named, kept as recorded, not in data.csv: OK")


def bad_bags(t):
    bag, truth = t.bag("no_imu", imu_messages=False)
    t.refused(bag, "no_imu_no", [IMU, "has no messages"])
    t.refused(bag, "missing_topic", ["/nope", LIDAR], topics=["--lidar", "/nope=lidar0"])
    t.refused(bag, "wrong_type", ["sensor_msgs/msg/Image", "PointCloud2"], topics=["--lidar", IMAGE + "=lidar0"])
    t.refused(bag, "window", [LIDAR, "no messages in the selected range"], "--start", "100", topics=ALL[:2])

    def cut(source, name, share, metadata):
        out = t.path(name)
        shutil.copytree(source, out)
        (f,) = bag_files(out)
        os.truncate(f, int(os.path.getsize(f) * share))
        meta = os.path.join(out, "metadata.yaml")
        if metadata == "empty":
            os.truncate(meta, 0)
        elif metadata == "none":
            os.remove(meta)
        return out

    for storage in ("sqlite3", "mcap"):
        whole, truth = t.bag("whole_" + storage, storage=storage, seconds=3.0)
        for metadata, word in (("kept", "cut off" if storage == "sqlite3" else "cannot be opened"), ("empty", "metadata.yaml is empty"), ("none", "no metadata.yaml")):
            name = f"cut_{storage}_{metadata}"
            bag = cut(whole, name, 0.6, metadata)
            t.refused(bag, name + "_no", ["damaged", word, "--damaged"])
            out, seq = t.converted(bag, name + "_out", "--damaged")
            n = seq["streams"]["lidar0"]["received"]
            check(10 < n < 25, f"{name}: about 0.6 of 30 scans, read {n}")
            same_scans(out, numbered(truth)[:n], "original")
            damaged = seq["damaged"]
            check(word in " ".join(damaged["reasons"]) and len(damaged["read_up_to"]) == 1, damaged)
            check((damaged["missing_messages"] or {}).get(LIDAR) == (30 - n if metadata == "kept" else None), damaged)
            check(any("--damaged" in w for w in seq["warnings"]), seq["warnings"])
        # Whole, and read that way all the same.
        out, seq = t.converted(whole, f"asked_{storage}", "--damaged")
        same_scans(out, numbered(truth), "original")
        check(seq["damaged"]["reasons"] == [] and seq["damaged"]["missing_messages"][LIDAR] == 0, seq["damaged"])
    whole = t.path("whole_sqlite3")
    with open(bag_files(whole)[0] + "-wal", "wb") as f:
        f.write(b"x" * 100)
    t.refused(whole, "wal", ["-wal", "did not close", "--damaged"])
    print("bags that are empty, cut off, without metadata, not closed: refused, or read as far as they go and said so: OK")


def calibration(t):
    """The LiDAR's clock counts from power-on."""
    bag, _ = t.bag("drive", seconds=16.0, rows=16, lidar_zero=UPTIME0)
    out, _ = t.converted(bag, "drive_out", "--common-clock")
    # Both streams keep how long their messages were on their way: 1 ms for the IMU, 4 ms and a last column (100 / 512 ms) for the LiDAR.
    solved(t, out, 1e-3 - 4e-3 - 0.1 / 512)


def solved(t, out, expected):
    """The LiDAR + IMU step on a converted recording of 16 s, brought onto one clock; expected: the time offset [s]. That the step reads it and runs is
    what is claimed. The limits below are regression guards for the times (a wrong constant would show), not accuracies."""
    cli = t.cli
    cli("init", cli.ws)
    for name, role in (("ouster", "lidar"), ("openrtk330", "imu"), ("basler", "camera")):
        cli("sensor", "add", name, "--role", role)
    text = cli("dataset", "import", out, "--reader", "euroc_asl", "--bind", "lidar0=ouster", "--bind", "imu0=openrtk330", "--bind", "cam0=basler")
    check("lidar0 (lidar, 160 items)" in text and "imu0 (imu, 3200 items)" in text, text)
    text = cli("dataset", "timing", "latest")  # the new form of sequence.json; test_convert_rosbag2.py has the one before it
    check("finding: converter: the streams were brought onto one clock" in text and "lidar0" in text, text)
    cli("task", "create", "--kind", "lidar_imu", "--sensor", "ouster", "--sensor", "openrtk330", "--dataset", "latest")
    cli("run", "latest")
    run = cli.latest_run()
    check(run["status"] == "succeeded", run["message"])
    pose, shift = run["result"]["T_imu_lidar"], run["result"]["timeshift_lidar_imu_s"]
    turned = np.degrees(np.arccos(np.clip((np.trace(np.array(pose["rotation"]).T @ R_IL) - 1) / 2, -1, 1)))
    moved = np.linalg.norm(np.array(pose["translation"]) - T_IL)
    check(abs(shift - expected) < 1e-3 and turned < 0.5 and moved < 0.02, (shift, expected, turned, moved))

    print(f"LiDAR + IMU on the converted recording: runs; {turned:.3f} deg, {moved * 1e3:.1f} mm and {(shift - expected) * 1e3:.3f} ms from what was put in")


def main():
    cli = Cli(sys.argv[1], "rosbag2_lidar")
    try:
        t = Test(cli)
        for part in (whole_bags, clocks, fields, faulty_scans, bad_bags, calibration):
            part(t)
        print("e2e_convert_rosbag2_lidar: OK")
        return 0
    finally:
        cli.cleanup()


if __name__ == "__main__":
    sys.exit(main())
