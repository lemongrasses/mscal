"""The LiDAR from an Ouster .osf (scripts/convert/rosbag2_camera_imu.py --lidar-osf): files that this test writes with Ouster's own library
(osf_file.py), beside synthetic bags (ros2_lidar_bag.py), and the LiDAR + IMU step on what comes out. Synthetic evidence; no .osf of the rig's
LiDAR exists yet.

The rule, written before the reader: the same scan through the .osf and through the cloud of the ROS 2 driver gives the same points in the same
frame, with the same times, rings and values, in the same order. Both are compared with points calculated by the sensor manual's formula.

usage: test_convert_osf.py <path to mscal>   (needs rosbags, see test_convert_rosbag2_lidar.py, and ouster-sdk: MSCAL_OUSTER_PKGS or an
importable `ouster`)
"""
import json
import os
import sys

from mscal_e2e import SKIP, Cli, check
import numpy as np
from test_convert_rosbag2_lidar import IMAGE, IMU, LIDAR, Test, pkgs, same_others, same_scans, solved, stamps
from ros2_lidar_bag import SWEEP_NS, T0, UPTIME0
from osf_file import COLUMNS, LAST_NS, WAY_NS, as_driver, scene, sensor, write_osf

ouster_pkgs = os.environ.get("MSCAL_OUSTER_PKGS", "")
OTHERS = ["--imu", IMU + "=imu0", "--image", IMAGE + "=cam0"]
SAME = "--osf-same-computer"


class OsfTest(Test):
    topics = ()

    def __init__(self, cli, core, osf):
        super().__init__(cli)
        self.core, self.lib = core, osf

    def convert(self, bag, name, *options, topics=None):
        return super().convert(bag, name, *options, *(["--ouster-pkgs", ouster_pkgs] if self.lib and ouster_pkgs else []), topics=topics)

    def osf(self, name, count=5, profile="RNG19_RFL8_SIG16_NIR16", frame="os_lidar", lost={}, about=None, every=1, **options):
        """An .osf of `count` scans. lost: {scan: its columns whose packets did not come}; about(info) may alter the sensor's description; every: only
        each n-th row measures. Returns the converter's option for it and what went in, as write_bag() of ros2_lidar_bag.py does."""
        info = sensor(self.core, profile)
        scans = scene(info, count, every=every)
        for k, columns in lost.items():
            scans[k]["valid"][columns] = False
            scans[k]["range"][:, columns] = 0
        if about:
            about(info)
        path = self.path(name + ".osf")
        truth = write_osf(self.core, self.lib, path, info, scans, **options)
        return ["--lidar-osf", path + "=lidar0"], [(*t, as_driver(info, s, frame)) for t, s in zip(truth, scans)]


def both_ways(t):
    """One scene, sent by the driver into a bag and written to an .osf beside it, in one dataset."""
    scans, truth = t.osf("both", 10)
    bag, sent = t.bag("both_bag", rows=64, columns=COLUMNS, change=lambda k, s, stamp: s.update(truth[k][2]) or stamp)
    out, seq = t.converted(bag, "both_out", *scans, "--lidar", LIDAR + "=cloud", SAME, topics=OTHERS)
    same_scans(out, list(enumerate(truth)), "osf")
    same_others(out, sent)
    a, b = (os.path.join(out, "mav0", stream, "data") for stream in ("cloud", "lidar0"))
    check(sorted(os.listdir(a)) == sorted(os.listdir(b)) and len(os.listdir(a)) == 10, "the same scans both ways")
    for name in os.listdir(a):
        with open(os.path.join(a, name), "rb") as f, open(os.path.join(b, name), "rb") as g:
            check(f.read() == g.read(), f"{name}: the same points, times and intensities, bit by bit")
        x, y = (np.load(os.path.join(d, "..", "points", name.replace("xyzit", "npy"))) for d in (a, b))
        check(all(np.array_equal(x[k], y[k]) for k in ("place", "t", "ring", "range", "reflectivity", "ambient", "intensity")), f"{name}: points/")
    streams = seq["streams"]
    check(streams["cloud"]["frame_id"] == streams["lidar0"]["frame_id"] == streams["lidar0"]["osf"]["points_in_frame"] == "os_lidar", "the frame has a name")
    check(seq["schema"] == "mscal.sequence/3" and "osf" not in streams["cloud"], seq["schema"])
    check(streams["lidar0"]["osf"]["sensor"] == "OS-1-64" and streams["lidar0"]["osf"]["timestamp_mode"] == "TIME_FROM_PTP_1588", streams["lidar0"]["osf"])
    check([w for w in seq["warnings"] if SAME not in w] == [] and len(seq["warnings"]) == 1, seq["warnings"])
    with open(os.path.join(out, "mav0", "lidar0", "osf_metadata.json")) as f:
        check("beam_intrinsics" in json.load(f), "the sensor's description is kept")

    # The other frame, and no bag.
    scans, truth = t.osf("sensor", frame="os_sensor")
    out, seq = t.converted(None, "sensor_out", *scans, "--osf-frame", "os_sensor")
    same_scans(out, list(enumerate(truth)), "osf")
    check(seq["streams"]["lidar0"]["frame_id"] == "os_sensor" and seq["bag"] is None and seq["warnings"] == [], seq)
    with open(os.path.join(out, "mav0", "lidar0", "sensor.yaml")) as f:
        check("os_sensor" in f.read(), "sensor.yaml names the frame")
    # A part of it.
    out, _ = t.converted(None, "part", *scans, "--osf-frame", "os_sensor", "--start", "0.15", "--duration", "0.2")
    same_scans(out, [(k, truth[k]) for k in (2, 3)], "osf")
    print("one scene through the driver's cloud and through the .osf: the same points bit by bit in os_lidar; os_sensor as calculated: OK")


def clocks(t):
    remains = SWEEP_NS + WAY_NS - LAST_NS  # from a scan's last column to its last packet at the computer
    bag, others = t.bag("bag")
    # The LiDAR counts from power-on.
    scans, truth = t.osf("uptime", 10, zero=UPTIME0)
    t.refused(bag, "not_said", ["does not say on which computer", SAME, "--keep-clocks", "1743.0 s", "Nothing was written"], *scans, topics=OTHERS)
    t.refused(bag, "not_said_common", ["does not say on which computer", SAME], *scans, "--common-clock", topics=OTHERS)
    t.refused(bag, "apart", ["the streams' clocks differ", "1743.0 s", "--common-clock"], *scans, SAME, topics=OTHERS)
    t.refused(bag, "uptime_kept", ["--keep-clocks", "No common time", "1744.0 s"], *scans, "--keep-clocks", topics=OTHERS)
    out, _ = t.converted(bag, "uptime_said", *scans, SAME, "--keep-clocks", topics=OTHERS)  # as with a LiDAR in the bag
    same_scans(out, list(enumerate(truth)), "osf")
    out, seq = t.converted(bag, "uptime_common", *scans, SAME, "--common-clock", topics=OTHERS)
    clock = seq["clock"]["streams"]
    check({k: v["constant_ns"] for k, v in clock.items()} == {"lidar0": UPTIME0 + remains, "imu0": 1_000_000, "cam0": 3_000_000}, clock)
    same_scans(out, list(enumerate(truth)), "osf", UPTIME0 + remains)
    same_others(out, others, 1_000_000, 3_000_000)
    check(stamps(out, "lidar0") == [(s, r, s + UPTIME0 + remains) for s, r, _ in truth], "stamps.csv has the recorded times")
    check(any(SAME in w and "the user's word" in w for w in seq["warnings"]) and seq["choices"]["osf_same_computer"], seq["warnings"])
    # The computer that wrote it was at another time, as the owner's older recordings are.
    scans, truth = t.osf("other_time", 5, came_zero=T0 - 100 * 10**9)
    t.refused(bag, "no_common", [SAME, "No common time", "100.1 s"], *scans, SAME, "--common-clock", topics=OTHERS)
    out, seq = t.converted(bag, "day_kept", *scans, "--keep-clocks", topics=OTHERS)  # the sensor knows the time of day itself
    same_scans(out, list(enumerate(truth)), "osf")
    check(any("--keep-clocks" in w for w in seq["warnings"]), seq["warnings"])
    # TAI: 37 s ahead.
    scans, _ = t.osf("tai", 5, zero=-37 * 10**9)
    t.refused(bag, "tai_no", ["37", "TAI"], *scans, SAME, topics=OTHERS)
    t.refused(bag, "tai_kept", ["No common time", "TAI"], *scans, "--keep-clocks", topics=OTHERS)
    # An older program did not write when the packets came.
    scans, truth = t.osf("no_arrival", 5, came_zero=None)
    t.refused(bag, "no_arrival_no", ["does not say when its scans reached the computer"], *scans, SAME, topics=OTHERS)
    out, seq = t.converted(None, "no_arrival_out", *scans)
    same_scans(out, list(enumerate(truth)), "osf")
    check("stamps" not in seq["streams"]["lidar0"] and seq["clock"]["streams"]["lidar0"]["receive_minus_stamp_ms"] is None, seq["streams"]["lidar0"])

    def still(k, f):
        f.timestamp[:] = T0 + np.arange(COLUMNS) * 1000

    scans, _ = t.osf("still", 6, change=still)
    t.refused(None, "still_no", ["time stands still"], *scans)
    print("clocks: whose computer it was is asked for, no common time is refused, one constant, kept apart: OK")


def fields(t):
    """What the sensor's profile does not have is said; what is not used is named."""
    scans, truth = t.osf("dark", 3, "RNG15_RFL8_NIR8")
    t.refused(None, "dark_no", ["no 'intensity'", "RNG15_RFL8_NIR8", "--intensity-field reflectivity"], *scans)
    out, seq = t.converted(None, "dark_out", *scans, "--intensity-field", "reflectivity")
    check(any("field reflectivity" in w for w in seq["warnings"]) and "intensity" not in seq["streams"]["lidar0"]["fields"], seq["streams"]["lidar0"])
    d = os.path.join(out, "mav0", "lidar0")
    for stamp, _, s in truth:
        got = np.fromfile(os.path.join(d, "data", f"{stamp}.xyzit"), "<f4").reshape(-1, 5)
        check(np.array_equal(got[:, 3], s["reflectivity"][s["hit"]]), "reflectivity as the intensity")

    # Two returns for each place, a mounting, poses of a SLAM program, a field of its own.
    def more(k, f):
        f.body_to_world[:, 0, 3] = k  # the first scan's pose is 1, as in a real file
        f.add_field("MADE_UP", np.uint32, (3,), t.core.FieldClass.FRAME_FIELD)

    def mounted(info):
        info.sensor_to_body = np.array([[0, -1, 0, 0.5], [1, 0, 0, 0], [0, 0, 1, 1.5], [0, 0, 0, 1.0]])

    scans, truth = t.osf("more", 3, "RNG19_RFL8_SIG16_NIR16_DUAL", change=more, about=mounted)
    out, seq = t.converted(None, "more_out", *scans)
    for stamp, _, s in truth:
        side = np.load(os.path.join(out, "mav0", "lidar0", "points", f"{stamp}.npy"))
        check(all(np.array_equal(side[k], s[k][s["hit"]]) for k in ("range", "range2", "signal2", "reflectivity2")), f"{side.dtype}")
        got = np.fromfile(os.path.join(out, "mav0", "lidar0", "data", f"{stamp}.xyzit"), "<f4").reshape(-1, 5)
        check(all(np.array_equal(got[:, i], s[k][s["hit"]]) for i, k in enumerate("xyz")), "the mounting is not applied: points in os_lidar")
    about = seq["streams"]["lidar0"]["osf"]
    check(about["poses_not_used"] and about["sensor_to_body_not_applied"][0][3] == 0.5 and about["fields_not_written"] == ["MADE_UP"], about)
    for word in ("the file has poses", "the file has a mounting", "a second return"):
        check(any(word in w for w in seq["warnings"]), (word, seq["warnings"]))
    print("no signal, two returns, a mounting, poses, a field of its own: said: OK")


def faulty_scans(t):
    """Packets that did not come, and times that no scan has."""
    def change(k, f):
        if k == 2:
            f.status[:] = 0
        if k == 4:
            f.timestamp[100:116] -= np.uint64(99_700_000)
        if k == 5:
            f.timestamp[100:116] += np.uint64(200_000_000)
        if k == 6:
            f.timestamp[:] -= np.uint64(4 * SWEEP_NS)
        if k == 7:
            f.field("RANGE")[:] = 0
        if k == 8:  # returns in columns that are not marked valid
            f.field("RANGE")[:, 200:216] = 1234

    scans, truth = t.osf("faulty", 10, change=change, lost={0: slice(0, 256), 8: slice(200, 216), 9: slice(496, 512)})
    out, seq = t.converted(None, "faulty_out", *scans)
    lidar = seq["streams"]["lidar0"]
    d = os.path.join(out, "mav0", "lidar0")
    # Those that were read and are faulty are in points/ under their number; same_scans() has no way to say so for these times.
    words = {2: "none of its columns came", 4: "80.2 ms before its first one", 5: "a sweep takes 100.0 ms", 6: "before the scan before it", 7: "no return"}
    check([f["message"] for f in lidar["faulty_scans"]] == list(words) and all(w in f["why"] for w, f in zip(words.values(), lidar["faulty_scans"])),
          lidar["faulty_scans"])
    kept = [f for f in os.listdir(os.path.join(d, "points")) if f.startswith("faulty")]
    check(sorted(kept) == [f"faulty_{k:06d}.npy" for k in (5, 6, 7)], kept)
    for f in kept:
        os.remove(os.path.join(d, "points", f))
    same_scans(out, [(k, s) for k, s in enumerate(truth) if k not in words], "osf")
    check(lidar["received"] == 10 and [i["message"] for i in lidar["incomplete_scans"]] == [0], lidar["incomplete_scans"])
    check([x[2] is None for x in stamps(out, "lidar0")] == [k in words for k in range(10)], stamps(out, "lidar0"))
    check(lidar["osf"]["returns_without_a_time"] == 64 * 16, lidar["osf"])
    check(any("5 of 10 scans are faulty" in w for w in seq["warnings"]) and any("1024 returns" in w for w in seq["warnings"]), seq["warnings"])
    print("lost packets, false times, returns without a time: named, and not in data.csv: OK")


def damaged_files(t):
    scans, truth = t.osf("whole", 8, block=100_000)  # a block for each scan
    whole = t.path("whole.osf")
    size = os.path.getsize(whole)

    def spoiled(name, at=None, end=None):
        with open(whole, "rb") as f:
            data = bytearray(f.read())
        if at is not None:
            data[at] ^= 0xFF
        with open(t.path(name + ".osf"), "wb") as f:
            f.write(data[:end])
        return ["--lidar-osf", t.path(name + ".osf") + "=lidar0"]

    # A changed byte: refused, or it costs its block and no more.
    one = spoiled("changed", size // 2)
    t.refused(None, "changed_no", ["a damaged block", "Copy it again", "--damaged"], *one)
    out, seq = t.converted(None, "changed_out", *one, "--damaged")
    lost = [f["message"] for f in seq["streams"]["lidar0"]["faulty_scans"]]
    check(1 <= len(lost) <= 2 and "damaged block" in seq["streams"]["lidar0"]["faulty_scans"][0]["why"], seq["streams"]["lidar0"]["faulty_scans"])
    same_scans(out, [(k, s) for k, s in enumerate(truth) if k not in lost], "osf")
    check(any(f"{len(lost)} of 8 scans are faulty" in w for w in seq["warnings"]), seq["warnings"])
    # Cut off: refused, or read as far as it goes.
    cut = spoiled("cut", end=int(size * 0.6))
    t.refused(None, "cut_no", ["damaged", "--damaged"], *cut)
    out, seq = t.converted(None, "cut_out", *cut, "--damaged")
    n = seq["streams"]["lidar0"]["messages"]
    check(3 <= n <= 5, f"about 0.6 of 8 scans, read {n}")
    same_scans(out, list(enumerate(truth))[:n], "osf")
    check(any("damaged .osf (--damaged)" in w for w in seq["warnings"]) and seq["choices"]["damaged"], seq["warnings"])
    # The library may crash on a damaged index; whatever it does, it is said and nothing is written.
    t.refused(None, "index_no", ["index.osf"], *spoiled("index", size - 2000))
    t.refused(None, "text", ["test_convert_osf.py"], "--lidar-osf", os.path.abspath(__file__) + "=lidar0")
    t.refused(None, "empty", ["nothing.osf"], *spoiled("nothing", end=0))
    t.refused(None, "missing", ["is not a file"], "--lidar-osf", t.path("missing.osf") + "=lidar0")
    # Two LiDARs in one file.
    both = [sensor(t.core), sensor(t.core)]
    both[1].sn = 2
    with t.lib.Writer(t.path("two.osf"), both) as w:
        for i, info in enumerate(both):
            f = t.core.LidarFrame(info)
            f.status[:] = 1
            f.timestamp[:] = f.receive_timestamp[0] = T0 + i
            w.save(i, f)
    t.refused(None, "two_no", ["2 LiDARs"], "--lidar-osf", t.path("two.osf") + "=lidar0")
    print("damaged files: a block, the end, the index, not an .osf: said, and read as far as they go: OK")


def words(t):
    """Options that do not go together."""
    scans = ["--lidar-osf", __file__ + "=lidar0"]
    for name, said, options in (("no_bag", "--bag is missing", ["--imu", IMU + "=imu0"]), ("alone", "both are needed", [SAME]),
                                ("times", "an .osf has both", ["--point-time-zero"])):
        t.refused(None, "words_" + name, [said], *scans, *options)


def calibration(t):
    """The LiDAR + IMU step with the LiDAR from an .osf and the IMU from a bag; the LiDAR's clock counts from power-on."""
    scans, _ = t.osf("drive", 160, zero=UPTIME0, every=4)
    bag, _ = t.bag("drive_bag", seconds=16.0, rows=1, columns=1)
    out, _ = t.converted(bag, "drive_out", *scans, SAME, "--common-clock", topics=OTHERS)
    solved(t, out, 1e-3 - WAY_NS * 1e-9 - 0.1 / COLUMNS)  # both keep how long their messages were on their way


def main():
    cli = Cli(sys.argv[1], "osf")
    try:
        for path in [p for p in (pkgs, ouster_pkgs) if p and p not in sys.path]:
            sys.path.append(path)
        try:
            from ouster.sdk import core, osf
        except ImportError as e:
            t = OsfTest(cli, None, None)
            t.refused(None, "no_library", ["ouster-sdk", "--ouster-pkgs"], "--lidar-osf", __file__ + "=lidar0")
            print(f"without ouster-sdk it is said; the rest needs it (MSCAL_OUSTER_PKGS): {e}; skipping")
            return SKIP
        t = OsfTest(cli, core, osf)
        for part in (both_ways, clocks, fields, faulty_scans, damaged_files, words, calibration):
            part(t)
        print("e2e_convert_osf: OK")
        return 0
    finally:
        cli.cleanup()


if __name__ == "__main__":
    sys.exit(main())
