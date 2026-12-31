"""The LiDAR and its own IMU from an Ouster's raw packets in a ROS 2 bag (scripts/convert/rosbag2_camera_imu.py --lidar-packets). The packets are made up here:
the LiDAR's by Ouster's own library from the scene of osf_file.py, the IMU's byte by byte. Synthetic evidence; no recording is stored.

The rule, written before the reader: the same scan through its packets and through the cloud of the ROS 2 driver gives the same points in the same frame,
with the same times, rings and values, in the same order; what did not come is missing and nothing else.

usage: test_convert_packets.py <path to mscal>   (needs rosbags and ouster-sdk, see test_convert_osf.py)
"""
import json
import os
import struct
import sys

from mscal_e2e import SKIP, Cli, check
import numpy as np
from test_convert_rosbag2_lidar import IMAGE, IMU, LIDAR, STORE, Test, pkgs, same_others, same_scans, solved, stamps
from ros2_lidar_bag import SWEEP_NS, T0, UPTIME0
from osf_file import COLUMN_NS, COLUMNS, LAST_NS, PER_PACKET, WAY_NS, as_driver, library_frame, scene, sensor

ouster_pkgs = os.environ.get("MSCAL_OUSTER_PKGS", "")
PACKETS, IMU_PACKETS, METADATA, TYPE = "/ouster/lidar_packets", "/ouster/imu_packets", "/ouster/metadata", "ouster_sensor_msgs/msg/PacketMsg"
OTHERS = ["--imu", IMU + "=imu0", "--image", IMAGE + "=cam0"]
SCANS, OWN_IMU = ["--lidar-packets", PACKETS + "=lidar0"], ["--imu", IMU_PACKETS + "=imu1"]
EACH = COLUMNS // PER_PACKET  # packets of a scan
IMU_WAY_NS = 3_000_000  # from an IMU packet's last sample to the computer


def register():
    from rosbags.typesys import get_types_from_msg

    STORE.register(get_types_from_msg("uint8[] buf", TYPE))


def packet(buf):
    return STORE.serialize_cdr(STORE.types[TYPE](buf=np.array(buf, np.uint8)), TYPE)


def text(info):
    return STORE.serialize_cdr(STORE.types["std_msgs/msg/String"](data=info if isinstance(info, str) else info.to_json_string()), "std_msgs/msg/String")


class PacketTest(Test):
    topics = ()

    def __init__(self, cli, core):
        super().__init__(cli)
        self.core = core

    def convert(self, bag, name, *options, topics=None):
        return super().convert(bag, name, *options, *(["--ouster-pkgs", ouster_pkgs] if self.core and ouster_pkgs else []), topics=topics)

    def sensor(self, new_imu=True):
        info = sensor(self.core)
        if new_imu:
            info.format.udp_profile_imu = info.config.udp_profile_imu = self.core.UDPProfileIMU.ACCEL32_GYRO32_NMEA
            info.format.imu_measurements_per_packet, info.format.imu_packets_per_frame = 8, 8
        return info

    def packets(self, info, count, zero=0, frame="os_lidar", lost=(), swap=(), every=1):
        """The scene as packets. lost, swap: numbers of packets, counted from the recording's first: they do not come; each changes place with the next.
        Returns the messages and the truth [(stamp, arrival, arrays)] of what came of each scan."""
        from ouster.sdk.util import frame_to_packets

        messages, truth = [], []
        for k, s in enumerate(scene(info, count, every=every)):
            start = T0 + k * SWEEP_NS
            came = [p for p in range(EACH) if k * EACH + p not in lost]
            for p, m in enumerate(frame_to_packets(library_frame(self.core, info, s, k, start - zero), info)):
                if p in came:
                    messages.append([start + (p + 1) * SWEEP_NS // EACH + WAY_NS, PACKETS, TYPE, packet(m.buf)])
            s["valid"] = np.isin(np.arange(COLUMNS) // PER_PACKET, came)
            s["range"] = np.where(s["valid"], s["range"], 0)
            if came:
                truth.append((start - zero + int(COLUMN_NS[came[0] * PER_PACKET]), start + (came[-1] + 1) * SWEEP_NS // EACH + WAY_NS, as_driver(info, s, frame)))
        for i in swap:
            messages[i][3], messages[i + 1][3] = messages[i + 1][3], messages[i][3]
        return messages, truth

    def imu_packets(self, info, seconds, zero=0, seed=5):
        """The sensor's own IMU. Returns the messages and [(stamp, receive time, w [rad/s], a [m/s^2])]."""
        rng, messages, truth = np.random.default_rng(seed), [], []
        size, per = self.core.PacketFormat(info).imu_packet_size, max(1, info.format.imu_measurements_per_packet)
        step = 10_000_000 if per == 1 else 1_562_500
        for first in range(0, int(seconds * 1e9), per * step):
            at = [T0 + first + i * step for i in range(per)]
            w, a = rng.normal(0, 1, (per, 3)).astype(np.float32), (rng.normal(0, 0.1, (per, 3)) + [0, 0, 9.8]).astype(np.float32)
            buf = bytearray(size)
            if per == 1:  # LEGACY: system, accelerometer and gyro time [ns], g, deg/s
                w, a = np.float32(np.degrees(w)), np.float32(a / 9.80665)
                struct.pack_into("<3Q6f", buf, 0, 1, at[0] - zero - 1000, at[0] - zero, *a[0], *w[0])
                w, a = np.radians(w), a * 9.80665
            for i in range(per if per > 1 else 0):  # a sample: time, column, status, m/s^2, rad/s
                struct.pack_into("<QHH6f", buf, 132 + 36 * i, at[i] - zero, i, 1, *a[i], *w[i])
            messages.append((at[-1] + IMU_WAY_NS, IMU_PACKETS, TYPE, packet(buf)))
            truth += [(t - zero, at[-1] + IMU_WAY_NS, *map(float, w[i]), *map(float, a[i])) for i, t in enumerate(at)]
        return messages, truth


def same_imu(out, truth, constant=0, rtol=1e-6):
    with open(os.path.join(out, "mav0", "imu1", "data.csv")) as f:
        rows = [line.split(",") for line in f if not line.startswith("#")]
    check([int(r[0]) for r in rows] == [r[0] + constant for r in truth], "times of the sensor's own IMU")
    check(np.allclose([[float(v) for v in r[1:]] for r in rows], [r[2:] for r in truth], rtol=rtol, atol=1e-7), "values of the sensor's own IMU")


def both_ways(t):
    """One scene, as the driver's clouds and as packets, in one bag."""
    info = t.sensor()
    scans, truth = t.packets(info, 10)
    samples, own = t.imu_packets(info, 1.0)
    bag, sent = t.bag("both", rows=64, columns=COLUMNS, change=lambda k, s, stamp: s.update(truth[k][2]) or stamp,
                      extra=[*scans, *samples, (T0, METADATA, "std_msgs/msg/String", text(info))])
    out, seq = t.converted(bag, "both_out", *SCANS, *OWN_IMU, "--lidar", LIDAR + "=cloud", topics=OTHERS)
    same_scans(out, list(enumerate(truth)), "osf")
    same_others(out, sent)
    same_imu(out, own)
    a, b = (os.path.join(out, "mav0", stream, "data") for stream in ("cloud", "lidar0"))
    check(sorted(os.listdir(a)) == sorted(os.listdir(b)) and len(os.listdir(a)) == 10, "the same scans both ways")
    for name in os.listdir(a):
        with open(os.path.join(a, name), "rb") as f, open(os.path.join(b, name), "rb") as g:
            check(f.read() == g.read(), f"{name}: the same points, times and intensities, bit by bit")
    check(stamps(out, "lidar0") == [(s, r, s) for s, r, _ in truth] and stamps(out, "imu1") == [(r[0], r[1], r[0]) for r in own], "stamps.csv")
    lidar, imu = (seq["streams"][n]["ouster_packets"] for n in ("lidar0", "imu1"))
    check(seq["schema"] == "mscal.sequence/4" and "ouster_packets" not in seq["streams"]["cloud"] and seq["warnings"] == [], seq["warnings"])
    check((lidar["packets"], lidar["packets_of_a_wrong_size"], lidar["points_in_frame"]) == (10 * EACH, 0, "os_lidar"), lidar)
    check(lidar["timestamp_mode"] == imu["timestamp_mode"] == "TIME_FROM_PTP_1588" and len(imu["imu_to_sensor_by_design_mm"]) == 4, (lidar, imu))
    check(seq["streams"]["lidar0"]["frame_id"] == "os_lidar" and seq["streams"]["imu1"]["frame_id"] == "os_imu", seq["streams"])
    check(os.path.exists(os.path.join(out, "mav0", "lidar0", "driver_metadata.json")), "the sensor's description is kept")

    # The other frame; the older IMU packet, alone; a part of the recording.
    info = t.sensor(new_imu=False)
    scans, truth = t.packets(info, 5, frame="os_sensor")
    samples, own = t.imu_packets(info, 0.5)
    bag, _ = t.bag("older", seconds=0.5, clouds=False, extra=[*scans, *samples, (T0 + 1, METADATA, "std_msgs/msg/String", text(info))])
    out, seq = t.converted(bag, "older_out", *SCANS, "--ouster-frame", "os_sensor")
    same_scans(out, list(enumerate(truth)), "osf")
    check(seq["streams"]["lidar0"]["frame_id"] == "os_sensor" and seq["choices"]["osf_frame"] == "os_sensor", seq["choices"])
    out, seq = t.converted(bag, "imu_alone", *OWN_IMU)
    same_imu(out, own)
    check(seq["schema"] == "mscal.sequence/4" and list(seq["streams"]) == ["imu1"], seq)
    print("one scene through the driver's clouds and through the packets: the same points bit by bit; the sensor's own IMU, both forms: OK")


def missing(t):
    """Recordings begin and end inside a scan, and packets get lost or come in another order."""
    info = t.sensor()
    # Not there: 20 packets of scan 0, the last of scan 2, five of scan 4, all of scan 6, all but 3 of the last.
    lost = [*range(20), 3 * EACH - 1, *range(4 * EACH + 10, 4 * EACH + 15), *range(6 * EACH, 7 * EACH), *range(9 * EACH + 3, 10 * EACH)]
    scans, truth = t.packets(info, 10, lost=lost, swap=(EACH - 20 - 1, 2 * EACH))  # at the border of two scans, and inside one
    truth[0] = (truth[0][0], scans[EACH - 20][0], truth[0][2])  # its last packet came one place later
    bag, _ = t.bag("lost", clouds=False, extra=[*scans, (T0, METADATA, "std_msgs/msg/String", text(info))])
    out, seq = t.converted(bag, "lost_out", *SCANS)
    same_scans(out, list(enumerate(truth)), "osf")
    check(len(truth) == 9, "a scan of which nothing came is not there")
    lidar = seq["streams"]["lidar0"]
    check([i["message"] for i in lidar["incomplete_scans"]] == [0, 4, 8] and lidar["faulty_scans"] == [], lidar)
    check(any("3 scans lack more than a tenth" in w for w in seq["warnings"]), seq["warnings"])
    # The last scan's packets are the few that the library still holds back for the scan before it.
    scans, truth = t.packets(info, 3, lost=[2 * EACH - 1, *range(2 * EACH + 3, 3 * EACH)])
    bag, _ = t.bag("held", seconds=0.3, clouds=False, extra=[*scans, (T0, METADATA, "std_msgs/msg/String", text(info))])
    same_scans(t.converted(bag, "held_out", *SCANS)[0], list(enumerate(truth)), "osf")
    # Packets of another size are not read.
    scans, truth = t.packets(info, 3)
    bag, _ = t.bag("size", seconds=0.3, clouds=False, extra=[*scans, (T0 + 5, PACKETS, TYPE, packet(np.zeros(100))), (T0, METADATA, "std_msgs/msg/String", text(info))])
    out, seq = t.converted(bag, "size_out", *SCANS)
    same_scans(out, list(enumerate(truth)), "osf")
    check(any("1 packets do not have the size" in w for w in seq["warnings"]), seq["warnings"])
    print("scans begun or ended by the recording, lost packets, another order, another size: what came is there, the rest is named: OK")


def clocks(t):
    """The sensor counts from power-on: one constant for the LiDAR and its IMU."""
    info = t.sensor()
    info.config.timestamp_mode = t.core.TimestampMode.TIME_FROM_INTERNAL_OSC
    scans, truth = t.packets(info, 10, zero=UPTIME0)
    samples, own = t.imu_packets(info, 1.0, zero=UPTIME0)
    bag, others = t.bag("uptime", clouds=False, extra=[*scans, *samples, (T0, METADATA, "std_msgs/msg/String", text(info))])
    t.refused(bag, "uptime_no", ["the streams' clocks differ", "1743.0 s", "--common-clock", "Nothing was written"], *SCANS, *OWN_IMU, topics=OTHERS)
    out, seq = t.converted(bag, "uptime_common", *SCANS, *OWN_IMU, "--common-clock", topics=OTHERS)
    constant = UPTIME0 + SWEEP_NS + WAY_NS - LAST_NS
    check({k: v["constant_ns"] for k, v in seq["clock"]["streams"].items()} == {"lidar0": constant, "imu1": constant, "imu0": 1_000_000, "cam0": 3_000_000}, seq["clock"])
    same_scans(out, list(enumerate(truth)), "osf", constant)
    same_imu(out, own, constant)
    same_others(out, others, 1_000_000, 3_000_000)
    check(seq["streams"]["lidar0"]["ouster_packets"]["timestamp_mode"] == "TIME_FROM_INTERNAL_OSC", seq["streams"]["lidar0"])
    scans, _ = t.packets(info, 5, zero=-37 * 10**9)
    bag, _ = t.bag("tai", seconds=0.5, clouds=False, extra=[*scans, (T0, METADATA, "std_msgs/msg/String", text(info))])
    t.refused(bag, "tai_no", ["37", "TAI"], *SCANS, topics=OTHERS)
    print("clocks: told apart before writing, one constant for one sensor: OK")


def words(t):
    info = t.sensor()
    scans, truth = t.packets(info, 3)
    samples, _ = t.imu_packets(info, 0.3)
    about = lambda *infos: [(T0 + i, METADATA, "std_msgs/msg/String", text(x)) for i, x in enumerate(infos)]
    bag, _ = t.bag("no_text", seconds=0.3, extra=[*scans, *samples])
    t.refused(bag, "no_text_no", [METADATA, "Record that topic too"], *SCANS)
    t.refused(bag, "no_text_imu", [METADATA, "Record that topic too"], *OWN_IMU)
    t.refused(bag, "as_cloud", [PACKETS, "not sensor_msgs/msg/PointCloud2", "--lidar-packets"], "--lidar", PACKETS + "=lidar0")
    t.refused(bag, "as_packets", [LIDAR, "clouds go with --lidar"], "--lidar-packets", LIDAR + "=lidar0")
    t.refused(bag, "both_no", ["either clouds"], "--lidar", PACKETS + "=a", *SCANS)
    t.refused(bag, "nope", ["/nope", "not in the bag"], "--lidar-packets", "/nope=lidar0")
    bag, _ = t.bag("bad_text", seconds=0.3, clouds=False, extra=[*scans, *about("{")])
    t.refused(bag, "bad_text_no", [METADATA, "not readable"], *SCANS)
    other = json.loads(info.to_json_string())
    other["lidar_data_format"]["columns_per_frame"] = 1024
    bag, _ = t.bag("two", seconds=0.3, clouds=False, extra=[*scans, *about(info, json.dumps(other))])
    t.refused(bag, "two_no", [METADATA, "set differently"], *SCANS)
    again = json.loads(info.to_json_string())
    again["sensor_info"]["initialization_id"] = 77
    bag, _ = t.bag("again", seconds=0.3, clouds=False, extra=[*scans, *about(info, json.dumps(again))])
    out, seq = t.converted(bag, "again_out", *SCANS)
    same_scans(out, list(enumerate(truth)), "osf")
    check(any("started again" in w for w in seq["warnings"]), seq["warnings"])
    print("no description of the sensor, two of them, a wrong topic: said before anything is written: OK")


def calibration(t):
    """The LiDAR + IMU step with the LiDAR from packets; its clock counts from power-on."""
    info = t.sensor()
    scans, _ = t.packets(info, 160, zero=UPTIME0, every=4)
    bag, _ = t.bag("drive", seconds=16.0, rows=1, columns=1, clouds=False, extra=[*scans, (T0, METADATA, "std_msgs/msg/String", text(info))])
    # both keep how long their messages were on their way
    solved(t, t.converted(bag, "drive_out", *SCANS, "--common-clock", topics=OTHERS)[0], 1e-3 - WAY_NS * 1e-9 - 0.1 / COLUMNS)


def main():
    cli = Cli(sys.argv[1], "packets")
    try:
        register()
        for path in [p for p in (pkgs, ouster_pkgs) if p and p not in sys.path]:
            sys.path.append(path)
        try:
            from ouster.sdk import core
        except ImportError as e:
            t = PacketTest(cli, None)
            bag, _ = t.bag("no_library", seconds=0.3, clouds=False, extra=[(T0, PACKETS, TYPE, packet(np.zeros(100))),
                                                                           (T0, METADATA, "std_msgs/msg/String", text("{}"))])
            t.refused(bag, "no_library_no", ["ouster-sdk", "--ouster-pkgs"], *SCANS)
            print(f"without ouster-sdk it is said; the rest needs it (MSCAL_OUSTER_PKGS): {e}; skipping")
            return SKIP
        t = PacketTest(cli, core)
        for part in (both_ways, missing, clocks, words, calibration):
            part(t)
        print("e2e_convert_packets: OK")
        return 0
    finally:
        cli.cleanup()


if __name__ == "__main__":
    sys.exit(main())
