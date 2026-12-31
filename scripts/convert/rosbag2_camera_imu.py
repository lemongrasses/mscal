"""Offline conversion of a ROS 2 bag (rosbag2: sqlite3 or mcap) with camera images, IMU messages and LiDAR scans into
mscal's EuRoC-ASL layout, e.g. the rig's recordings of /basler/image_raw, /openrtk330/imu/data_raw and /ouster/points.
Development tool, not part of mscal; needs the `rosbags` package (pip) and python3 OpenCV + numpy. The LiDAR can also come from an Ouster
.osf file (--lidar-osf; osf_reader.py, needs the ouster-sdk package, installed by whoever uses it).

    <out>/sequence.json            provenance: bag, metadata sha256, topics, encodings, frame_ids, counts,
                                   time source, IMU unit check, converter
    <out>/mav0/<cam>/data.csv      #timestamp [ns],filename        (timestamp = header.stamp)
    <out>/mav0/<cam>/data/<ns>.png images (mono and raw Bayer: one channel, unchanged; colour: BGR)
    <out>/mav0/<cam>/sensor.yaml   sensor_type: camera, rate_hz, resolution, pixel_format, comment (frame_id, encoding)
    <out>/mav0/<imu>/data.csv      #timestamp [ns],w_RS_S_x [rad s^-1],...,a_RS_S_z [m s^-2]
    <out>/mav0/<imu>/sensor.yaml   sensor_type: imu, rate_hz, comment (frame_id)

Message header stamps are used, not the bag's receive times (a stream whose stamps are all zero is refused
unless --receive-time is given; the choice is recorded). sensor_msgs/Image encodings mono8, mono16, rgb8,
bgr8, rgba8, bgra8 and bayer_{rggb,bggr,gbrg,grbg}{8,16} are read; others are refused by name.
sensor_msgs/CompressedImage (jpeg/png) is decoded and written as PNG. IMU messages are taken as ROS
defines them (rad/s, m/s^2); the static start of each IMU stream is checked: a median |a| near 1 means g
units (refused unless --accel-scale is given), far from 9.81 is reported.

Stamps (1.1): header stamps that go backwards or repeat in bag order (a stepped or reset clock, e.g. a host
clock step or device time before a GNSS fix) are refused unless --allow-nonmonotonic is given (then sorted,
repeats dropped). Per stream, sequence.json records the header stamp minus the bag receive time (median,
5-95 % spread, drift in ppm) and gaps over 3 nominal periods. Warnings (sequence.json "warnings"): a camera
and an IMU whose median offsets differ by 50 ms or more (camera-IMU searches a constant shift within
max_shift_s, default 100 ms), and a relative drift that moves the offset by more than 5 ms between the
halves (the segment_timeshift_diff check). The offsets include each stream's transport latency: a rough
indication of separate clocks, not a time calibration (docs/timing.md).

1.2: Bayer images had red and blue swapped (wrong OpenCV pattern names) in 1.1 and older; convert again if the
colour matters (gray values change too: the two channels have different weights).
1.3: Bayer images are kept as recorded (the raw mosaic in a one-channel PNG) and sensor.yaml states the
pixel_format; mscal converts when it reads them. --debayer writes BGR images as before. A topic whose
encoding changes within the window is refused.
1.4: ROS names only the container of a 16-bit stream (mono16, bayer_*16), not how many bits the sensor
filled, and mscal scales a stored value to 8 bit by the stated depth. A 12-bit stream called mono16 would
therefore be read 16x too dark. The largest value of each 16-bit stream is measured and recorded; when it
fits in 10 or 12 bits the stream is refused unless --bits says what it is.

1.5: LiDAR scans (--lidar), and with them the choice of the clocks; --damaged. Without --lidar and --damaged the output is that of 1.4,
but a bag that has a -wal file left over is now refused (1.4 left out the messages in it and did not say so), and one whose .db3 is
shorter than it says is refused with a sentence.

1.6: the LiDAR from an .osf file. Without --lidar-osf the output is that of 1.5.

1.7: --stretch TOPIC for a thermal camera. Its mono16 values are often hundredths of a kelvin: a few hundred steps between a board's
squares, which the usual step to 8 bit (a division by 256) takes away. Each picture is written as mono8 by a straight line of its own, so
that no edge moves; <out>/mav0/<cam>/stretch.csv says which stored values became 0 and 255. Without --stretch the output is that of 1.6.

1.8: the LiDAR and its own IMU from an Ouster's raw packets. Without them the output is that of 1.7.

LiDAR (sensor_msgs/PointCloud2 as the Ouster ROS 2 driver sends it). Read in the driver's source on 2026-12-24,
github.com/ouster-lidar/ouster-ros, branch ros2 at bbe9a89 and humble-devel at 73cf036:
  - Fields (os_point.h, sensor_point_types.h, common_point_types.h, config/driver_params.yaml point_type): original, the default: x y z
    intensity t reflectivity ring ambient range; native: the sensor's fields, with signal instead of intensity; xyz and xyzi have neither
    ring nor t, xyzir has no t. The types differ between versions: fields are read by their name and the type the message states.
  - t: uint32, ns after the scan's stamp; ring: the row, 0 at the top (point_cloud_compose.h).
  - A place without a return: NaN, in older versions 0, 0, 0 (CHANGELOG).
  - A profile without signal (RNG15_RFL8_NIR8): original has intensity 0 for every point (point_transform.h). Said in the output;
    --intensity-field reflectivity takes that instead.
  - Stamp (lidar_packet_handler.h; timestamp_mode in driver_params.yaml): the time of the scan's first column. TIME_FROM_INTERNAL_OSC,
    TIME_FROM_SYNC_PULSE_IN, TIME_FROM_PTP_1588 (the driver adds ptp_utc_tai_offset, -37 s by default): on the sensor's clock.
    TIME_FROM_ROS_TIME: on the computer's, from the arrival of a scan's first packet, while t stays the sensor's. A cloud does not say which; if the
    driver's metadata topic is in the bag, it is kept as <lidar>/driver_metadata.json.
With --lidar:
    <out>/mav0/<lidar>/data.csv, data/<ns>.xyzit, points/<ns>.npy   see lidar_writer.py: every point with a return, bit by bit; points/ has
                                     the ring and the exact time, which mscal does not read; faulty scans are named and not in data.csv
    <out>/mav0/<any stream>/stamps.csv   the header stamp and the receive time of every message, and the time it has in data.csv (empty:
                                     not there)
    <out>/sequence.json              "schema": "mscal.sequence/2" with "clock", "choices" and "damaged"; without --lidar and --damaged
                                     the form before it, which has no schema
Clocks: mscal's steps compare the times of two sensors as they stand and search a small shift only. Before anything is written the first messages
are looked at; when two streams' stamps are further apart than --clock-limit-ms, seen from when the messages came, one of these is needed:
  --common-clock   each stream keeps its own stamps and their intervals, moved by one constant: the median of receive time minus stamp
                   (LiDAR: minus the stamp and the time of the scan's last column, since a scan is sent when it is complete;
                   without point times: minus one sweep). What remains is how
                   long each message was on its way, and the drift, which is reported.
  --keep-clocks    header stamps as they are.
  --use-receive-time TOPIC   for a sensor whose own stamps cannot be used, e.g. stand still (LiDAR: less the time of the last column).

--lidar-osf FILE=stream: the scans of an .osf in the same form, by the same rules, alone or beside the streams of a bag; one run, one dataset.
  - points/ has the names of the driver's clouds (intensity is the signal), the sensor's own number types, and every further field of the sensor.
  - Points are in os_lidar, as the ROS 2 driver sends them by default; --osf-frame os_sensor for the other. The dataset names the frame.
  - Clocks: an .osf has the times the packets reached the computer that wrote it, but not which computer. --osf-same-computer is the user's statement that
    it was the bag's, at the same time; it is kept in the dataset, and refused when the two have no time in common. Without it --common-clock is not
    possible, and --keep-clocks only makes sense when every sensor keeps the time of day itself (sync pulse with NMEA, PTP).
    <out>/mav0/<lidar>/osf_metadata.json   the sensor's description as in the file
    <out>/sequence.json                    "schema": "mscal.sequence/3": as /2, and "osf" at the stream; "bag" is null when there is none

--lidar-packets TOPIC=stream: a bag with the raw packets that Ouster's driver passes on (ouster_sensor_msgs/PacketMsg, e.g. /ouster/lidar_packets) instead of
its clouds; needs ouster-sdk (--ouster-pkgs) and the driver's metadata topic beside them. The scans come out as from an .osf: same fields, --ouster-frame
for the frame. The sensor's own IMU: --imu /ouster/imu_packets=imu1.
  - Stamps are the sensor's own clock (its timestamp_mode is in sequence.json), without what the driver would add or put in their place.
  - A scan with missing packets stays, with the columns that came, and is named when more than a tenth is missing. Mostly the first and the last one.
  - --common-clock moves the LiDAR and the IMU of one Ouster by the same constant.
    <out>/sequence.json                    "schema": "mscal.sequence/4": as /2 or /3, and "ouster_packets" at the streams that come from packets

usage: python3 -I scripts/convert/rosbag2_camera_imu.py --pkgs <dir with rosbags> --bag <bag dir> --out <dir>
         --image /basler/image_raw=cam0 --imu /openrtk330/imu/data_raw=imu0
         [--start 10] [--duration 60] [--every 1] [--accel-scale 1] [--receive-time] [--allow-nonmonotonic]
         [--lidar /ouster/points=lidar0 [--common-clock | --keep-clocks] [--use-receive-time TOPIC] [--intensity-field signal]
          [--point-time-zero] [--no-ring]] [--damaged]
         [--lidar-packets /ouster/lidar_packets=lidar0 --ouster-pkgs <dir with ouster-sdk> [--ouster-frame os_sensor]]
         [--lidar-osf scans.osf=lidar0 --ouster-pkgs <dir with ouster-sdk> [--osf-same-computer] [--osf-frame os_sensor]]
"""
import argparse
import datetime
import itertools
import json
import os
import sys
import time

CONVERTER = "rosbag2_camera_imu 1.8"
SCHEMA = "mscal.sequence/2"  # sequence.json without "schema": the form before it (converter 1.0 to 1.4)
SCHEMA_OSF = "mscal.sequence/3"  # with an .osf
SCHEMA_PACKETS = "mscal.sequence/4"  # with an Ouster's packets
LOOK_AT = 20  # messages of each stream that are looked at before anything is written

ap = argparse.ArgumentParser()
ap.add_argument("--pkgs", help="directory with the rosbags package (prepended to sys.path)")
ap.add_argument("--allow-nonmonotonic", action="store_true",
                help="sort stamps that go backwards and drop repeated stamps instead of refusing the stream")
ap.add_argument("--bag", help="rosbag2 directory (with metadata.yaml); may be left out with --lidar-osf")
ap.add_argument("--out", required=True)
ap.add_argument("--image", action="append", default=[], help="topic=stream (sensor_msgs/Image or CompressedImage)")
ap.add_argument("--imu", action="append", default=[], help="topic=stream (sensor_msgs/Imu)")
ap.add_argument("--start", type=float, default=0.0, help="seconds after the first message")
ap.add_argument("--duration", type=float, default=0.0, help="seconds (0 = to the end)")
ap.add_argument("--every", type=int, default=1, help="keep every n-th image")
ap.add_argument("--debayer", action="store_true", help="write Bayer images demosaiced to BGR instead of the raw mosaic")
ap.add_argument("--bits", action="append", default=[],
                help="topic=10|12|16: significant bits of a 16-bit image stream (ROS states only the container)")
ap.add_argument("--stretch", action="append", default=[], metavar="TOPIC",
                help="a mono16 stream with little contrast (thermal camera): write 8 bit, each picture stretched by a straight line of its own")
ap.add_argument("--accel-scale", type=float, default=0.0, help="multiply accelerations (e.g. 9.80665 for g units)")
ap.add_argument("--receive-time", action="store_true", help="use the bag receive time when header stamps are zero")
ap.add_argument("--damaged", action="store_true", help="a bag that was cut off: read what is readable, and say so in the dataset")
li = ap.add_argument_group("LiDAR")
li.add_argument("--lidar", action="append", default=[], help="topic=stream (sensor_msgs/PointCloud2)")
clock = li.add_mutually_exclusive_group()
clock.add_argument("--common-clock", action="store_true", help="move each stream's stamps by one constant onto the time the messages came")
clock.add_argument("--keep-clocks", action="store_true", help="header stamps as they are, although the streams' clocks differ")
li.add_argument("--clock-limit-ms", type=float, default=100.0,
                help="further apart than this, the clocks differ and one of the two is needed (default 100: how far camera-IMU and "
                     "LiDAR-IMU search by default)")
li.add_argument("--use-receive-time", action="append", default=[], metavar="TOPIC", help="this topic by its receive time, not by its stamps")
li.add_argument("--intensity-field", default="intensity", metavar="FIELD",
                help="the field written as intensity (e.g. signal, reflectivity), or none for 0")
li.add_argument("--point-time-zero", action="store_true", help="a cloud without a time for each point: write 0 for every point")
li.add_argument("--no-ring", action="store_true", help="a cloud without rings: go on without")
li.add_argument("--lidar-packets", action="append", default=[], metavar="TOPIC=STREAM",
                help="an Ouster's raw packets (ouster_sensor_msgs/PacketMsg); its imu_packets go with --imu")
li.add_argument("--lidar-osf", metavar="FILE=STREAM", help="the scans of an Ouster .osf file")
li.add_argument("--ouster-pkgs", metavar="DIR", help="directory with the ouster-sdk package (appended to sys.path)")
li.add_argument("--osf-same-computer", action="store_true",
                help="you state that the .osf was written on the same computer and at the same time as the bag")
li.add_argument("--osf-frame", "--ouster-frame", dest="osf_frame", choices=["os_lidar", "os_sensor"], default="os_lidar",
                help="the frame of the points of an .osf or of packets (default os_lidar, as the ROS 2 driver's clouds)")
args = ap.parse_args()
if args.pkgs:
    sys.path.append(args.pkgs)  # after the system packages (their numpy matches python3-opencv)
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))  # python3 -I leaves the script's own folder out

import cv2  # noqa: E402
import numpy as np  # noqa: E402
from bag2_reader import Bag, BagError  # noqa: E402
from lidar_writer import LidarWriter, ScanError, cloud_array, field_problem, last_time_ns  # noqa: E402
from osf_reader import Osf  # noqa: E402
from ouster_scan import OusterError  # noqa: E402
from packet_reader import PACKET_TYPE, PacketBag, beside  # noqa: E402

if args.bag:
    from rosbags.typesys import Stores, get_typestore


begun = False  # a LiDAR recording: something is written already


def die(msg):
    sys.stderr.write("error: " + msg + (f". {args.out} is not complete" if begun else "") + "\n")
    sys.exit(2)


def mapping(items, what):
    out = {}
    for it in items:
        if "=" not in it:
            die(f"--{what} needs topic=stream, got '{it}'")
        t, s = it.split("=", 1)
        out[t] = s
    return out


# ROS (and GenICam) name a pattern by its first row's first two pixels and the next row's; OpenCV's BayerXX by the
# second row's second and third pixel: rggb is OpenCV's BayerBG (as in cv_bridge). Converter 1.1 and older used the
# same letters and so swapped red and blue.
BAYER = {"bayer_rggb8": cv2.COLOR_BayerBG2BGR, "bayer_bggr8": cv2.COLOR_BayerRG2BGR,
         "bayer_gbrg8": cv2.COLOR_BayerGR2BGR, "bayer_grbg8": cv2.COLOR_BayerGB2BGR}
BAYER.update({k[:-1] + "16": v for k, v in list(BAYER.items())})


def stretch(img):
    """16-bit gray -> 8-bit by one straight line, and the stored values that became 0 and 255. The ends lie a tenth of the range outside
    the 0.5 and 99.5 % values: single hot or dead pixels do not set them, and the board is not cut off, which would move its edges."""
    low, high = np.percentile(img, [0.5, 99.5])
    margin = max((high - low) / 10, 1.0)
    low, high = float(low - margin), float(high + margin)
    return np.clip(np.rint((img.astype(np.float64) - low) * 255 / (high - low)), 0, 255).astype(np.uint8), low, high


def decode_image(msg, typename):
    """BGR or gray image (numpy) of a sensor_msgs Image / CompressedImage, and the encoding."""
    if typename.endswith("CompressedImage"):
        img = cv2.imdecode(np.frombuffer(bytes(msg.data), np.uint8), cv2.IMREAD_UNCHANGED)
        if img is None:
            die(f"cannot decode compressed image (format '{msg.format}')")
        return img, "compressed:" + msg.format
    enc, h, w, step = msg.encoding, msg.height, msg.width, msg.step
    buf = np.frombuffer(bytes(msg.data), np.uint8)
    if enc == "mono8":
        return buf.reshape(h, step)[:, :w].copy(), enc
    if enc == "mono16" or (enc in BAYER and enc.endswith("16")):
        a = buf.reshape(h, step).view(">u2" if msg.is_bigendian else "<u2")[:, :w].astype(np.uint16)
        return (cv2.cvtColor(a, BAYER[enc]) if args.debayer and enc in BAYER else a), enc
    if enc in ("rgb8", "bgr8"):
        a = buf.reshape(h, step)[:, : w * 3].reshape(h, w, 3)
        return (cv2.cvtColor(a, cv2.COLOR_RGB2BGR) if enc == "rgb8" else a.copy()), enc
    if enc in ("rgba8", "bgra8"):
        a = buf.reshape(h, step)[:, : w * 4].reshape(h, w, 4)
        return cv2.cvtColor(a, cv2.COLOR_RGBA2BGR if enc == "rgba8" else cv2.COLOR_BGRA2BGR), enc
    if enc in BAYER:
        a = buf.reshape(h, step)[:, :w].copy()
        return (cv2.cvtColor(a, BAYER[enc]) if args.debayer else a), enc
    die(f"image encoding '{enc}' is not supported (mono8, mono16, rgb8, bgr8, rgba8, bgra8, bayer_*8, bayer_*16)")


def stamp_ns(msg):
    return int(msg.header.stamp.sec) * 1_000_000_000 + int(msg.header.stamp.nanosec)


def rate(ts):
    return (len(ts) - 1) / ((ts[-1] - ts[0]) * 1e-9) if len(ts) > 1 and ts[-1] > ts[0] else 0.0


images, imus, lidars = mapping(args.image, "image"), mapping(args.imu, "imu"), mapping(args.lidar, "lidar")
lidar_packets = mapping(args.lidar_packets, "lidar-packets")
if set(lidar_packets) & set(lidars):
    die("a topic is either clouds (--lidar) or packets (--lidar-packets)")
lidars.update(lidar_packets)
topics = {**images, **imus, **lidars}  # of the bag
osf_file = None  # stands in lidars and in streams like a topic
if args.lidar_osf:
    osf_file, _, stream = args.lidar_osf.rpartition("=")
    if not osf_file:
        die(f"--lidar-osf needs file=stream, got '{args.lidar_osf}'")
    if args.bag and not topics:
        die("--bag without a topic: give --image, --imu, --lidar and/or --lidar-packets")
    if args.point_time_zero or args.no_ring:
        die("--point-time-zero and --no-ring are for clouds without times or rings; an .osf has both")
    lidars[osf_file] = stream
if topics and not args.bag:
    die("--image, --imu, --lidar and --lidar-packets name topics of a bag: --bag is missing")
if args.osf_same_computer and not (osf_file and args.bag):
    die("--osf-same-computer says something of an .osf and a bag; both are needed for it")
bits_of = {}
for t, b in mapping(args.bits, "bits").items():
    if b not in ("10", "12", "16"):
        die(f"--bits {t}={b}: the significant bits of a 16-bit stream must be 10, 12 or 16")
    bits_of[t] = int(b)
if set(bits_of) - set(images):
    die(f"--bits names topics that are not --image topics: {sorted(set(bits_of) - set(images))}")
stretched = set(args.stretch)
if stretched - set(images):
    die(f"--stretch names topics that are not --image topics: {sorted(stretched - set(images))}")
if stretched & set(bits_of):
    die(f"--stretch and --bits for the same topic: {sorted(stretched & set(bits_of))}; a stretched stream is written in 8 bit")
if not images and not imus and not lidars:
    die("nothing to convert: give --image, --imu, --lidar and/or --lidar-packets, or --lidar-osf")
if not lidars and (args.common_clock or args.keep_clocks or args.use_receive_time or args.point_time_zero or args.no_ring):
    die("--common-clock, --keep-clocks, --use-receive-time, --point-time-zero and --no-ring go with --lidar or --lidar-packets")
if set(args.use_receive_time) - set(topics):
    die(f"--use-receive-time names topics that are not converted: {sorted(set(args.use_receive_time) - set(topics))}")
new_form = bool(lidars) or args.damaged
typestore = get_typestore(Stores.ROS2_HUMBLE) if args.bag else None
mav0 = os.path.join(args.out, "mav0")
streams = {}
t_wall = time.time()


def of_day(ns):
    """A stamp in words: a date, or seconds of a clock that does not know the date."""
    if ns < 10**9 * 10**8 * 5:  # before 1985
        return f"{ns * 1e-9:.1f} s"
    return datetime.datetime.fromtimestamp(ns * 1e-9, datetime.timezone.utc).strftime("%Y-%m-%d %H:%M:%S UTC")


def stamp_of(topic, msg, t_recv, last_ns=0):
    """The time of a message before any constant: its header stamp, or when asked its receive time (LiDAR: of the first column)."""
    t = stamp_ns(msg)
    if topic in args.use_receive_time or (t == 0 and args.receive_time):
        return t_recv - last_ns
    return t


def decoded(topic, raw, msgtype):
    """The message, or None for one of a damaged bag that cannot be decoded."""
    if not isinstance(raw, (bytes, bytearray, memoryview)):
        return raw  # from packets: a scan or a sample (packet_reader.py)
    try:
        return typestore.deserialize_cdr(raw, msgtype)
    except Exception as e:  # noqa: BLE001  (whatever a damaged message makes of the decoder)
        if not args.damaged:
            die(f"{topic}: a message cannot be decoded: {e}")
        return None


def cloud_of(msg):
    """The cloud of a sensor_msgs/PointCloud2 or of a scan that was put together from packets."""
    if not hasattr(msg, "cloud"):
        return cloud_array(msg)
    if msg.cloud is None:
        raise ScanError(msg.why)
    return msg.cloud


def of_span(span):
    return f"{of_day(span[0])} to {of_day(span[1])}"


def apart_in_time(a, b):
    return a[1] < b[0] or b[1] < a[0]


def leap(ns):
    """Two clocks that keep the time of day can differ by whole seconds with a reason. It is named, never taken off."""
    for s, why in ((37, "TAI, which a PTP clock often keeps, is 37 s ahead of UTC"), (18, "GPS time is 18 s ahead of UTC")):
        if abs(abs(ns) * 1e-9 - s) < 0.5:
            return f" ({why})"
    return ""


def times_of(cloud):
    """A copy of the points' times, or None when there are none (or none that can be used)."""
    return None if args.point_time_zero or "t" not in cloud.dtype.names else cloud["t"].copy()


def look_at_osf(begins):
    """The first scans of the .osf, and which part of the file is wanted (see Osf.scans). begins: the first stamps of the bag's streams."""
    part = None
    if args.start or args.duration > 0:  # the same part as of the bag; without a bag, seconds after the first scan
        by_arrival = args.osf_same_computer
        low = t0 + int(args.start * 1e9) if by_arrival else min(begins.values()) if begins else (
            next((s.stamp for s in osf.scans() if s.stamp), 0) + int(args.start * 1e9))
        high = low + int(args.duration * 1e9) if args.duration > 0 else 2**63
        part = lambda stamp, arrival: low <= (arrival if by_arrival else stamp) <= high  # noqa: E731
    first = list(itertools.islice((s for s in osf.scans(part) if s.cloud is not None), LOOK_AT))
    if not first:
        die(f"{osf_file} has no scan that can be read in the selected range")
    if args.intensity_field != "none" and args.intensity_field not in osf.of.dtype.names:
        has = ", ".join(n for n in osf.of.dtype.names if n not in ("x", "y", "z", "t", "ring"))
        die(f"{osf_file}: no '{args.intensity_field}' for the intensity (intensity is the sensor's signal, and its profile {osf.info.format.udp_profile_lidar} "
            f"decides what is there); there is: {has}. Pass --intensity-field reflectivity to take that, or none to write 0 for every point")
    if len(first) >= 5 and len({s.stamp for s in first}) == 1:
        die(f"{osf_file}: the sensor's time stands still ({of_day(first[0].stamp)} for the first {len(first)} scans)")
    if not all(s.arrival for s in first) and (args.common_clock or args.osf_same_computer):
        die(f"{osf_file} does not say when its scans reached the computer (an older program wrote it), so its clock cannot be compared with another. "
            "Nothing was written")
    ends, mode = bag.span() if topics else None, osf.info.config.timestamp_mode
    if topics and not args.osf_same_computer and not args.keep_clocks:
        die(f"{osf_file} does not say on which computer it was written, so its clock ({mode}, {of_day(first[0].stamp)}) cannot be compared with the "
            "others'. Pass --osf-same-computer if it was written on the bag's computer at the same time, or --keep-clocks if every sensor keeps "
            "the time of day itself (sync pulse with NMEA, PTP). Nothing was written")
    if ends and args.osf_same_computer and osf.arrivals and apart_in_time(osf.arrivals, ends):
        die(f"--osf-same-computer: the scans of {osf_file} reached their computer from {of_span(osf.arrivals)}, the bag's messages came from "
            f"{of_span(ends)}. No common time: they were not recorded together, or the computer's clock was not set, or set in between. Nothing was written")
    if ends and not args.osf_same_computer and osf.stamps:
        others = (min(begins.values()), max(begins.values()) + ends[1] - t0)
        if apart_in_time(osf.stamps, others):
            why = leap(first[0].arrival - first[0].stamp) if first[0].arrival else ""
            die(f"--keep-clocks: the LiDAR's times in {osf_file} go from {of_span(osf.stamps)} ({mode}), the others' from {of_span(others)}. No common "
                f"time{why}. Nothing was written")
    return first, part


def first_look(bag, start):
    """LiDAR recordings, before anything is written: is every topic there with messages that can be used, and do the clocks agree?
    Returns {LiDAR topic: a sweep [ns]} and which part of the .osf is wanted."""
    apart, begins, sweeps, part = {}, {}, {}, None
    for topic in [t for t in (*lidars, *images, *imus) if t != osf_file]:
        got, times, pulls = [], [], []
        for _, msgtype, t_recv, raw in bag.messages([topic], start):
            if args.duration > 0 and t_recv > start + args.duration * 1e9:
                break
            if (msg := decoded(topic, raw, msgtype)) is None:
                continue
            if topic in lidars:
                try:
                    cloud = cloud_of(msg)
                except ScanError as e:
                    die(f"{topic}: a cloud that cannot be read: {e}")
                if not got and (why := field_problem(cloud.dtype, args.intensity_field, args.point_time_zero, args.no_ring)):
                    die(f"{topic}: {why}")
                times.append(times_of(cloud))
            if topic in imus:
                a = msg.linear_acceleration
                pulls.append((a.x ** 2 + a.y ** 2 + a.z ** 2) ** 0.5)
            got.append((t_recv, stamp_ns(msg)))
            if len(got) == LOOK_AT:
                break
        if not got:
            die(f"{topic} has no messages in the selected range")
        if pulls and args.accel_scale <= 0 and abs(np.median(pulls) - 1.0) < 0.2:  # as at the end, but before all is written
            die(f"{topic}: median |a| of the first messages is {np.median(pulls):.3f}: accelerations look like g units; "
                "pass --accel-scale 9.80665 if that is right")
        stamps = [s for _, s in got]
        own = topic not in args.use_receive_time and not (args.receive_time and not any(stamps))
        if own and not any(stamps):
            die(f"{topic}: the header stamps are zero; --use-receive-time {topic} takes the time the messages came")
        if own and len(stamps) >= 5 and len(set(stamps)) == 1:
            die(f"{topic}: the header stamps stand still ({of_day(stamps[0])} for the first {len(stamps)} messages); "
                f"--use-receive-time {topic} takes the time the messages came")
        last = [0] * len(got)
        if topic in lidars:
            steps = [b - a for a, b in zip(stamps, stamps[1:]) if b > a] if own else [b[0] - a[0] for a, b in zip(got, got[1:])]
            sweeps[topic] = float(np.median(steps)) if steps else 1e8  # 10 Hz, when one scan cannot tell
            if topic in lidar_packets:
                sweeps[topic] = packets.of[topic].clouds.sweep_ns  # the sensor's own; a scan that the recording cut has a later stamp
            last = [last_time_ns(t, sweeps[topic]) for t in times]
        apart[topic] = float(np.median([t - s - e for (t, _), s, e in zip(got, stamps, last)])) if own else 0.0
        begins[topic] = stamps[0] if own else got[0][0]
    if osf:
        first, part = look_at_osf(begins)
        sweeps[osf_file], begins[osf_file] = osf.of.sweep_ns, first[0].stamp
        if args.osf_same_computer:
            apart[osf_file] = float(np.median([s.arrival - s.stamp - s.last_ns for s in first]))
    span_ms = (max(apart.values()) - min(apart.values())) * 1e-6 if apart else 0.0
    if span_ms > args.clock_limit_ms and not args.common_clock and not args.keep_clocks:
        die("the streams' clocks differ: " + ", ".join(
            f"{t} starts at {of_day(begins[t])}" + (" (receive time)" if t in args.use_receive_time else "") for t in begins)
            + f". Seen from when the messages came they are {span_ms:.1f} ms apart{leap(span_ms * 1e6)}, more than --clock-limit-ms {args.clock_limit_ms:g}: mscal's "
            "steps do not search that far. Pass --common-clock (own stamps and intervals, each stream moved by one constant) or "
            "--keep-clocks (header stamps as they are). Nothing was written")
    return sweeps, part


def keep_driver_metadata(bag):
    """The Ouster driver sends the sensor's metadata once, as a string on the topic beside the clouds. An .osf holds it."""
    for topic, stream in lidars.items():
        if topic == osf_file:
            with open(os.path.join(mav0, stream, "osf_metadata.json"), "w") as f:
                f.write(osf.metadata())
            continue
        beside = topic.rsplit("/", 1)[0] + "/metadata"
        if bag.topics.get(beside, ("",))[0].endswith("std_msgs/msg/String"):
            for _, msgtype, _, raw in bag.messages([beside]):
                if (msg := decoded(beside, raw, msgtype)) is None:
                    continue
                with open(os.path.join(mav0, stream, "driver_metadata.json"), "w") as f:
                    f.write(msg.data)
                streams[topic]["driver_metadata"] = "driver_metadata.json"
                break


packets = None  # the bag as packet_reader.py sees it, when topics with an Ouster's packets are asked for
try:
    bag = Bag(args.bag, args.damaged) if args.bag else None
    osf = Osf(osf_file, args.damaged, args.ouster_pkgs, args.osf_frame) if osf_file else None
    imu_packets = [t for t in imus if bag.topics.get(t, ("",))[0].endswith(PACKET_TYPE)]
    for t in lidar_packets:
        if t in bag.topics and not bag.topics[t][0].endswith(PACKET_TYPE):
            die(f"{t} is {bag.topics[t][0]}, not an Ouster's packets (PacketMsg); clouds go with --lidar")
    if imu_packets or any(t in bag.topics for t in lidar_packets):
        bag = packets = PacketBag(bag, [t for t in lidar_packets if t in bag.topics], imu_packets, args.ouster_pkgs, args.osf_frame)
        new_form = True
except (BagError, OusterError) as e:
    die(str(e))
read = {}
undecodable = 0
try:
    kinds = {**dict.fromkeys(images, ("camera", ("sensor_msgs/msg/Image", "sensor_msgs/msg/CompressedImage"), "an image")),
             **dict.fromkeys(imus, ("imu", ("sensor_msgs/msg/Imu",), "sensor_msgs/msg/Imu")),
             **dict.fromkeys(lidars, ("lidar", ("sensor_msgs/msg/PointCloud2",), "sensor_msgs/msg/PointCloud2")),
             **{t: ("lidar" if t in lidar_packets else "imu", (PACKET_TYPE,), "an Ouster's packets") for t in (*lidar_packets, *imu_packets)}}
    names = {**images, **imus, **lidars}
    if len(set(names.values())) != len(images) + len(imus) + len(lidars):
        die(f"two topics have the same stream name: {sorted(names.values())}")
    for topic in topics:
        if topic not in bag.topics:
            die(f"topic '{topic}' is not in the bag (has: {', '.join(sorted(bag.topics))})")
        if not bag.topics[topic][0].endswith(kinds[topic][1]):
            die(f"{topic} is {bag.topics[topic][0]}, not {kinds[topic][2]}"
                + ("; an Ouster's packets go with --lidar-packets" if bag.topics[topic][0].endswith(PACKET_TYPE) else ""))
        if lidars and bag.topics[topic][1] == 0:
            die(f"{topic} is in the bag but has no messages")
    t0, sweeps, part = None, {}, None
    if lidars:
        if os.path.exists(mav0):
            die(f"{mav0} exists; choose a new --out")
        t0 = next((t for _, _, t, _ in (packets.bag if packets else bag).messages(topics)), 0) if bag else None  # of a scan: its first packet
        sweeps, part = first_look(bag, (t0 or 0) + int(args.start * 1e9))
        begun = True
    for topic, stream in names.items():
        kind = kinds[topic][0]
        os.makedirs(os.path.join(mav0, stream, "data") if kind == "camera" else os.path.join(mav0, stream), exist_ok=True)
        streams[topic] = {"stream": stream, "kind": kind, "rows": [], "frame_id": "", "zero_stamps": 0, "pairs": [], "prev": None,
                          "back": 0, "repeat": 0, "max_back": 0, "last_ns": [], "raw": []}
        if kind == "camera":
            streams[topic].update({"seen": 0, "encodings": set(), "size": None, "max_value": 0, "written": set(), "stretch": {}})
        elif kind == "lidar":
            streams[topic]["writer"] = LidarWriter(os.path.join(mav0, stream), sweeps[topic], args.intensity_field, args.point_time_zero)
    keep_driver_metadata(bag)
    for topic, msgtype, t_recv, raw in bag.messages(topics) if bag else ():
        read[topic] = read.get(topic, 0) + 1
        if t0 is None:
            t0 = t_recv
        rel = (t_recv - t0) * 1e-9
        if rel < args.start or (args.duration > 0 and rel > args.start + args.duration):
            continue
        s = streams[topic]
        if (msg := decoded(topic, raw, msgtype)) is None:
            undecodable += 1
            continue
        cloud, last_ns = None, 0
        if s["kind"] == "lidar":
            try:
                cloud = cloud_of(msg)
                if cloud.dtype != s.setdefault("dtype", cloud.dtype):
                    raise ScanError("its fields are not those of the first scan")
                last_ns = last_time_ns(times_of(cloud), s["writer"].sweep_ns)
            except ScanError as e:
                s["writer"].unreadable(stamp_ns(msg), str(e))
                s["raw"].append((stamp_ns(msg), t_recv, None))
                continue
        t = stamp_of(topic, msg, t_recv, last_ns)
        if lidars:
            s["raw"].append((stamp_ns(msg), t_recv, None))
        if stamp_ns(msg) == 0:
            s["zero_stamps"] += 1
        if t == 0:
            if s["kind"] == "lidar":
                s["writer"].unreadable(0, "its stamp is zero")
            continue
        s["frame_id"] = msg.header.frame_id
        if s["kind"] == "lidar":
            try:
                faulty = s["writer"].add(t, cloud)
            except ScanError as e:
                die(f"{topic}: {e}")
            if not faulty:
                s["pairs"].append((t_recv, t))
                s["last_ns"].append(last_ns)
                s["raw"][-1] = (*s["raw"][-1][:2], t)
            continue
        s["pairs"].append((t_recv, t))
        if s["prev"] is not None and t <= s["prev"]:
            if t == s["prev"]:
                s["repeat"] += 1
            else:
                s["back"] += 1
                s["max_back"] = max(s["max_back"], s["prev"] - t)
            if lidars and not args.allow_nonmonotonic:  # not after the whole of a large bag
                die(f"{topic}: {rel:.3f} s after the start the header stamp {'goes back' if t < s['prev'] else 'repeats'}: the stamp clock was "
                    f"stepped, reset or stood still. Pass --use-receive-time {topic} to take the time the messages came, --allow-nonmonotonic to "
                    f"sort the stamps and drop repeats, or convert another part (--start, --duration)")
        s["prev"] = t
        if s["kind"] == "camera":
            s["seen"] += 1
            if (s["seen"] - 1) % max(1, args.every):
                continue
            img, enc = decode_image(msg, msgtype)
            s["encodings"].add(enc)
            if len(s["encodings"]) > 1:
                die(f"{topic}: the image encoding changes within the window ({', '.join(sorted(s['encodings']))})")
            s["size"] = (img.shape[1], img.shape[0])
            if img.dtype == np.uint16:  # how many bits the sensor actually filled (ROS states only the container)
                s["max_value"] = max(s["max_value"], int(img.max()))
            if topic in stretched:
                if enc != "mono16":
                    die(f"--stretch {topic}: the stream is {enc}; only mono16 is stretched")
                img, *ends = stretch(img)
            name = f"{t}.png"
            if not lidars or t not in s["written"]:  # a repeated stamp does not take the place of the picture before it
                cv2.imwrite(os.path.join(mav0, s["stream"], "data", name), img)
                s["written"].add(t)
                if topic in stretched:  # those of the picture that is on the disk
                    s["stretch"][t] = ends
            s["rows"].append((t, name))
        else:
            w, a = msg.angular_velocity, msg.linear_acceleration
            s["rows"].append((t, w.x, w.y, w.z, a.x, a.y, a.z))
        if lidars:
            s["raw"][-1] = (*s["raw"][-1][:2], t)
    if osf:
        s, w = streams[osf_file], streams[osf_file]["writer"]
        s["frame_id"] = args.osf_frame
        for scan in osf.scans(part):
            t0 = t0 or scan.arrival or scan.stamp
            s["raw"].append((scan.stamp, scan.arrival, None))
            if scan.cloud is None or not scan.stamp or scan.cloud.dtype != osf.of.dtype:
                w.unreadable(scan.stamp, scan.why or ("its fields are not those of the first scan" if scan.stamp else "its stamp is zero"))
                continue
            try:
                faulty = w.add(scan.stamp, scan.cloud)
            except ScanError as e:
                die(f"{osf_file}: {e}")
            if not faulty:
                s["pairs"].append((scan.arrival, scan.stamp))
                s["last_ns"].append(scan.last_ns)
                s["raw"][-1] = (scan.stamp, scan.arrival, scan.stamp)
except (BagError, OusterError) as e:
    die(str(e))
finally:
    if bag:
        bag.close()
damage = bag.finished(read) if bag else None


def rename_images(folder, rows, shift):
    """Pictures are named by their time: those that move onto the name of another go first."""
    for t, name in sorted(set(rows), reverse=shift > 0):  # a repeated stamp has one file
        os.rename(os.path.join(folder, name), os.path.join(folder, f"{t + shift}.png"))
    return [(t + shift, f"{t + shift}.png") for t, _ in rows]


def stamp_report(topic, s):
    """Header stamp minus bag receive time, drift and gaps of one stream (all messages in the window)."""
    came = topic != osf_file or all(p[0] for p in s["pairs"])  # an .osf of an older program does not say when its scans came (0)
    recv = np.array([p[0] if came else p[1] for p in s["pairs"]], np.int64)
    off_ms = np.array([p[1] - p[0] for p in s["pairs"]], np.float64) * 1e-6
    rep = {"backwards": s["back"], "repeated": s["repeat"], "largest_backwards_step_ms": round(s["max_back"] * 1e-6, 3),
           "stamp_minus_receive_ms": {"median": round(float(np.median(off_ms)), 3),
                                      "p5": round(float(np.percentile(off_ms, 5)), 3),
                                      "p95": round(float(np.percentile(off_ms, 95)), 3)} if came else None,
           "drift_ppm": None}
    span_s = (recv.max() - recv.min()) * 1e-9
    if span_s >= 1.0 and came:  # ms per s of receive time = 1e3 ppm
        rep["drift_ppm"] = round(float(np.polyfit((recv - recv.min()) * 1e-9, off_ms, 1)[0]) * 1e3, 2)
    st = np.unique([p[1] for p in s["pairs"]])
    if len(st) > 2:
        dt = np.diff(st)
        med = float(np.median(dt))
        rep["gaps_over_3_periods"] = int(np.sum(dt > 3 * med))
        rep["largest_gap_ms"] = round(float(dt.max()) * 1e-6, 3)
    rep["span_s"] = round(span_s, 3)
    return rep


def ways(topic, s):
    """How long each message was on its way [ns], with the time it came; whole ns: a double cannot hold the time of day in ns."""
    return [(r, r - t - last) for (r, t), last in zip(s["pairs"], s["last_ns"] or itertools.repeat(0)) if r or topic != osf_file]


def middle_of(came):
    return int(np.sort(np.array([w for _, w in came], np.int64))[len(came) // 2]) if came else 0


summary = {}
clocks = {}
# The LiDAR and the IMU of one Ouster have one clock: a constant of its own for each would part them by how long their packets took.
same_clock = {t: next((n for n in lidar_packets if beside(n) == beside(t)), None) for t in imu_packets}
for topic, s in streams.items():
    if not lidars:
        break
    received = topic in args.use_receive_time or (s["zero_stamps"] > 0 and args.receive_time)
    if not s["pairs"]:
        die(f"{topic}: none of its {len(s['raw'])} messages can be used" + (
            f"; the first: {s['writer'].faulty[0]['why']}" if s["kind"] == "lidar" and s["writer"].faulty else ""))
    came = ways(topic, s)
    way = np.array([w for _, w in came], np.int64)
    if args.common_clock and not came:
        die(f"{topic}: none of its scans says when it reached the computer: --common-clock is not possible")
    middle = middle_of(came)
    shift = middle if args.common_clock and not received else 0
    if shift and same_clock.get(topic) and streams[same_clock[topic]]["pairs"] and same_clock[topic] not in args.use_receive_time:
        shift = middle_of(ways(same_clock[topic], streams[same_clock[topic]]))
    clocks[s["stream"]] = {"stamps": "receive time" if received else "sensor time of the first column" if topic == osf_file or topic in lidar_packets else
                           "sensor time" if topic in imu_packets else "header.stamp",
                           "first_header_stamp_ns": s["raw"][0][0], "constant_ns": shift,
                           "receive_minus_stamp_ms": {k: round(float(np.percentile(way, q)) * 1e-6, 3) for k, q in (("p5", 5), ("median", 50), ("p95", 95))}
                           if came else None}
    # A clock that jumps ahead (a GNSS fix, a sync pulse) does not go back or repeat: seen from when the messages came it is elsewhere.
    # Some may stand alone: a message can be late as well.
    off = np.flatnonzero(np.abs(way - middle) > args.clock_limit_ms * 1e6)
    clocks[s["stream"]]["off_by_more_than_limit"] = {
        "messages": len(off), "first_after_s": round((came[off[0]][0] - t0) * 1e-9, 3) if len(off) else None,
        "largest_ms": round(float(np.abs(way - middle).max()) * 1e-6, 3)} if came else None
    if s["kind"] == "lidar":
        s["rows"] = [(t,) for t in s["writer"].finish(shift)]
    elif s["kind"] == "camera":
        s["rows"] = rename_images(os.path.join(mav0, s["stream"], "data"), s["rows"], shift)
    else:
        s["rows"] = [(r[0] + shift, *r[1:]) for r in s["rows"]]
    s["pairs"] = [(r, t + shift) for r, t in s["pairs"]]
    with open(os.path.join(mav0, s["stream"], "stamps.csv"), "w") as f:
        f.write(("#header stamp" if topic != osf_file and topic not in lidar_packets else "#sensor time of the first column (0: not known)")
                + " [ns],receive time [ns],timestamp in data.csv [ns] (empty: not there)\n")
        there = set()
        for header, t_recv, t in s["raw"]:
            t = None if t in there else t  # a repeat, dropped
            there.add(t)
            f.write(f"{header},{t_recv},{'' if t is None else t + shift}\n")
if osf and not (args.osf_same_computer and args.keep_clocks):  # known for sure only now
    spans = {topic: (min(r[0] for r in s["rows"]), max(r[0] for r in s["rows"])) for topic, s in streams.items() if s["rows"]}
    for topic, span in spans.items():
        if apart_in_time(spans[osf_file], span):
            die(f"{osf_file} and {topic} have no common time: {of_span(spans[osf_file])} and {of_span(span)}")
for topic, s in streams.items():
    if not s["rows"]:
        why = f" ({s['zero_stamps']} messages with zero header stamps; --receive-time uses the bag time)" if s["zero_stamps"] else ""
        die(f"no messages of {topic} in the selected range{why}")
    stamps = stamp_report(topic, s)
    if (s["back"] or s["repeat"]) and not args.allow_nonmonotonic:
        die(f"{topic}: header stamps go backwards {s['back']} times (largest step {stamps['largest_backwards_step_ms']} ms) "
            f"and repeat {s['repeat']} times in bag order: the stamp clock was stepped or reset (e.g. a host clock "
            "step, or device time before a GNSS fix); pass --allow-nonmonotonic to sort them and drop repeats")
    s["rows"].sort(key=lambda r: r[0])
    s["rows"] = [r for i, r in enumerate(s["rows"]) if i == 0 or r[0] != s["rows"][i - 1][0]]
    ts = [r[0] for r in s["rows"]]
    d = os.path.join(mav0, s["stream"])
    info = {"topic": topic, "stream": s["stream"], "messages": len(ts), "first_ns": ts[0], "last_ns": ts[-1],
            "rate_hz": round(rate(ts), 3), "frame_id": s["frame_id"],
            "time": "bag receive time (header stamps zero)" if s["zero_stamps"] and args.receive_time else "header.stamp",
            "stamps": stamps, "kind": s["kind"]}
    if packets and topic in packets.of:
        info["ouster_packets"], info["time"] = packets.about(topic), "sensor time"
    if lidars:
        c = clocks[s["stream"]]
        info["time"] = c["stamps"] + (f" + {c['constant_ns']} ns (--common-clock)" if c["constant_ns"] else "")
        c["drift_ppm"] = stamps["drift_ppm"]
    if s["kind"] == "lidar":
        info.update(s["writer"].info())
        if s.get("driver_metadata"):
            info["driver_metadata"] = s["driver_metadata"]
        if topic == osf_file or topic in lidar_packets:
            info["point_time"] = "of the column it was measured in (uint32 ns from the stamp)"
            if args.intensity_field == "intensity":
                info["intensity"] = "the sensor's signal"
        if topic == osf_file:
            info.update({"topic": None, "osf": osf.about()})
        with open(os.path.join(d, "sensor.yaml"), "w") as f:
            source = topic if topic != osf_file else os.path.basename(topic)
            f.write(f"sensor_type: lidar\nrate_hz: {info['rate_hz']}\ncomment: \"{source} frame_id {s['frame_id']}, {info['rows']} rows x "
                    f"{info['columns']} columns; point time: {info['point_time']}; ring: {info['ring']}; intensity: {info['intensity']}\"\n")
    elif s["kind"] == "camera":
        with open(os.path.join(d, "data.csv"), "w") as f:
            f.write("#timestamp [ns],filename\n")
            for t, name in s["rows"]:
                f.write(f"{t},{name}\n")
        info["encodings"] = sorted(s["encodings"])
        info["resolution"] = list(s["size"])
        enc = info["encodings"][0]
        raw = enc in BAYER and not args.debayer
        # What the stored pixels are; compressed images say so themselves.
        fmt = "" if enc.startswith("compressed") else enc if raw or enc in ("mono8", "mono16") else "bgr8"
        if enc in BAYER and enc.endswith("16") and not raw:
            fmt = ""  # 16-bit colour PNG
        # ROS names the container of a 16-bit stream, not the bits the sensor filled, and mscal scales a stored
        # value to 8 bit by the stated depth: a 12-bit stream called mono16 would be read 16x too dark. Say what
        # was measured, and refuse to guess when the values fit in fewer bits.
        if topic in stretched:
            fmt = "mono8"
            info["max_stored_value"] = s["max_value"]
            info["stretch"] = "each picture by its own straight line, see stretch.csv; the PNGs are not the stored values"
            with open(os.path.join(d, "stretch.csv"), "w") as f:
                f.write("#timestamp [ns],stored value at 0,stored value at 255\n")
                f.writelines(f"{t},{s['stretch'][t][0]:.2f},{s['stretch'][t][1]:.2f}\n" for t, _ in s["rows"])
        elif fmt.endswith("16"):
            top = s["max_value"]
            info["max_stored_value"] = top
            declared = bits_of.get(topic)
            if declared:
                fmt = fmt[:-2] + str(declared)
                info["bits_source"] = f"--bits {topic}={declared}"
                if top > (1 << declared) - 1:
                    die(f"{topic}: --bits {declared} was given, but a stored value reaches {top} "
                        f"(more than {(1 << declared) - 1}): the stream is not {declared}-bit")
            elif top <= 4095:
                limit = 1023 if top <= 1023 else 4095
                guess = 10 if limit == 1023 else 12
                die(f"{topic}: encoding {enc} is a 16-bit container, but no stored value exceeds {limit}, so the "
                    f"sensor probably filled {guess} bits, not 16. mscal scales a stored value to 8 bit by the "
                    f"stated depth, so guessing wrong makes every image {1 << (16 - guess)}x too dark or too bright. "
                    f"Re-run with --bits {topic}={guess} (or ={16} if the stream really is 16-bit but dark).")
            else:
                info["bits_source"] = "no stored value fits in 12 bits"
        info["pixel_format"] = fmt
        with open(os.path.join(d, "sensor.yaml"), "w") as f:
            f.write(f"sensor_type: camera\nrate_hz: {info['rate_hz']}\nresolution: [{s['size'][0]}, {s['size'][1]}]\n"
                    + (f"pixel_format: {fmt}\n" if fmt else "") +
                    f"comment: '{topic} frame_id {s['frame_id']}, encoding {','.join(info['encodings'])}'\n")
    else:
        acc = np.array([r[4:7] for r in s["rows"]], float)
        scale = args.accel_scale if args.accel_scale > 0 else 1.0
        head = np.linalg.norm(acc[: min(len(acc), 400)], axis=1)
        median = float(np.median(head)) * scale
        info["accel_median_norm_start_m_s2"] = round(median, 4)
        info["accel_scale_applied"] = scale
        if abs(median - 1.0) < 0.2:
            die(f"{topic}: median |a| at the start is {median:.3f}: accelerations look like g units; "
                "pass --accel-scale 9.80665 if that is right")
        if abs(median - 9.81) > 1.0:
            info["accel_note"] = f"median |a| at the start is {median:.2f} m/s^2 (not ~9.81): the start is not static, or units/scale differ"
        with open(os.path.join(d, "data.csv"), "w") as f:
            f.write("#timestamp [ns],w_RS_S_x [rad s^-1],w_RS_S_y [rad s^-1],w_RS_S_z [rad s^-1],"
                    "a_RS_S_x [m s^-2],a_RS_S_y [m s^-2],a_RS_S_z [m s^-2]\n")
            for r in s["rows"]:
                f.write("%d,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g\n" % (r[0], r[1], r[2], r[3], r[4] * scale, r[5] * scale, r[6] * scale))
        with open(os.path.join(d, "sensor.yaml"), "w") as f:
            f.write(f"sensor_type: imu\nrate_hz: {info['rate_hz']}\ncomment: '{topic} frame_id {s['frame_id']}'\n")
    summary[s["stream"]] = info

warnings = []
for name, info in summary.items():
    st = info["stamps"]
    if st["backwards"] or st["repeated"]:
        warnings.append(f"{name}: stamps went backwards {st['backwards']} times and repeated {st['repeated']} times "
                        "(sorted, repeats dropped: --allow-nonmonotonic)")
    if st.get("gaps_over_3_periods"):
        warnings.append(f"{name}: {st['gaps_over_3_periods']} gaps over 3 nominal periods (largest {st['largest_gap_ms']} ms)")
for topic, s in streams.items():
    if s["kind"] != "lidar":
        continue
    name, w = s["stream"], s["writer"]
    if w.faulty:
        first = w.faulty[0]
        warnings.append(f"{name}: {len(w.faulty)} of {w.received} scans are faulty and not in data.csv (kept in points/ as recorded where they "
                        f"could be read); the first: message {first['message']}, {first['why']}")
    if w.incomplete:
        warnings.append(f"{name}: {len(w.incomplete)} scans lack more than a tenth of their columns, the first: message "
                        f"{w.incomplete[0]['message']} ({w.incomplete[0]['missing_share']:.0%}); they are in data.csv")
    if w.points and w.brightest == 0 and args.intensity_field != "none":
        warnings.append(f"{name}: field {args.intensity_field} is 0 for every point. The Ouster driver writes that for a profile without signal "
                        "(RNG15_RFL8_NIR8); --intensity-field reflectivity takes the reflectivity instead")
    if len(w.sizes) > 1:
        warnings.append(f"{name}: scans of different sizes: {', '.join(f'{n} of {r} x {c}' for (r, c), n in w.sizes.items())}")
    if args.point_time_zero and summary[name]["point_time"].startswith("none"):
        warnings.append(f"{name}: the points have no time (--point-time-zero): the motion during a scan is not corrected")
    if args.no_ring and summary[name]["ring"].startswith("none"):
        warnings.append(f"{name}: the points have no ring (--no-ring)")
    if args.intensity_field != "intensity":
        warnings.append(f"{name}: the intensity is {summary[name]['intensity']} (--intensity-field)")
    if topic == osf_file:
        for told, text in ((osf.reasons, f"read from a damaged .osf (--damaged): {'; '.join(osf.reasons)}"),
                           (osf.of.outside, f"{osf.of.outside} returns are in columns that are not marked valid; they have no time and are left out"),
                           (osf.poses, "the file has poses: a SLAM program wrote it, not the sensor's recording. They are not used, and such a program may "
                            "have taken points out"),
                           (osf.of.mounted, "the file has a mounting (sensor_to_body). It is not applied; it is in sequence.json"),
                           ("range2" in osf.of.dtype.names, "a second return per place is only in points/ (range2 and what belongs to it)"),
                           (osf.notes, "; ".join(osf.notes))):
            if told:
                warnings.append(f"{name}: {text}")
for topic, o in (packets.of if packets else {}).items():
    if topic not in streams:
        continue
    name = streams[topic]["stream"]
    for told, text in ((o.wrong, f"{o.wrong} packets do not have the size that the sensor's description gives; they are left out"),
                       (o.restarts, "the sensor was started again within the recording"),
                       (o.clouds and o.clouds.outside, "returns in columns that are not marked valid have no time and are left out"),
                       (o.clouds and o.clouds.mounted, "the sensor's description has a mounting (sensor_to_body). It is not applied; it is in sequence.json"),
                       (o.clouds and o.clouds.dtype and "range2" in o.clouds.dtype.names,
                        "a second return per place is only in points/ (range2 and what belongs to it)")):
        if told:
            warnings.append(f"{name}: {text}")
if lidars:
    for name, c in clocks.items():
        off = c["off_by_more_than_limit"]
        if off and off["messages"]:
            warnings.append(f"{name}: {off['messages']} messages have a stamp more than {args.clock_limit_ms:g} ms away from where the others are, seen from "
                            f"when they came (up to {off['largest_ms']:.1f} ms, the first {off['first_after_s']} s after the start): single ones came "
                            "late; many in a row mean that the clock jumped, and one constant cannot serve both sides. Convert the parts one by "
                            "one (--start, --duration)")
        if c["stamps"] == "receive time":
            warnings.append(f"{name}: timed by when the messages came (--use-receive-time), not by the sensor")
    if args.common_clock:
        warnings.append("the streams were brought onto one clock (--common-clock), each moved by one constant: "
                        + ", ".join(f"{n} {c['constant_ns'] * 1e-9:.6f} s" for n, c in clocks.items())
                        + ". How long the messages were on their way is still in the times")
    elif args.keep_clocks:
        warnings.append("header stamps were kept although the streams' clocks may differ (--keep-clocks)")
    if args.osf_same_computer:
        warnings.append("that the .osf was written on the bag's computer at the same time is the user's word (--osf-same-computer)")
    elif osf and topics and (way := clocks[lidars[osf_file]]["receive_minus_stamp_ms"]) and abs(way["median"]) > args.clock_limit_ms:
        warnings.append(f"{lidars[osf_file]}: its clock is {-way['median'] * 1e-3:+.3f} s from that of the computer that wrote the .osf"
                        f"{leap(way['median'] * 1e6)}. Kept as it is (--keep-clocks)")
    # As for camera and IMU below: a drift between two clocks moves their offset during the recording.
    for n in lidars.values():
        for m, i in summary.items():
            a, b = summary[n]["stamps"], i["stamps"]
            if osf and n == lidars[osf_file] and not args.osf_same_computer:
                continue  # each drift is against another computer's clock
            if m not in lidars.values() and a["drift_ppm"] is not None and b["drift_ppm"] is not None:
                halves_ms = abs(a["drift_ppm"] - b["drift_ppm"]) * 1e-6 * min(a["span_s"], b["span_s"]) / 2 * 1e3
                if halves_ms > 5.0:
                    warnings.append(f"{n} vs {m}: relative drift {a['drift_ppm'] - b['drift_ppm']:.1f} ppm moves the offset by {halves_ms:.1f} ms "
                                    "between the halves (LiDAR-IMU allows 5 ms)")
if damage is not None:
    damage["undecodable_messages"] = undecodable
    lost = damage["missing_messages"]
    warnings.append("read from a damaged bag (--damaged): " + "; ".join(damage["reasons"] or ["nothing was found wrong"]) + ". Read: "
                    + "; ".join(damage["read_up_to"]) + ". Missing messages: "
                    + (", ".join(f"{t} {n}" for t, n in lost.items()) if lost else "not known")
                    + (f"; {undecodable} could not be decoded" if undecodable else ""))
cams = [n for n, i in summary.items() if i["kind"] == "camera"]
imu_streams = [n for n, i in summary.items() if i["kind"] == "imu"]
for c in cams:
    for m in imu_streams:
        a, b = summary[c]["stamps"], summary[m]["stamps"]
        d = a["stamp_minus_receive_ms"]["median"] - b["stamp_minus_receive_ms"]["median"]
        if abs(d) >= 50.0:
            warnings.append(f"{c} vs {m}: median stamp-minus-receive offsets differ by {d:.1f} ms (rough, includes "
                            "transport latency); camera-IMU searches a constant shift within max_shift_s (default "
                            "100 ms): the stamps are probably on different clocks (docs/timing.md)")
        if a["drift_ppm"] is not None and b["drift_ppm"] is not None:
            halves_ms = abs(a["drift_ppm"] - b["drift_ppm"]) * 1e-6 * min(a["span_s"], b["span_s"]) / 2 * 1e3
            if halves_ms > 5.0:
                warnings.append(f"{c} vs {m}: relative drift {a['drift_ppm'] - b['drift_ppm']:.1f} ppm moves the offset by "
                                f"{halves_ms:.1f} ms between the halves (segment_timeshift_diff allows 5 ms)")
for info in summary.values():
    del info["kind"]
    if info["stamps"]["stamp_minus_receive_ms"] is None:
        info["intervals"] = info.pop("stamps")

sequence = {"converter": CONVERTER, "bag": os.path.abspath(args.bag) if bag else None, "bag_metadata_sha256": bag.metadata_sha256 if bag else None,
            "window": {"start_s": args.start, "duration_s": args.duration}, "image_every": args.every,
            "streams": summary, "warnings": warnings, "seconds": round(time.time() - t_wall, 1)}
if new_form:
    sequence = {"schema": SCHEMA_PACKETS if packets else SCHEMA_OSF if osf else SCHEMA, **sequence, "damaged": damage}
if lidars:
    sequence["clock"] = {"mode": "common clock" if args.common_clock else "header stamps, kept apart" if args.keep_clocks else "header stamps",
                         "limit_ms": args.clock_limit_ms, "streams": clocks,
                         "note": "receive_minus_stamp_ms is after a LiDAR scan's last column, before the constant; the driver's timestamp_mode "
                                 "is not in the clouds"}
    sequence["choices"] = {"point_time_zero": args.point_time_zero, "no_ring": args.no_ring, "intensity_field": args.intensity_field,
                           "use_receive_time": args.use_receive_time, "damaged": args.damaged}
    if osf:
        sequence["choices"]["osf_same_computer"] = args.osf_same_computer
    if osf or packets:
        sequence["choices"]["osf_frame"] = args.osf_frame
os.makedirs(args.out, exist_ok=True)
with open(os.path.join(args.out, "sequence.json"), "w") as f:
    json.dump(sequence, f, indent=1)
for name, info in summary.items():
    print(f"{name}: {info['messages']} messages, {info['rate_hz']} Hz, {info['time']}"
          + (f", {info.get('accel_note')}" if info.get("accel_note") else "")
          + (f", stamp-receive {info['stamps']['stamp_minus_receive_ms']['median']} ms" if "stamps" in info else "")
          + (f", points in {args.osf_frame}" if "osf" in info or info.get("ouster_packets", {}).get("points_in_frame") else ""))
for w in warnings:
    print("warning: " + w)
