"""Offline conversion of a ROS 2 bag (rosbag2: sqlite3 or mcap) with camera images and IMU messages into
mscal's EuRoC-ASL layout, e.g. the rig's recordings of /basler/image_raw and /openrtk330/imu/data_raw.
Development tool, not part of mscal; needs the `rosbags` package (pip) and python3 OpenCV + numpy.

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

usage: python3 -I scripts/convert/rosbag2_camera_imu.py --pkgs <dir with rosbags> --bag <bag dir> --out <dir>
         --image /basler/image_raw=cam0 --imu /openrtk330/imu/data_raw=imu0
         [--start 10] [--duration 60] [--every 1] [--accel-scale 1] [--receive-time] [--allow-nonmonotonic]
"""
import argparse
import hashlib
import json
import os
import sys
import time

CONVERTER = "rosbag2_camera_imu 1.4"

ap = argparse.ArgumentParser()
ap.add_argument("--pkgs", help="directory with the rosbags package (prepended to sys.path)")
ap.add_argument("--allow-nonmonotonic", action="store_true",
                help="sort stamps that go backwards and drop repeated stamps instead of refusing the stream")
ap.add_argument("--bag", required=True, help="rosbag2 directory (with metadata.yaml)")
ap.add_argument("--out", required=True)
ap.add_argument("--image", action="append", default=[], help="topic=stream (sensor_msgs/Image or CompressedImage)")
ap.add_argument("--imu", action="append", default=[], help="topic=stream (sensor_msgs/Imu)")
ap.add_argument("--start", type=float, default=0.0, help="seconds after the first message")
ap.add_argument("--duration", type=float, default=0.0, help="seconds (0 = to the end)")
ap.add_argument("--every", type=int, default=1, help="keep every n-th image")
ap.add_argument("--debayer", action="store_true", help="write Bayer images demosaiced to BGR instead of the raw mosaic")
ap.add_argument("--bits", action="append", default=[],
                help="topic=10|12|16: significant bits of a 16-bit image stream (ROS states only the container)")
ap.add_argument("--accel-scale", type=float, default=0.0, help="multiply accelerations (e.g. 9.80665 for g units)")
ap.add_argument("--receive-time", action="store_true", help="use the bag receive time when header stamps are zero")
args = ap.parse_args()
if args.pkgs:
    sys.path.append(args.pkgs)  # after the system packages (their numpy matches python3-opencv)

import cv2  # noqa: E402
import numpy as np  # noqa: E402
from rosbags.rosbag2 import Reader  # noqa: E402
from rosbags.typesys import Stores, get_typestore  # noqa: E402


def die(msg):
    sys.stderr.write("error: " + msg + "\n")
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


images, imus = mapping(args.image, "image"), mapping(args.imu, "imu")
bits_of = {}
for t, b in mapping(args.bits, "bits").items():
    if b not in ("10", "12", "16"):
        die(f"--bits {t}={b}: the significant bits of a 16-bit stream must be 10, 12 or 16")
    bits_of[t] = int(b)
if set(bits_of) - set(images):
    die(f"--bits names topics that are not --image topics: {sorted(set(bits_of) - set(images))}")
if not images and not imus:
    die("nothing to convert: give --image and/or --imu")
meta = os.path.join(args.bag, "metadata.yaml")
if not os.path.exists(meta):
    die(f"'{args.bag}' is not a rosbag2 directory (no metadata.yaml)")
with open(meta, "rb") as f:
    meta_sha = hashlib.sha256(f.read()).hexdigest()
typestore = get_typestore(Stores.ROS2_HUMBLE)
mav0 = os.path.join(args.out, "mav0")
streams = {}
t_wall = time.time()

with Reader(args.bag) as reader:
    by_topic = {c.topic: c for c in reader.connections}
    for topic in list(images) + list(imus):
        if topic not in by_topic:
            die(f"topic '{topic}' is not in the bag (has: {', '.join(sorted(by_topic))})")
    for topic, stream in images.items():
        if not by_topic[topic].msgtype.endswith(("sensor_msgs/msg/Image", "sensor_msgs/msg/CompressedImage")):
            die(f"{topic} is {by_topic[topic].msgtype}, not an image")
        os.makedirs(os.path.join(mav0, stream, "data"), exist_ok=True)
        streams[topic] = {"stream": stream, "kind": "camera", "rows": [], "seen": 0, "encodings": set(), "frame_id": "",
                          "zero_stamps": 0, "size": None, "pairs": [], "prev": None, "back": 0, "repeat": 0, "max_back": 0,
                          "max_value": 0}
    for topic, stream in imus.items():
        if not by_topic[topic].msgtype.endswith("sensor_msgs/msg/Imu"):
            die(f"{topic} is {by_topic[topic].msgtype}, not sensor_msgs/msg/Imu")
        os.makedirs(os.path.join(mav0, stream), exist_ok=True)
        streams[topic] = {"stream": stream, "kind": "imu", "rows": [], "frame_id": "", "zero_stamps": 0,
                          "pairs": [], "prev": None, "back": 0, "repeat": 0, "max_back": 0}
    conns = [by_topic[t] for t in streams]
    t0 = None
    for conn, t_recv, raw in reader.messages(connections=conns):
        if t0 is None:
            t0 = t_recv
        rel = (t_recv - t0) * 1e-9
        if rel < args.start or (args.duration > 0 and rel > args.start + args.duration):
            continue
        s = streams[conn.topic]
        msg = typestore.deserialize_cdr(raw, conn.msgtype)
        t = stamp_ns(msg)
        if t == 0:
            s["zero_stamps"] += 1
            if not args.receive_time:
                continue
            t = t_recv
        s["frame_id"] = msg.header.frame_id
        s["pairs"].append((t_recv, t))
        if s["prev"] is not None and t <= s["prev"]:
            if t == s["prev"]:
                s["repeat"] += 1
            else:
                s["back"] += 1
                s["max_back"] = max(s["max_back"], s["prev"] - t)
        s["prev"] = t
        if s["kind"] == "camera":
            s["seen"] += 1
            if (s["seen"] - 1) % max(1, args.every):
                continue
            img, enc = decode_image(msg, conn.msgtype)
            s["encodings"].add(enc)
            if len(s["encodings"]) > 1:
                die(f"{conn.topic}: the image encoding changes within the window ({', '.join(sorted(s['encodings']))})")
            s["size"] = (img.shape[1], img.shape[0])
            if img.dtype == np.uint16:  # how many bits the sensor actually filled (ROS states only the container)
                s["max_value"] = max(s["max_value"], int(img.max()))
            name = f"{t}.png"
            cv2.imwrite(os.path.join(mav0, s["stream"], "data", name), img)
            s["rows"].append((t, name))
        else:
            w, a = msg.angular_velocity, msg.linear_acceleration
            s["rows"].append((t, w.x, w.y, w.z, a.x, a.y, a.z))



def stamp_report(s):
    """Header stamp minus bag receive time, drift and gaps of one stream (all messages in the window)."""
    recv = np.array([p[0] for p in s["pairs"]], np.int64)
    off_ms = np.array([p[1] - p[0] for p in s["pairs"]], np.float64) * 1e-6
    rep = {"backwards": s["back"], "repeated": s["repeat"], "largest_backwards_step_ms": round(s["max_back"] * 1e-6, 3),
           "stamp_minus_receive_ms": {"median": round(float(np.median(off_ms)), 3),
                                      "p5": round(float(np.percentile(off_ms, 5)), 3),
                                      "p95": round(float(np.percentile(off_ms, 95)), 3)},
           "drift_ppm": None}
    span_s = (recv.max() - recv.min()) * 1e-9
    if span_s >= 1.0:  # ms per s of receive time = 1e3 ppm
        rep["drift_ppm"] = round(float(np.polyfit((recv - recv.min()) * 1e-9, off_ms, 1)[0]) * 1e3, 2)
    st = np.unique([p[1] for p in s["pairs"]])
    if len(st) > 2:
        dt = np.diff(st)
        med = float(np.median(dt))
        rep["gaps_over_3_periods"] = int(np.sum(dt > 3 * med))
        rep["largest_gap_ms"] = round(float(dt.max()) * 1e-6, 3)
    rep["span_s"] = round(span_s, 3)
    return rep


summary = {}
for topic, s in streams.items():
    if not s["rows"]:
        why = f" ({s['zero_stamps']} messages with zero header stamps; --receive-time uses the bag time)" if s["zero_stamps"] else ""
        die(f"no messages of {topic} in the selected range{why}")
    stamps = stamp_report(s)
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
    if s["kind"] == "camera":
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
        if fmt.endswith("16"):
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

os.makedirs(args.out, exist_ok=True)
with open(os.path.join(args.out, "sequence.json"), "w") as f:
    json.dump({"converter": CONVERTER, "bag": os.path.abspath(args.bag), "bag_metadata_sha256": meta_sha,
               "window": {"start_s": args.start, "duration_s": args.duration}, "image_every": args.every,
               "streams": summary, "warnings": warnings, "seconds": round(time.time() - t_wall, 1)}, f, indent=1)
for name, info in summary.items():
    print(f"{name}: {info['messages']} messages, {info['rate_hz']} Hz, {info['time']}"
          + (f", {info.get('accel_note')}" if info.get("accel_note") else "")
          + f", stamp-receive {info['stamps']['stamp_minus_receive_ms']['median']} ms")
for w in warnings:
    print("warning: " + w)
