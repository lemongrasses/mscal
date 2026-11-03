"""Survey of a (large) ROS 2 bag before conversion: what each time window of the recording offers for calibration,
so that only suitable windows are converted (scripts/convert/rosbag2_camera_imu.py --start/--duration).
Development tool, not part of mscal; needs the `rosbags` package (pip) and numpy. Reads only the IMU messages and
the image timestamps: for sqlite3 bags (the rig records with `-s sqlite3`) the image receive time comes from the
messages table and the header stamp from the first 12 bytes of each message, so the image data is not read;
other storage (mcap) is read through rosbags (slower, the whole bag).

Per window (default 10 s, bag receive time from the first camera/IMU message):
  - IMU: RMS angular rate per axis; rotation excitation = sqrt of the smallest eigenvalue of E[w w^T]; static
    (|w| RMS below 0.02 rad/s and |a| std below 0.05 m/s^2);
  - camera: frames, header stamp minus receive time.
Summary: duration, rates, stamp-minus-receive per stream (median, drift), the longest static stretch against
the IMU-noise duration check, and camera-IMU candidate segments (consecutive windows whose excitation reaches the
threshold and that have frames) with the converter command for each.

The excitation here is over every IMU sample of the window. The camera-IMU check counts only the frames with the
target in view (and averages the gyro between frames): a window below the threshold cannot pass, one above it
still needs the target in view -> convert it and look at it with `mscal review camera-imu`. Thresholds are
mscal's defaults (rotational_excitation 0.2 rad/s, duration_s 7200 s); pass the task's values if they differ.

usage: python3 -I scripts/convert/rosbag2_survey.py --pkgs <dir with rosbags> --bag <bag dir>
         --image /basler/image_raw --imu /openrtk330/imu/data_raw [--window 10] [--excitation 0.2]
         [--imu-noise-duration 7200] [--min-segment 20] [--json out.json]
"""
import argparse
import glob
import json
import os
import sqlite3
import struct
import sys

SURVEY = "rosbag2_survey 1.0"

ap = argparse.ArgumentParser()
ap.add_argument("--pkgs", help="directory with the rosbags package (prepended to sys.path)")
ap.add_argument("--bag", required=True)
ap.add_argument("--image", required=True, help="image topic")
ap.add_argument("--imu", required=True, help="sensor_msgs/Imu topic")
ap.add_argument("--window", type=float, default=10.0, help="window length [s]")
ap.add_argument("--excitation", type=float, default=0.2, help="camera-IMU rotational_excitation threshold [rad/s]")
ap.add_argument("--imu-noise-duration", type=float, default=7200.0, help="IMU-noise duration_s threshold [s]")
ap.add_argument("--min-segment", type=float, default=20.0, help="shortest camera-IMU candidate segment [s]")
ap.add_argument("--json", help="write the full survey as JSON")
args = ap.parse_args()
if args.pkgs:
    sys.path.insert(0, args.pkgs)
import numpy as np  # noqa: E402
from rosbags.typesys import Stores, get_typestore  # noqa: E402


def die(msg):
    sys.stderr.write("error: " + msg + "\n")
    sys.exit(2)


if not os.path.exists(os.path.join(args.bag, "metadata.yaml")):
    die(f"'{args.bag}' is not a rosbag2 directory (no metadata.yaml)")
typestore = get_typestore(Stores.ROS2_HUMBLE)
IMU_TYPE = "sensor_msgs/msg/Imu"


def cdr_stamp(head):
    """header.stamp of a CDR message whose first field is a std_msgs/Header (4-byte encapsulation, sec, nanosec)."""
    if head is None or len(head) < 12:
        return 0
    little = head[1] == 1
    sec, nsec = struct.unpack("<iI" if little else ">iI", head[4:12])
    return sec * 1_000_000_000 + nsec


img_recv, img_stamp, imu_recv, imu_stamp, gyro, accel = [], [], [], [], [], []
dbs = sorted(glob.glob(os.path.join(args.bag, "*.db3")))
storage = "sqlite3" if dbs else "other"
if dbs:  # fast path: no image data read
    for db in dbs:
        con = sqlite3.connect(f"file:{db}?mode=ro", uri=True)
        topics = {name: (tid, typ) for tid, name, typ in con.execute("select id, name, type from topics")}
        for t in (args.image, args.imu):
            if t not in topics:
                die(f"topic '{t}' is not in {os.path.basename(db)} (has: {', '.join(sorted(topics))})")
        if topics[args.imu][1] != IMU_TYPE:
            die(f"{args.imu} is {topics[args.imu][1]}, not {IMU_TYPE}")
        for recv, head in con.execute("select timestamp, substr(data, 1, 12) from messages where topic_id = ? order by timestamp",
                                      (topics[args.image][0],)):
            img_recv.append(recv)
            img_stamp.append(cdr_stamp(head))
        for recv, raw in con.execute("select timestamp, data from messages where topic_id = ? order by timestamp",
                                     (topics[args.imu][0],)):
            m = typestore.deserialize_cdr(raw, IMU_TYPE)
            imu_recv.append(recv)
            imu_stamp.append(m.header.stamp.sec * 1_000_000_000 + m.header.stamp.nanosec)
            gyro.append((m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z))
            accel.append((m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z))
        con.close()
else:
    from rosbags.rosbag2 import Reader  # noqa: E402
    with Reader(args.bag) as reader:
        by_topic = {c.topic: c for c in reader.connections}
        for t in (args.image, args.imu):
            if t not in by_topic:
                die(f"topic '{t}' is not in the bag (has: {', '.join(sorted(by_topic))})")
        for conn, recv, raw in reader.messages(connections=[by_topic[args.image], by_topic[args.imu]]):
            if conn.topic == args.image:
                img_recv.append(recv)
                img_stamp.append(cdr_stamp(bytes(raw[:12])))
            else:
                m = typestore.deserialize_cdr(raw, conn.msgtype)
                imu_recv.append(recv)
                imu_stamp.append(m.header.stamp.sec * 1_000_000_000 + m.header.stamp.nanosec)
                gyro.append((m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z))
                accel.append((m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z))
if not img_recv or not imu_recv:
    die("no messages on the image or the IMU topic")
img_recv, img_stamp = np.array(img_recv, np.int64), np.array(img_stamp, np.int64)
imu_recv, imu_stamp = np.array(imu_recv, np.int64), np.array(imu_stamp, np.int64)
gyro, accel = np.array(gyro, float), np.array(accel, float)
t0 = min(img_recv.min(), imu_recv.min())  # as the converter's --start origin
end = max(img_recv.max(), imu_recv.max())
duration = (end - t0) * 1e-9


def stamp_stats(recv, stamp):
    ok = stamp != 0
    if ok.sum() < 2:
        return {"median_ms": None, "drift_ppm": None, "zero_stamps": int((~ok).sum())}
    off = (stamp[ok] - recv[ok]) * 1e-6
    x = (recv[ok] - recv[ok].min()) * 1e-9
    drift = float(np.polyfit(x, off, 1)[0]) * 1e3 if x.max() >= 1.0 else None
    back = int(np.sum(np.diff(stamp[ok]) <= 0))
    return {"median_ms": round(float(np.median(off)), 3), "p5_ms": round(float(np.percentile(off, 5)), 3),
            "p95_ms": round(float(np.percentile(off, 95)), 3), "drift_ppm": None if drift is None else round(drift, 2),
            "zero_stamps": int((~ok).sum()), "non_increasing": back}


windows = []
n_win = max(1, int(np.ceil(duration / args.window)))
for k in range(n_win):
    a, b = t0 + int(k * args.window * 1e9), t0 + int((k + 1) * args.window * 1e9)
    mi = (imu_recv >= a) & (imu_recv < b)
    fi = (img_recv >= a) & (img_recv < b)
    w = {"start_s": round(k * args.window, 3), "frames": int(fi.sum()), "imu_samples": int(mi.sum())}
    if mi.sum() >= 10:
        g = gyro[mi]
        ev = np.linalg.eigvalsh(g.T @ g / len(g))
        w["rate_rms"] = [round(float(v), 4) for v in np.sqrt(np.mean(g ** 2, axis=0))]
        w["excitation_min"] = round(float(np.sqrt(max(ev[0], 0.0))), 4)
        an = np.linalg.norm(accel[mi], axis=1)
        w["static"] = bool(np.sqrt(np.mean(np.sum(g ** 2, axis=1))) < 0.02 and an.std() < 0.05)
        w["accel_norm_median"] = round(float(np.median(an)), 3)
    windows.append(w)


def runs(flag):
    """[start index, end index) of consecutive windows where flag(window) holds."""
    out, s = [], None
    for i, w in enumerate(windows + [None]):
        if w is not None and flag(w):
            s = i if s is None else s
        elif s is not None:
            out.append((s, i))
            s = None
    return out


static = [(windows[a]["start_s"], (b - a) * args.window) for a, b in runs(lambda w: w.get("static"))]
longest_static = max(static, key=lambda x: x[1]) if static else None
segments = []
for a, b in runs(lambda w: w["frames"] > 0 and w.get("excitation_min", 0) >= args.excitation):
    start, dur = windows[a]["start_s"], (b - a) * args.window
    if dur >= args.min_segment:
        segments.append({"start_s": start, "duration_s": dur,
                         "excitation_min": min(windows[i]["excitation_min"] for i in range(a, b)),
                         "frames": sum(windows[i]["frames"] for i in range(a, b))})

cam_rate = (len(img_recv) - 1) / ((img_recv.max() - img_recv.min()) * 1e-9) if len(img_recv) > 1 else 0
imu_rate = (len(imu_recv) - 1) / ((imu_recv.max() - imu_recv.min()) * 1e-9) if len(imu_recv) > 1 else 0
cam_st, imu_st = stamp_stats(img_recv, img_stamp), stamp_stats(imu_recv, imu_stamp)
survey = {"survey": SURVEY, "bag": os.path.abspath(args.bag), "storage": storage, "duration_s": round(duration, 3),
          "image": {"topic": args.image, "messages": len(img_recv), "rate_hz": round(cam_rate, 3), "stamps": cam_st},
          "imu": {"topic": args.imu, "messages": len(imu_recv), "rate_hz": round(imu_rate, 3), "stamps": imu_st},
          "thresholds": {"excitation_rad_s": args.excitation, "imu_noise_duration_s": args.imu_noise_duration},
          "window_s": args.window, "windows": windows, "static_stretches": static, "camera_imu_segments": segments}
if args.json:
    with open(args.json, "w") as f:
        json.dump(survey, f, indent=1)

print(f"# Survey of {os.path.basename(os.path.abspath(args.bag))} ({SURVEY}, {storage})\n")
print(f"- duration {duration:.1f} s; {args.image}: {len(img_recv)} frames at {cam_rate:.2f} Hz; {args.imu}: {len(imu_recv)} "
      f"samples at {imu_rate:.2f} Hz")
for name, st in ((args.image, cam_st), (args.imu, imu_st)):
    if st["median_ms"] is None:
        print(f"- {name}: header stamps missing ({st['zero_stamps']} zero)")
    else:
        print(f"- {name}: header stamp minus receive time {st['median_ms']:.1f} ms (5-95 % {st['p5_ms']:.1f} .. {st['p95_ms']:.1f}), "
              f"drift {st['drift_ppm']} ppm, {st['non_increasing']} non-increasing, {st['zero_stamps']} zero")
if cam_st["median_ms"] is not None and imu_st["median_ms"] is not None:
    d = cam_st["median_ms"] - imu_st["median_ms"]
    print(f"- camera minus IMU stamp offset (rough, includes transport latency): {d:.1f} ms"
          + ("  -> beyond the default +-100 ms time-shift search: set max_shift_s (at most 1 s)" if abs(d) >= 50 else ""))
need = args.imu_noise_duration
if longest_static:
    print(f"- IMU noise: longest static stretch {longest_static[1]:.0f} s at {longest_static[0]:.0f} s "
          f"({'enough' if longest_static[1] >= need else f'needs {need:.0f} s at rest'})")
else:
    print(f"- IMU noise: no static stretch (needs {need:.0f} s at rest)")
print(f"- camera-IMU candidate segments (excitation >= {args.excitation} rad/s over every IMU sample, frames present, "
      f">= {args.min_segment:.0f} s): {len(segments)}")
for s in segments:
    print(f"  - {s['start_s']:.0f} s + {s['duration_s']:.0f} s: weakest window {s['excitation_min']:.3f} rad/s, {s['frames']} frames\n"
          f"    python3 -I scripts/convert/rosbag2_camera_imu.py --bag {args.bag} --out <dir> --image {args.image}=cam0 "
          f"--imu {args.imu}=imu0 --start {s['start_s']:.0f} --duration {s['duration_s']:.0f}")
print("\nThe excitation counts every IMU sample; the camera-IMU check counts only frames with the target in view: after "
      "conversion, `mscal review camera-imu` decides. A window below the threshold cannot pass.")
