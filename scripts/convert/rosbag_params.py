"""Extracts calibration parameters that a ROS bag states about itself: sensor_msgs/CameraInfo and /tf_static.
Reads rosbag2 directories (sqlite3, mcap) and ROS 1 .bag files; only the named topics are read, not the images.
Development tool, not part of mscal; needs the `rosbags` package (pip) and numpy.

What a bag states is what its drivers were configured with, not a measurement: the files are for
`mscal params import`, which keeps them as external parameters (a reference or an input, never a validated result).

    <out>/<stream>_camera_info.yaml   ROS camera_calibration layout (mscal format ros_camera_info), plus frame_id
    <out>/tf_static.yaml              schema mscal.tf_static/1 (mscal format ros_tf_static)
    <out>/rosbag_params.json          provenance: bag, topics, message counts, hashes, notes

Refused rather than guessed (exit 2, nothing written):
  CameraInfo: K all zero (the driver has no calibration); binning or a region of interest (K would describe another
    image than the one recorded); distortion models other than plumb_bob and equidistant; a skewed K; missing size or
    coefficients; a CameraInfo that changes within the bag.
  tf_static: quaternions that are not unit length, values that are not finite, a frame with two parents, one edge with
    two different transforms, loops.
P and R of CameraInfo describe rectified images and are not used: images from an image_rect topic need other
intrinsics than K and D.

usage: python3 -I scripts/convert/rosbag_params.py --pkgs <dir with rosbags> --bag <bag> --out <dir>
         [--camera-info /basler/camera_info=cam0]... [--tf-static [/tf_static]]
"""
import argparse
import hashlib
import json
import os
import sys
from pathlib import Path

TOOL = "rosbag_params 1.0"

ap = argparse.ArgumentParser()
ap.add_argument("--pkgs", help="directory with the rosbags package (appended to sys.path)")
ap.add_argument("--bag", required=True, help="rosbag2 directory or ROS 1 .bag file")
ap.add_argument("--out", required=True)
ap.add_argument("--camera-info", action="append", default=[], help="topic=stream (sensor_msgs/CameraInfo)")
ap.add_argument("--tf-static", nargs="?", const="/tf_static", help="topic of the static transforms (default /tf_static)")
args = ap.parse_args()
if args.pkgs:
    sys.path.append(args.pkgs)

import numpy as np  # noqa: E402
from rosbags.highlevel import AnyReader  # noqa: E402
from rosbags.typesys import Stores, get_typestore  # noqa: E402


def die(msg):
    sys.stderr.write("error: " + msg + "\n")
    sys.exit(2)


def num(x):
    return repr(float(x))


def camera_info(topic, msg):
    """The message's intrinsics as plain values, or an error when they cannot be used as they are."""
    k = [float(x) for x in (msg.k if hasattr(msg, "k") else msg.K)]
    d = [float(x) for x in (msg.d if hasattr(msg, "d") else msg.D)]
    model, w, h = msg.distortion_model, int(msg.width), int(msg.height)
    if not all(np.isfinite(k + d)):
        die(f"{topic}: K or D is not finite")
    if all(x == 0 for x in k):
        die(f"{topic}: K is all zero: the camera driver had no calibration when this was recorded")
    if w <= 0 or h <= 0:
        die(f"{topic}: no image size")
    if int(msg.binning_x) > 1 or int(msg.binning_y) > 1:
        die(f"{topic}: binning {msg.binning_x}x{msg.binning_y}: K describes the unbinned image, not the recorded one")
    r = msg.roi
    if (r.x_offset or r.y_offset or r.width or r.height) and (r.x_offset, r.y_offset, r.width, r.height) != (0, 0, w, h):
        die(f"{topic}: region of interest {r.width}x{r.height}+{r.x_offset}+{r.y_offset}: K describes the full image, not the recorded one")
    if k[1] != 0 or k[3] != 0 or k[6] != 0 or k[7] != 0 or k[8] != 1:
        die(f"{topic}: K is not [fx 0 cx; 0 fy cy; 0 0 1] (a skewed or scaled camera matrix is not supported)")
    need = {"plumb_bob": 5, "equidistant": 4}.get(model)
    if need is None:
        die(f"{topic}: distortion model '{model}' is not supported (plumb_bob, equidistant)")
    if len(d) != need:
        die(f"{topic}: {model} needs {need} coefficients, the message has {len(d)}")
    return {"width": w, "height": h, "k": k, "model": model, "d": d, "frame_id": msg.header.frame_id.lstrip("/")}


def tf_edge(t):
    q = np.array([t.transform.rotation.x, t.transform.rotation.y, t.transform.rotation.z, t.transform.rotation.w], float)
    p = np.array([t.transform.translation.x, t.transform.translation.y, t.transform.translation.z], float)
    parent, child = t.header.frame_id.lstrip("/"), t.child_frame_id.lstrip("/")
    name = f"{parent} -> {child}"
    if not parent or not child or parent == child:
        die(f"tf_static {name}: empty or identical frame names")
    if not (np.all(np.isfinite(q)) and np.all(np.isfinite(p))):
        die(f"tf_static {name}: values are not finite")
    n = float(np.linalg.norm(q))
    if abs(n - 1) > 1e-3:
        die(f"tf_static {name}: quaternion of length {n:.4f}, not a rotation")
    return parent, child, p, q / n


infos = {}
for item in args.camera_info:
    topic, eq, stream = item.partition("=")
    if not eq or not topic or not stream or "/" in stream:
        die(f"--camera-info needs topic=stream, got '{item}'")
    infos[topic] = stream
if not infos and not args.tf_static:
    die("nothing to extract: give --camera-info and/or --tf-static")
bag = Path(args.bag)
if not bag.exists():
    die(f"'{bag}' not found")
seen, counts, edges, notes = {}, {}, {}, []
try:
    reader = AnyReader([bag], default_typestore=get_typestore(Stores.ROS2_HUMBLE))
    reader.open()
except Exception as e:  # the package raises its own types; the message says what is wrong with the bag
    die(f"cannot open '{bag}': {e}")
with_topics = {c.topic: c for c in reader.connections}
wanted = list(infos) + ([args.tf_static] if args.tf_static else [])
for topic in wanted:
    if topic not in with_topics:
        die(f"topic '{topic}' is not in the bag (has: {', '.join(sorted(with_topics))})")
    want = "CameraInfo" if topic in infos else "TFMessage"
    if not with_topics[topic].msgtype.endswith(want):
        die(f"{topic} is {with_topics[topic].msgtype}, not a {want}")
for conn, _, raw in reader.messages(connections=[c for c in reader.connections if c.topic in wanted]):
    msg = reader.deserialize(raw, conn.msgtype)
    counts[conn.topic] = counts.get(conn.topic, 0) + 1
    if conn.topic in infos:
        ci = camera_info(conn.topic, msg)
        if conn.topic in seen and seen[conn.topic] != ci:
            changed = [k for k in ci if ci[k] != seen[conn.topic][k]]
            die(f"{conn.topic}: CameraInfo changes within the bag ({', '.join(changed)}): which one belongs to the images is not known")
        seen[conn.topic] = ci
    else:
        for t in msg.transforms:
            parent, child, p, q = tf_edge(t)
            if child in edges:
                parent0, p0, q0 = edges[child]
                if parent0 != parent:
                    die(f"tf_static: frame '{child}' has two parents, '{parent0}' and '{parent}'")
                if np.abs(p - p0).max() > 1e-9 or 1 - abs(float(q @ q0)) > 1e-12:
                    die(f"tf_static {parent} -> {child}: stated twice with different values")
            edges[child] = (parent, p, q)
reader.close()
for topic in wanted:
    if topic not in counts:
        die(f"no messages of {topic} in the bag")
for child in edges:
    at, steps = child, 0
    while at in edges:
        at, steps = edges[at][0], steps + 1
        if steps > len(edges):
            die(f"tf_static: the transforms form a loop through '{child}'")

files = {}
for topic, stream in infos.items():
    c = seen[topic]
    files[f"{stream}_camera_info.yaml"] = (
        f"# {topic} of {bag.name} ({TOOL}): as the camera driver was configured, not a calibration made here.\n"
        f"image_width: {c['width']}\nimage_height: {c['height']}\ncamera_name: {stream}\nframe_id: \"{c['frame_id']}\"\n"
        f"camera_matrix:\n  rows: 3\n  cols: 3\n  data: [{', '.join(num(x) for x in c['k'])}]\n"
        f"distortion_model: {c['model']}\n"
        f"distortion_coefficients:\n  rows: 1\n  cols: {len(c['d'])}\n  data: [{', '.join(num(x) for x in c['d'])}]\n")
if args.tf_static:
    lines = [f"# {args.tf_static} of {bag.name} ({TOOL}): as the rig was configured, not a calibration made here.\n",
             "schema: mscal.tf_static/1\n",
             "convention: \"p_parent = R(rotation_xyzw) * p_child + translation [m]\"\n", "transforms:\n"]
    for child, (parent, p, q) in sorted(edges.items(), key=lambda e: (e[1][0], e[0])):
        lines.append(f"  - {{parent: \"{parent}\", child: \"{child}\", translation: [{', '.join(num(x) for x in p)}], "
                     f"rotation_xyzw: [{', '.join(num(x) for x in q)}]}}\n")
    files["tf_static.yaml"] = "".join(lines)
    notes.append("a static transform has no time offset: a camera-IMU time shift is not stated by the bag")
os.makedirs(args.out, exist_ok=True)
for name, text in files.items():
    with open(os.path.join(args.out, name), "w") as f:
        f.write(text)
with open(os.path.join(args.out, "rosbag_params.json"), "w") as f:
    json.dump({"tool": TOOL, "bag": str(bag.resolve()), "messages": counts, "notes": notes,
               "files": {n: hashlib.sha256(t.encode()).hexdigest() for n, t in files.items()}}, f, indent=1)
for topic, stream in infos.items():
    c = seen[topic]
    print(f"{topic}: {c['width']}x{c['height']} {c['model']}, frame '{c['frame_id']}', {counts[topic]} identical messages -> {stream}_camera_info.yaml")
if args.tf_static:
    print(f"{args.tf_static}: {len(edges)} transforms -> tf_static.yaml")
    for child, (parent, p, _) in sorted(edges.items(), key=lambda e: (e[1][0], e[0])):
        print(f"  {parent} -> {child}  t = [{p[0]:.4f}, {p[1]:.4f}, {p[2]:.4f}] m")
print("import as external parameters: mscal params import <file> --kind ... --source-type ... (docs/interchange.md)")
