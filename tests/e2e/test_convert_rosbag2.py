"""rosbag2 -> ASL conversion (scripts/convert/rosbag2_camera_imu.py) on a synthetic bag, then the CLI flow on
the converted dataset (synthetic evidence). The bag mimics the rig's recording: /basler/image_raw (mono8
rendered checkerboard, header stamps 3 ms before the receive time), a Bayer frame, /openrtk330/imu/data_raw
(static, 200 Hz). Checks: header stamps used, images bit-exact, Bayer kept raw with its pattern stated (--debayer: exact colours), IMU units, g-units refusal,
camera intrinsics solved on the converted data; the long-recording flow (survey, window conversion, timing,
review camera-imu); stamp report (1.1): stamp-minus-receive offsets and drift,
an IMU on a separate clock (+80 ms, 20 ppm) warned about, a clock stepped backwards refused unless allowed.

usage: test_convert_rosbag2.py <path to mscal>   (needs MSCAL_ROSBAGS_PKGS or an importable `rosbags`)
"""

import glob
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
Writer, Stores, get_typestore = rosbags_or_skip()
from test_cli_synthetic import COLS, CX, CY, FX, FY, ROWS, SQ, board_picture, render  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
CONVERT = os.path.join(HERE, "..", "..", "scripts", "convert", "rosbag2_camera_imu.py")
SURVEY = os.path.join(HERE, "..", "..", "scripts", "convert", "rosbag2_survey.py")
T0 = 1_700_000_000_000_000_000


def write_bag(path, frames, accel_g=False, imu_offset_ns=0, imu_ppm=0.0, imu_step_back_at=None):
    """IMU header stamps on their own clock: host time + offset + drift; optionally stepped back 20 ms."""
    ts = get_typestore(Stores.ROS2_HUMBLE)
    Image, Imu = ts.types["sensor_msgs/msg/Image"], ts.types["sensor_msgs/msg/Imu"]
    Header, Time = ts.types["std_msgs/msg/Header"], ts.types["builtin_interfaces/msg/Time"]
    Vec3, Quat = ts.types["geometry_msgs/msg/Vector3"], ts.types["geometry_msgs/msg/Quaternion"]

    def header(t, frame):
        return Header(stamp=Time(sec=t // 1_000_000_000, nanosec=t % 1_000_000_000), frame_id=frame)

    cov = np.zeros(9, dtype=np.float64)
    with Writer(path, version=8) as w:
        cam = w.add_connection("/basler/image_raw", Image.__msgtype__, typestore=ts)
        bay = w.add_connection("/basler_bayer/image_raw", Image.__msgtype__, typestore=ts)
        imu = w.add_connection("/openrtk330/imu/data_raw", Imu.__msgtype__, typestore=ts)
        msgs = []
        for i, f in enumerate(frames):
            t = T0 + i * 100_000_000
            img = cv2.imread(f, cv2.IMREAD_GRAYSCALE)
            m = Image(header=header(t, "basler"), height=img.shape[0], width=img.shape[1], encoding="mono8", is_bigendian=0,
                      step=img.shape[1], data=img.reshape(-1).astype(np.uint8))
            msgs.append((t + 3_000_000, cam, ts.serialize_cdr(m, Image.__msgtype__)))
        # One Bayer RGGB frame (mosaic of the first frame).
        g = cv2.imread(frames[0], cv2.IMREAD_GRAYSCALE)
        m = Image(header=header(T0, "basler"), height=g.shape[0], width=g.shape[1], encoding="bayer_rggb8", is_bigendian=0,
                  step=g.shape[1], data=g.reshape(-1).astype(np.uint8))
        msgs.append((T0 + 3_000_000, bay, ts.serialize_cdr(m, Image.__msgtype__)))
        rng = np.random.default_rng(1)
        for k in range(2000):  # 10 s at 200 Hz, at rest
            t_host = T0 + k * 5_000_000
            t = t_host + imu_offset_ns + int(imu_ppm * 1e-6 * (t_host - T0))
            if imu_step_back_at is not None and k >= imu_step_back_at:
                t -= 20_000_000
            a = np.array([0.0, 0.0, 9.81]) + rng.normal(0, 0.02, 3)
            if accel_g:
                a = a / 9.80665
            m = Imu(header=header(t, "imu_link"), orientation=Quat(x=0.0, y=0.0, z=0.0, w=1.0), orientation_covariance=cov,
                    angular_velocity=Vec3(x=float(rng.normal(0, 0.001)), y=0.0, z=0.0), angular_velocity_covariance=cov,
                    linear_acceleration=Vec3(x=float(a[0]), y=float(a[1]), z=float(a[2])), linear_acceleration_covariance=cov)
            msgs.append((t_host + 1_000_000, imu, ts.serialize_cdr(m, Imu.__msgtype__)))
        for t, c, data in sorted(msgs, key=lambda x: x[0]):
            w.write(c, t, data)


def rig_motion(seconds):
    """What the rig does, every 5 ms: at rest for 0-20 s, turning about every axis for 20-45 s, at rest again. The camera and the IMU have
    the same axes and place; the board stays 0.7 m ahead of them. Returns the angular rate, the specific force (both in the rig's axes)
    and the board in the camera (rotation, translation)."""
    dt, n = 0.005, seconds * 200
    s = np.arange(n) * dt
    w = np.zeros((n, 3))
    on = (s >= 20.0) & (s < 45.0)
    w[on] = np.stack([0.8 * np.sin(2 * np.pi * 0.5 * s[on]), 0.7 * np.sin(2 * np.pi * 0.37 * s[on] + 1), 0.9 * np.sin(2 * np.pi * 0.29 * s[on] + 2)], 1)
    w[on] *= np.clip(np.minimum(s[on] - 20.0, 45.0 - s[on]), 0, 1)[:, None]  # a second to start and to stop: no jolt while at rest
    turned = np.cumsum(w, 0) * dt
    R = np.empty((n, 3, 3))  # the rig in the world; it starts turned the other way, so that it faces the board in the mean
    R[0] = cv2.Rodrigues(-turned[on].mean(0))[0]
    for k in range(1, n):
        R[k] = R[k - 1] @ cv2.Rodrigues((w[k - 1] + w[k]) / 2 * dt)[0]
    ahead = np.array([0, 0, 0.7])
    place = -R @ ahead  # the board's centre is the world's origin
    acc = np.zeros((n, 3))
    acc[1:-1] = (place[2:] - 2 * place[1:-1] + place[:-2]) / dt ** 2
    up = R[0] @ np.array([0, 0, 9.81])
    force = np.einsum("nji,nj->ni", R, acc + up)
    centre = np.array([(COLS - 1) * SQ / 2, (ROWS - 1) * SQ / 2, 0])
    board = [(r.T, ahead - r.T @ centre) for r in R]
    return w, force, board


def write_rig_bag(path, frames=None, seconds=60):
    """The rig's topics over `seconds`: 10 Hz board images and a 200 Hz IMU, moving as rig_motion says. With `frames`, those pictures
    one after the other instead: they have nothing to do with the IMU's motion."""
    ts = get_typestore(Stores.ROS2_HUMBLE)
    Image, Imu = ts.types["sensor_msgs/msg/Image"], ts.types["sensor_msgs/msg/Imu"]
    Header, Time = ts.types["std_msgs/msg/Header"], ts.types["builtin_interfaces/msg/Time"]
    Vec3, Quat = ts.types["geometry_msgs/msg/Vector3"], ts.types["geometry_msgs/msg/Quaternion"]
    cov = np.zeros(9, dtype=np.float64)
    imgs = [cv2.imread(f, cv2.IMREAD_GRAYSCALE) for f in frames or []]
    rate, force, board = rig_motion(seconds)
    rng = np.random.default_rng(3)

    def header(t, frame):
        return Header(stamp=Time(sec=t // 1_000_000_000, nanosec=t % 1_000_000_000), frame_id=frame)

    msgs = []
    with Writer(path, version=8) as w:
        cam = w.add_connection("/basler/image_raw", Image.__msgtype__, typestore=ts)
        imu = w.add_connection("/openrtk330/imu/data_raw", Imu.__msgtype__, typestore=ts)
        for i in range(seconds * 10):
            t = T0 + i * 100_000_000
            g = imgs[i % len(imgs)] if imgs else board_picture(*board[i * 20])
            m = Image(header=header(t, "basler"), height=g.shape[0], width=g.shape[1], encoding="mono8", is_bigendian=0,
                      step=g.shape[1], data=g.reshape(-1).astype(np.uint8))
            msgs.append((t + 3_000_000, cam, ts.serialize_cdr(m, Image.__msgtype__)))
        for k in range(seconds * 200):
            t = T0 + k * 5_000_000
            wv = rate[k] + rng.normal(0, 0.002, 3)
            a = force[k] + rng.normal(0, 0.02, 3)
            m = Imu(header=header(t, "imu_link"), orientation=Quat(x=0.0, y=0.0, z=0.0, w=1.0), orientation_covariance=cov,
                    angular_velocity=Vec3(x=float(wv[0]), y=float(wv[1]), z=float(wv[2])), angular_velocity_covariance=cov,
                    linear_acceleration=Vec3(x=float(a[0]), y=float(a[1]), z=float(a[2])), linear_acceleration_covariance=cov)
            msgs.append((t + 1_000_000, imu, ts.serialize_cdr(m, Imu.__msgtype__)))
        for t, c, data in sorted(msgs, key=lambda x: x[0]):
            w.write(c, t, data)


def rig_flow(cli, frames):
    """The flow for a long rig recording (docs/guide/rig-recording.md), synthetic: survey the whole bag, convert
    the candidate window it names, import, time quality, review for camera-IMU."""
    bag, out = os.path.join(cli.root, "rig_bag"), os.path.join(cli.root, "rig_window")
    write_rig_bag(bag)
    p = subprocess.run([sys.executable, "-I", SURVEY, "--bag", bag, "--image", "/basler/image_raw", "--imu",
                        "/openrtk330/imu/data_raw", "--window", "5", "--min-segment", "10",
                        "--json", os.path.join(cli.root, "survey.json")] + (["--pkgs", pkgs] if pkgs else []),
                       capture_output=True, text=True)
    check(p.returncode == 0, p.stderr)
    with open(os.path.join(cli.root, "survey.json")) as f:
        sv = json.load(f)
    check(sv["storage"] == "sqlite3" and abs(sv["duration_s"] - 60.0) < 0.2, {k: sv[k] for k in ("storage", "duration_s")})
    segs = sv["camera_imu_segments"]
    check(len(segs) == 1 and segs[0]["start_s"] == 20 and segs[0]["duration_s"] == 25, segs)
    check(max(d for _, d in sv["static_stretches"]) == 20, sv["static_stretches"])
    check(sv["image"]["stamps"]["median_ms"] == -3.0 and sv["imu"]["stamps"]["median_ms"] == -1.0, (sv["image"], sv["imu"]))
    check("needs 7200 s at rest" in p.stdout and "--start 20 --duration 25" in p.stdout, p.stdout)
    # Convert the window the survey names, import it, look at it.
    p = subprocess.run([sys.executable, "-I", CONVERT, "--bag", bag, "--out", out, "--image", "/basler/image_raw=cam0",
                        "--imu", "/openrtk330/imu/data_raw=imu0", "--start", "20", "--duration", "25"]
                       + (["--pkgs", pkgs] if pkgs else []), capture_output=True, text=True)
    check(p.returncode == 0, p.stderr)
    cli("dataset", "import", out, "--reader", "euroc_asl", "--bind", "cam0=basler", "--bind", "imu0=openrtk330")
    out_t = cli("dataset", "timing", "latest")
    check("finding: converter:" not in out_t, out_t)
    target = json.dumps({"type": "checkerboard", "rows": ROWS, "cols": COLS, "square_size_m": SQ})
    out_r = cli("review", "camera-imu", "latest", "--target", target, "--every", "5")
    check("enough: the recording meets these indicators" in out_r, out_r)
    # A window at rest: the review says it cannot serve camera-IMU (exit 3), whatever the target shows.
    out_s = os.path.join(cli.root, "rig_static")
    p = subprocess.run([sys.executable, "-I", CONVERT, "--bag", bag, "--out", out_s, "--image", "/basler/image_raw=cam0",
                        "--imu", "/openrtk330/imu/data_raw=imu0", "--start", "2", "--duration", "15"]
                       + (["--pkgs", pkgs] if pkgs else []), capture_output=True, text=True)
    check(p.returncode == 0, p.stderr)
    cli("dataset", "import", out_s, "--reader", "euroc_asl", "--bind", "cam0=basler", "--bind", "imu0=openrtk330")
    out_r = cli("review", "camera-imu", "latest", "--target", target, "--every", "5", expect=3)
    check("enough: no" in out_r, out_r)
    print("rig flow (synthetic): survey -> window 20 s + 25 s -> convert -> timing -> review camera-imu: OK")
    # With the camera's intrinsics the review also asks whether the pictures follow the IMU (KI-19): the same turning with pictures
    # that have nothing to do with it is refused.
    yaml = os.path.join(cli.root, "camera.yaml")
    with open(yaml, "w") as f:
        f.write(f"cam0:\n  camera_model: pinhole\n  intrinsics: [{FX}, {FY}, {CX}, {CY}]\n  distortion_model: radtan\n"
                "  distortion_coeffs: [0.0, 0.0, 0.0, 0.0]\n  resolution: [640, 480]\n")
    cli("params", "import", yaml, "--kind", "camera_intrinsics", "--sensor", "basler", "--source-type", "datasheet")
    params = os.path.basename(sorted(glob.glob(os.path.join(cli.ws, "params", "*")))[-1]).replace(".json", "")
    mixed, out_m = os.path.join(cli.root, "mixed_bag"), os.path.join(cli.root, "mixed_window")
    write_rig_bag(mixed, frames)
    p = subprocess.run([sys.executable, "-I", CONVERT, "--bag", mixed, "--out", out_m, "--image", "/basler/image_raw=cam0",
                        "--imu", "/openrtk330/imu/data_raw=imu0", "--start", "20", "--duration", "25"]
                       + (["--pkgs", pkgs] if pkgs else []), capture_output=True, text=True)
    check(p.returncode == 0, p.stderr)
    again = os.path.join(cli.root, "rig_window_again")
    shutil.copytree(out, again)
    for folder, follows in ((again, True), (out_m, False)):
        cli("dataset", "import", folder, "--reader", "euroc_asl", "--bind", "cam0=basler", "--bind", "imu0=openrtk330")
        cli("task", "create", "--kind", "camera_imu", "--sensor", "basler", "--sensor", "openrtk330", "--dataset", "latest",
            "--set", f"target={target}", "--input", "intrinsics=" + params)
        for every in ("1", "5"):
            out_r = cli("review", "camera-imu", "latest", "--target", target, "--task", "latest", "--every", every, expect=0 if follows else 3)
            print("  " + " | ".join(line for line in out_r.splitlines() if line.startswith(("rotation excitation", "same motion", "enough"))))
            check("counted as the run counts" in out_r, out_r)
            check(("do not show the same motion" in out_r) == (not follows), out_r)
    print("pictures that do not follow the IMU (synthetic): refused although the rig turns enough: OK")


def convert(bag, out, extra=()):
    cmd = [sys.executable, "-I", CONVERT, "--bag", bag, "--out", out, "--image", "/basler/image_raw=cam0",
           "--image", "/basler_bayer/image_raw=cam1", "--imu", "/openrtk330/imu/data_raw=imu0", *extra]
    if pkgs:
        cmd += ["--pkgs", pkgs]
    return subprocess.run(cmd, capture_output=True, text=True)


COLOUR_SITES = {"rggb": "RGGB", "bggr": "BGGR", "gbrg": "GBRG", "grbg": "GRBG"}  # row 0: first two, row 1: last two


def mosaic(bgr, pattern):
    """What a sensor with this colour filter reads of the image `bgr` (8 bit)."""
    out = np.zeros(bgr.shape[:2], np.uint8)
    for k, c in enumerate(COLOUR_SITES[pattern]):
        y, x = k // 2, k % 2
        out[y::2, x::2] = bgr[y::2, x::2, "BGR".index(c)]
    return out


def bayer_patterns(cli):
    """Known colours through every Bayer pattern: kept raw by default, and with --debayer each half of the image comes back
    in its own colour."""
    ts = get_typestore(Stores.ROS2_HUMBLE)
    Image = ts.types["sensor_msgs/msg/Image"]
    Header, Time = ts.types["std_msgs/msg/Header"], ts.types["builtin_interfaces/msg/Time"]
    bgr = np.zeros((32, 64, 3), np.uint8)
    bgr[:, :32], bgr[:, 32:] = (20, 60, 220), (200, 90, 10)  # reddish | bluish
    bag, out = os.path.join(cli.root, "bag_bayer"), os.path.join(cli.root, "converted_bayer")
    with Writer(bag, version=8) as w:
        for p in COLOUR_SITES:
            c = w.add_connection("/" + p, Image.__msgtype__, typestore=ts)
            m = Image(header=Header(stamp=Time(sec=T0 // 10**9, nanosec=0), frame_id="cam"), height=32, width=64,
                      encoding=f"bayer_{p}8", is_bigendian=0, step=64, data=mosaic(bgr, p).reshape(-1))
            w.write(c, T0, ts.serialize_cdr(m, Image.__msgtype__))
    cmd = [sys.executable, "-I", CONVERT, "--bag", bag, "--out", out] + (["--pkgs", pkgs] if pkgs else [])
    for i, p in enumerate(COLOUR_SITES):
        cmd += ["--image", f"/{p}=cam{i}"]
    raw = os.path.join(cli.root, "raw_bayer")
    r = subprocess.run([raw if a == out else a for a in cmd], capture_output=True, text=True)
    check(r.returncode == 0, r.stderr)
    for i, p in enumerate(COLOUR_SITES):
        img = cv2.imread(os.path.join(raw, "mav0", f"cam{i}", "data", f"{T0}.png"), cv2.IMREAD_UNCHANGED)
        check(np.array_equal(img, mosaic(bgr, p)), f"{p}: the raw mosaic changed")
    r = subprocess.run(cmd + ["--debayer"], capture_output=True, text=True)
    check(r.returncode == 0, r.stderr)
    for i, p in enumerate(COLOUR_SITES):
        img = cv2.imread(os.path.join(out, "mav0", f"cam{i}", "data", f"{T0}.png"), cv2.IMREAD_UNCHANGED)
        for x in (16, 48):
            check(np.array_equal(img[16, x], bgr[16, x]), f"{p}: BGR {img[16, x]} at x={x}, expected {bgr[16, x]}")
    print("Bayer patterns: colours exact for rggb, bggr, gbrg, grbg: OK")


def sixteen_bit_container(cli):
    """ROS names only the container of mono16 / bayer_*16, not the bits the sensor filled. mscal scales a stored
    value to 8 bit by the stated depth, so a 12-bit stream called mono16 would be read 16x too dark. The converter
    must measure the largest value, refuse to guess, and record the depth --bits states."""
    ts = get_typestore(Stores.ROS2_HUMBLE)
    Image = ts.types["sensor_msgs/msg/Image"]
    Header, Time = ts.types["std_msgs/msg/Header"], ts.types["builtin_interfaces/msg/Time"]
    cases = {"twelve": (4095, "mono16"), "ten": (1023, "bayer_rggb16"), "full": (65535, "mono16")}
    bag = os.path.join(cli.root, "bag_16bit")
    with Writer(bag, version=8) as w:
        for name, (top, enc) in cases.items():
            img = np.full((16, 16), top, np.uint16)
            img[0, 0] = 0
            c = w.add_connection("/" + name, Image.__msgtype__, typestore=ts)
            m = Image(header=Header(stamp=Time(sec=T0 // 10**9, nanosec=0), frame_id="cam"), height=16, width=16,
                      encoding=enc, is_bigendian=0, step=32, data=img.view(np.uint8).reshape(-1))
            w.write(c, T0, ts.serialize_cdr(m, Image.__msgtype__))
    base = [sys.executable, "-I", CONVERT, "--bag", bag] + (["--pkgs", pkgs] if pkgs else [])

    def run(topic, out, extra=()):
        return subprocess.run(base + ["--out", out, "--image", f"/{topic}=cam0", *extra], capture_output=True, text=True)

    # A stream whose values fit in 12 or 10 bits is refused, and the message says what to pass.
    for topic, guess in (("twelve", 12), ("ten", 10)):
        r = run(topic, os.path.join(cli.root, "out_" + topic))
        check(r.returncode != 0, f"{topic}: a 16-bit container with {guess}-bit values was accepted without --bits")
        check(f"--bits /{topic}={guess}" in r.stdout + r.stderr, r.stdout + r.stderr)
    # With --bits the depth is recorded, and mscal's reader then scales by it.
    out = os.path.join(cli.root, "out_bits")
    r = run("twelve", out, ("--bits", "/twelve=12"))
    check(r.returncode == 0, r.stderr)
    yaml = open(os.path.join(out, "mav0", "cam0", "sensor.yaml")).read()
    check("pixel_format: mono12" in yaml, yaml)
    seq = json.load(open(os.path.join(out, "sequence.json")))["streams"]["cam0"]
    check(seq["max_stored_value"] == 4095, seq)
    check(seq["pixel_format"] == "mono12", seq)
    # A depth that the data contradicts is refused.
    r = run("full", os.path.join(cli.root, "out_wrong"), ("--bits", "/full=12"))
    check(r.returncode != 0, "a 16-bit stream was accepted as 12-bit")
    check("is not 12-bit" in r.stdout + r.stderr, r.stdout + r.stderr)
    # A genuinely full-range stream needs no option.
    out = os.path.join(cli.root, "out_full")
    r = run("full", out)
    check(r.returncode == 0, r.stderr)
    check("pixel_format: mono16" in open(os.path.join(out, "mav0", "cam0", "sensor.yaml")).read(), "full range")
    print("16-bit containers: 10/12-bit streams refused without --bits, depth recorded with it: OK")


def thermal_stretch(cli, frames):
    """A thermal camera's mono16 pictures (made up): the checkerboard with 300 steps between black and white on top of 29500, and stripes.
    As stored, mscal divides by 256 and sees no board. With --stretch it finds it, and the stored values come back from stretch.csv."""
    ts = get_typestore(Stores.ROS2_HUMBLE)
    Image = ts.types["sensor_msgs/msg/Image"]
    Header, Time = ts.types["std_msgs/msg/Header"], ts.types["builtin_interfaces/msg/Time"]
    bag, stored = os.path.join(cli.root, "bag_thermal"), []
    g = np.random.default_rng(1)
    with Writer(bag, version=8) as w:
        c = w.add_connection("/thermal", Image.__msgtype__, typestore=ts)
        flat = w.add_connection("/flat", Image.__msgtype__, typestore=ts)
        twice = w.add_connection("/twice", Image.__msgtype__, typestore=ts)
        gray = w.add_connection("/gray", Image.__msgtype__, typestore=ts)

        def put(conn, t, a, enc):
            m = Image(header=Header(stamp=Time(sec=t // 10**9, nanosec=t % 10**9), frame_id="ir"), height=a.shape[0], width=a.shape[1],
                      encoding=enc, is_bigendian=0, step=a.shape[1] * a.itemsize, data=np.frombuffer(a.tobytes(), np.uint8))
            w.write(conn, t, ts.serialize_cdr(m, Image.__msgtype__))

        for i, f in enumerate(frames):
            a = cv2.imread(f, cv2.IMREAD_GRAYSCALE)
            a = np.rint(29500 + 40 * i + a * (300 / 255) + 5 * g.standard_normal((1, a.shape[1])) + 8 * g.standard_normal(a.shape))
            a[3, 5] = 65535  # a hot pixel
            stored.append(a.astype(np.uint16))
            put(c, T0 + i * 10**8, stored[-1], "mono16")
        put(flat, T0, np.full((16, 16), 29500, np.uint16), "mono16")
        for v in (20000, 30000):  # one stamp, two pictures: the later one stays
            put(twice, T0, np.full((16, 16), v, np.uint16), "mono16")
        put(gray, T0, np.full((16, 16), 100, np.uint8), "mono8")
    base = [sys.executable, "-I", CONVERT, "--bag", bag] + (["--pkgs", pkgs] if pkgs else [])

    def run(topic, name, *extra):
        out = os.path.join(cli.root, name)
        return out, subprocess.run(base + ["--out", out, "--image", f"/{topic}=cam0", *extra], capture_output=True, text=True)

    plain, r = run("thermal", "thermal_plain")
    check(r.returncode == 0, r.stderr)
    out, r = run("thermal", "thermal_stretched", "--stretch", "/thermal")
    check(r.returncode == 0, r.stderr)
    cam = os.path.join(out, "mav0", "cam0")
    check("pixel_format: mono8" in open(os.path.join(cam, "sensor.yaml")).read(), "stretched: not stated as mono8")
    lines = [x.split(",") for x in open(os.path.join(cam, "stretch.csv")).read().splitlines()[1:]]
    check(len(lines) == len(frames), lines)
    for a, (t, low, high) in zip(stored, lines):
        b = cv2.imread(os.path.join(cam, "data", t + ".png"), cv2.IMREAD_UNCHANGED)
        low, step = float(low), (float(high) - float(low)) / 255
        check(b.dtype == np.uint8 and step < 4, (b.dtype, step))  # the hot pixel does not set the range
        inside = (b > 0) & (b < 255)
        check(inside.mean() > 0.99 and np.abs(low + step * b.astype(float) - a)[inside].max() <= step / 2 + 0.02, "the stored values do not come back")
    target = os.path.join(cli.root, "thermal_target.yaml")
    with open(target, "w") as f:
        f.write(f"target_type: checkerboard\ntargetCols: {COLS}\ntargetRows: {ROWS}\nrowSpacingMeters: {SQ}\ncolSpacingMeters: {SQ}\n")
    found = {}
    for name, d in (("plain", plain), ("stretched", out)):
        cli("sensor", "add", "ir_" + name, "--role", "camera")
        cli("dataset", "import", d, "--bind", f"cam0=ir_{name}")
        cli("task", "create", "--kind", "camera_intrinsics", "--name", "ir_" + name, "--sensor", "ir_" + name, "--dataset", "latest",
            "--target", target, "--validation", "none")
        r = cli.raw("run", "latest", expect=None)
        found[name] = (r.returncode, r.stdout + r.stderr)
    check(found["plain"][0] != 0 and "target found in only 0 views" in found["plain"][1], found["plain"])
    check(found["stretched"][0] == 0, found["stretched"])
    fx = float(found["stretched"][1].split("fx, fy")[1].split(",")[0])
    check(abs(fx / FX - 1) < 0.01, (fx, FX))
    # A picture without any contrast does not stop it; what cannot be stretched is refused.
    out, r = run("flat", "thermal_flat", "--stretch", "/flat")
    check(r.returncode == 0 and "pixel_format: mono8" in open(os.path.join(out, "mav0", "cam0", "sensor.yaml")).read(), r.stderr)
    out, r = run("twice", "thermal_twice", "--stretch", "/twice", "--allow-nonmonotonic")
    check(r.returncode == 0, r.stderr)
    low, high = (float(x) for x in open(os.path.join(out, "mav0", "cam0", "stretch.csv")).read().splitlines()[1].split(",")[1:])
    check(low < 30000 < high, (low, high))
    for topic, extra, said in (("gray", ("--stretch", "/gray"), "only mono16"), ("thermal", ("--stretch", "/nope"), "not --image topics"),
                               ("thermal", ("--stretch", "/thermal", "--bits", "/thermal=16"), "for the same topic")):
        _, r = run(topic, "thermal_no", *extra)
        check(r.returncode != 0 and said in r.stdout + r.stderr, r.stdout + r.stderr)
    print("thermal pictures: no board as stored, found with --stretch, stored values come back: OK")


def main():
    cli = Cli(sys.argv[1], "rosbag2")
    try:
        frames_dir = os.path.join(cli.root, "frames")
        os.makedirs(frames_dir)
        render(frames_dir)
        frames = sorted(glob.glob(os.path.join(frames_dir, "*.png")))
        bag, out = os.path.join(cli.root, "bag"), os.path.join(cli.root, "converted")
        write_bag(bag, frames)
        p = convert(bag, out)
        check(p.returncode == 0, p.stderr)
        with open(os.path.join(out, "sequence.json")) as f:
            seq = json.load(f)
        cam, imu = seq["streams"]["cam0"], seq["streams"]["imu0"]
        # Header stamps, not the receive time (which is 3 ms / 1 ms later).
        check(cam["first_ns"] == T0 and cam["time"] == "header.stamp", cam)
        check(imu["first_ns"] == T0 and abs(imu["rate_hz"] - 200.0) < 0.5, imu)
        check(abs(imu["accel_median_norm_start_m_s2"] - 9.81) < 0.05, imu)
        # mono8 images and the raw Bayer frame are bit-exact, one channel; sensor.yaml states what they are.
        first = cv2.imread(os.path.join(out, "mav0", "cam0", "data", f"{T0}.png"), cv2.IMREAD_UNCHANGED)
        check(np.array_equal(first, cv2.imread(frames[0], cv2.IMREAD_GRAYSCALE)), "mono8 image changed")
        bayer = cv2.imread(os.path.join(out, "mav0", "cam1", "data", f"{T0}.png"), cv2.IMREAD_UNCHANGED)
        check(np.array_equal(bayer, first), "the raw Bayer frame changed")
        for c, fmt in (("cam0", "mono8"), ("cam1", "bayer_rggb8")):
            with open(os.path.join(out, "mav0", c, "sensor.yaml")) as f:
                check(f"pixel_format: {fmt}\n" in f.read(), c)
            check(seq["streams"][c]["pixel_format"] == fmt, seq["streams"][c])
        check(seq["streams"]["cam1"]["encodings"] == ["bayer_rggb8"], seq["streams"]["cam1"])
        # Stamp report: header 3 ms / 1 ms before the receive time, one clock, no warnings.
        check(seq["converter"] == "rosbag2_camera_imu 1.7" and seq["warnings"] == [], seq["warnings"])
        check(cam["stamps"]["stamp_minus_receive_ms"]["median"] == -3.0 and cam["stamps"]["backwards"] == 0, cam["stamps"])
        check(imu["stamps"]["stamp_minus_receive_ms"]["median"] == -1.0 and abs(imu["stamps"]["drift_ppm"]) < 0.5, imu["stamps"])
        check(imu["stamps"]["gaps_over_3_periods"] == 0, imu["stamps"])

        bayer_patterns(cli)
        sixteen_bit_container(cli)

        # The converted recording is an ordinary dataset: import, intrinsics task, run.
        cli("init", cli.ws, "--name", "rosbag2")
        cli("sensor", "add", "basler", "--role", "camera")
        cli("sensor", "add", "openrtk330", "--role", "imu")
        out_imp = cli("dataset", "import", out, "--reader", "euroc_asl", "--bind", "cam0=basler", "--bind", "imu0=openrtk330")
        check("cam0 (images, 30 items)" in out_imp and "imu0 (imu, 2000 items)" in out_imp, out_imp)
        target = json.dumps({"type": "checkerboard", "rows": ROWS, "cols": COLS, "square_size_m": SQ})
        cli("task", "create", "--sensor", "basler", "--dataset", "latest", "--set", f"target={target}", "--set", "max_detect_frames=0")
        cli("run", "latest")
        run = cli.latest_run()
        check(run["status"] == "succeeded", run["message"])
        check(abs(run["result"]["intrinsics"]["fx"] - 500.0) < 5.0, run["result"]["intrinsics"])
        # IMU noise: 10 s is explained as too short in the workflow (needs 2 h at rest).
        plan = json.loads(cli("workflow", "--json"))
        noise = [s for s in plan["steps"] if s["kind"] == "imu_noise"][0]
        check(noise["state"] == "needs_data" and "10 s of data" in " ".join(noise["unsuitable"]), noise)

        # Accelerations in g are refused (and accepted with an explicit scale).
        bag_g, out_g = os.path.join(cli.root, "bag_g"), os.path.join(cli.root, "converted_g")
        write_bag(bag_g, frames[:3], accel_g=True)
        p = convert(bag_g, out_g)
        check(p.returncode != 0 and "g units" in p.stderr, p.stderr)
        p = convert(bag_g, out_g, ["--accel-scale", "9.80665"])
        check(p.returncode == 0, p.stderr)
        # An IMU on its own clock (+80 ms, 20 ppm): converted, drift measured, the offset warned about.
        bag_c, out_c = os.path.join(cli.root, "bag_clock"), os.path.join(cli.root, "converted_clock")
        write_bag(bag_c, frames[:3], imu_offset_ns=80_000_000, imu_ppm=20.0)
        p = convert(bag_c, out_c)
        check(p.returncode == 0, p.stderr)
        with open(os.path.join(out_c, "sequence.json")) as f:
            seq = json.load(f)
        st = seq["streams"]["imu0"]["stamps"]
        check(abs(st["drift_ppm"] - 20.0) < 1.0 and abs(st["stamp_minus_receive_ms"]["median"] - 79.1) < 0.2, st)
        check(any("cam0 vs imu0" in w and "different clocks" in w for w in seq["warnings"]), seq["warnings"])
        check("warning: cam0 vs imu0" in p.stdout, p.stdout)
        # mscal's time quality report on the imported recording carries the converter's findings and says
        # how wide the camera-IMU time-shift search must be (nothing assumed synchronised).
        cli("dataset", "import", out_c, "--reader", "euroc_asl", "--bind", "cam0=basler", "--bind", "imu0=openrtk330")
        out = cli("dataset", "timing", "latest")
        check("converted by rosbag2_camera_imu 1.7" in out and "finding: converter: cam0 vs imu0" in out, out)
        check("set the camera-IMU task's max_shift_s to at least 0.13 s" in out, out)
        rep = json.loads(cli("dataset", "timing", "latest", "--json"))
        check(rep["converter"]["streams"]["imu0"]["drift_ppm"] > 19, rep["converter"])
        # A clock stepped back 20 ms halfway: refused (named), accepted sorted with --allow-nonmonotonic.
        bag_s, out_s = os.path.join(cli.root, "bag_step"), os.path.join(cli.root, "converted_step")
        write_bag(bag_s, frames[:3], imu_step_back_at=1000)
        p = convert(bag_s, out_s)
        check(p.returncode != 0 and "go backwards 1 times" in p.stderr and "--allow-nonmonotonic" in p.stderr, p.stderr)
        p = convert(bag_s, out_s, ["--allow-nonmonotonic"])
        check(p.returncode == 0, p.stderr)
        with open(os.path.join(out_s, "sequence.json")) as f:
            seq = json.load(f)
        st = seq["streams"]["imu0"]["stamps"]
        check(st["backwards"] == 1 and st["largest_backwards_step_ms"] == 15.0, st)
        check(any("imu0: stamps went backwards 1 times" in w for w in seq["warnings"]), seq["warnings"])
        with open(os.path.join(out_s, "mav0", "imu0", "data.csv")) as f:
            stamps = [int(line.split(",")[0]) for line in f if not line.startswith("#")]
        check(stamps == sorted(stamps) and len(set(stamps)) == len(stamps), "stamps not sorted / repeated")
        # A missing topic is named.
        p = subprocess.run([sys.executable, "-I", CONVERT, "--bag", bag, "--out", out_g, "--imu", "/nope=imu0"]
                           + (["--pkgs", pkgs] if pkgs else []), capture_output=True, text=True)
        check(p.returncode != 0 and "/nope" in p.stderr, p.stderr)
        thermal_stretch(cli, frames)
        rig_flow(cli, frames)
        print("e2e_convert_rosbag2: OK")
        return 0
    finally:
        cli.cleanup()


if __name__ == "__main__":
    sys.exit(main())
