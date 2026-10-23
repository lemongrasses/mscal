"""rosbag2 -> ASL conversion (scripts/convert/rosbag2_camera_imu.py) on a synthetic bag, then the CLI flow on
the converted dataset (synthetic evidence). The bag mimics the rig's recording: /basler/image_raw (mono8
rendered checkerboard, header stamps 3 ms before the receive time), a Bayer frame, /openrtk330/imu/data_raw
(static, 200 Hz). Checks: header stamps used, images bit-exact, Bayer demosaiced, IMU units, g-units refusal,
camera intrinsics solved on the converted data.

usage: test_convert_rosbag2.py <path to mscal>   (needs MSCAL_ROSBAGS_PKGS or an importable `rosbags`)
"""

import glob
import json
import os
import subprocess
import sys

from mscal_e2e import SKIP, Cli, check

try:
    import cv2
    import numpy as np
except ImportError:
    print("python3 OpenCV not available; skipping")
    sys.exit(SKIP)
pkgs = os.environ.get("MSCAL_ROSBAGS_PKGS", "")
if pkgs:
    sys.path.append(pkgs)  # after the system packages (their numpy matches python3-opencv)
try:
    from rosbags.rosbag2 import Writer
    from rosbags.typesys import Stores, get_typestore
except ImportError:
    print("rosbags not available (set MSCAL_ROSBAGS_PKGS); skipping")
    sys.exit(SKIP)
from test_cli_synthetic import COLS, ROWS, SQ, render  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
CONVERT = os.path.join(HERE, "..", "..", "scripts", "convert", "rosbag2_camera_imu.py")
T0 = 1_700_000_000_000_000_000


def write_bag(path, frames, accel_g=False):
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
            t = T0 + k * 5_000_000
            a = np.array([0.0, 0.0, 9.81]) + rng.normal(0, 0.02, 3)
            if accel_g:
                a = a / 9.80665
            m = Imu(header=header(t, "imu_link"), orientation=Quat(x=0.0, y=0.0, z=0.0, w=1.0), orientation_covariance=cov,
                    angular_velocity=Vec3(x=float(rng.normal(0, 0.001)), y=0.0, z=0.0), angular_velocity_covariance=cov,
                    linear_acceleration=Vec3(x=float(a[0]), y=float(a[1]), z=float(a[2])), linear_acceleration_covariance=cov)
            msgs.append((t + 1_000_000, imu, ts.serialize_cdr(m, Imu.__msgtype__)))
        for t, c, data in sorted(msgs, key=lambda x: x[0]):
            w.write(c, t, data)


def convert(bag, out, extra=()):
    cmd = [sys.executable, "-I", CONVERT, "--bag", bag, "--out", out, "--image", "/basler/image_raw=cam0",
           "--image", "/basler_bayer/image_raw=cam1", "--imu", "/openrtk330/imu/data_raw=imu0", *extra]
    if pkgs:
        cmd += ["--pkgs", pkgs]
    return subprocess.run(cmd, capture_output=True, text=True)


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
        # mono8 images are bit-exact; the Bayer frame is demosaiced to colour.
        first = cv2.imread(os.path.join(out, "mav0", "cam0", "data", f"{T0}.png"), cv2.IMREAD_UNCHANGED)
        check(np.array_equal(first, cv2.imread(frames[0], cv2.IMREAD_GRAYSCALE)), "mono8 image changed")
        bayer = cv2.imread(os.path.join(out, "mav0", "cam1", "data", f"{T0}.png"), cv2.IMREAD_UNCHANGED)
        check(bayer.ndim == 3 and bayer.shape[2] == 3, "Bayer not demosaiced")
        check(seq["streams"]["cam1"]["encodings"] == ["bayer_rggb8"], seq["streams"]["cam1"])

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
        # A missing topic is named.
        p = subprocess.run([sys.executable, "-I", CONVERT, "--bag", bag, "--out", out_g, "--imu", "/nope=imu0"]
                           + (["--pkgs", pkgs] if pkgs else []), capture_output=True, text=True)
        check(p.returncode != 0 and "/nope" in p.stderr, p.stderr)
        print("e2e_convert_rosbag2: OK")
        return 0
    finally:
        cli.cleanup()


if __name__ == "__main__":
    sys.exit(main())
