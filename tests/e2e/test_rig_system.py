"""System test of the offline rig flow (docs/guide/rig-recording.md) on a synthetic rosbag2 with a known answer
(synthetic evidence, not a real rig).

One bag with the rig's topics: an intrinsics stretch (board shown in 30 poses reaching the image edges, IMU at rest)
and a camera-IMU stretch (camera and IMU on one rigid body moving in front of the board, IMU 200 Hz from the same
trajectory, known T_cam_imu, IMU header stamps 15 ms ahead of the camera's). Flow through the real tools:
convert each window -> import -> dataset timing -> intrinsics (validated within a declared r <= 250 px, smaller
than the camera-IMU stretch's corner reach) -> adopt -> review camera-imu -> camera_imu -> validate -> adopt ->
export -> params import of the exported camchain-imucam.

Checks: the review counts the corners and frames the run uses; the run excludes corners beyond the validated area
(the first end-to-end exercise of the exclusion: no real recording reached beyond its area) and still recovers
T_cam_imu and the clock offset (Kalibr convention t_imu = t_cam + shift: IMU stamps ahead -> positive shift); the
validation passes formally; the export says where the intrinsics were used and imports back with the same values.

usage: test_rig_system.py <path to mscal>   (needs MSCAL_ROSBAGS_PKGS or an importable `rosbags`)
"""

import glob
import json
import math
import os
import re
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
from test_cli_synthetic import COLS, CX, CY, FX, FY, ROWS, SQ, render  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
CONVERT = os.path.join(HERE, "..", "..", "scripts", "convert", "rosbag2_camera_imu.py")
T0 = 1_700_000_000_000_000_000
K = np.array([[FX, 0, CX], [0, FY, CY], [0, 0, 1]])
R_CI_VEC = np.array([0.3, -0.2, 1.5])  # T_cam_imu rotation (Rodrigues), as tests/unit/test_camera_imu_area.cpp
T_CI = np.array([0.05, -0.03, 0.02])   # T_cam_imu translation [m]
G_W = np.array([0.0, 9.81, 0.0])       # gravity in the board frame
IMU_AHEAD_NS = 15_000_000              # IMU header stamps ahead of the camera's
INTR_S, MOVE_S, MOVE_LEN_S = 15.0, 15.0, 13.0  # intrinsics stretch [0, 15) s, camera-IMU stretch [15, 28) s
AREA_PX = 250


def rod(v):
    return cv2.Rodrigues(np.asarray(v, dtype=np.float64))[0]


def camera_pose(t):
    """Camera in the board frame (R_wc, p_wc): in front of the board, rotating about every axis."""
    tau = 2 * math.pi
    centre = np.array([4 * SQ, 2.5 * SQ, 0])
    p = centre + np.array([0.06 * math.sin(tau * 0.21 * t), 0.05 * math.sin(tau * 0.17 * t + 1),
                           -0.45 + 0.06 * math.sin(tau * 0.13 * t + 2)])
    R = rod([0.18 * math.sin(tau * 0.5 * t), 0.18 * math.sin(tau * 0.37 * t + 1), 0.3 * math.sin(tau * 0.29 * t + 2)])
    return R, p


def imu_at(t):
    """Gyro and specific force of the IMU rigidly attached to the camera (IMU axes)."""
    h = 1e-3
    Ra, pa = camera_pose(t - h)
    Rb, pb = camera_pose(t + h)
    R, p = camera_pose(t)
    w_c = cv2.Rodrigues(Ra.T @ Rb)[0].ravel() / (2 * h)
    pi_a, pi_b, pi = pa + Ra @ T_CI, pb + Rb @ T_CI, p + R @ T_CI
    acc_w = (pi_a + pi_b - 2 * pi) / (h * h)
    R_ci = rod(R_CI_VEC)
    return R_ci.T @ w_c, (R @ R_ci).T @ (acc_w - G_W)


def board_texture(px=40, m=1):
    tex = np.full(((ROWS + 1 + 2 * m) * px, (COLS + 1 + 2 * m) * px), 255, np.uint8)
    for r in range(ROWS + 1):
        for c in range(COLS + 1):
            if (r + c) % 2 == 0:
                tex[(r + m) * px:(r + m + 1) * px, (c + m) * px:(c + m + 1) * px] = 0
    s = SQ / px
    off = s * 0.5 - (1 + m) * SQ
    return tex, np.array([[s, 0, off], [0, s, off], [0, 0, 1]])  # texture pixel -> board metres (inner corner 0 at 0)


def render_pose(tex, A, R_wc, p_wc):
    R_cw, t = R_wc.T, -R_wc.T @ p_wc
    H = K @ np.column_stack([R_cw[:, 0], R_cw[:, 1], t]) @ A
    return cv2.warpPerspective(tex, H, (640, 480), flags=cv2.INTER_LINEAR, borderValue=128)


def write_bag(path, intrinsics_frames):
    ts = get_typestore(Stores.ROS2_HUMBLE)
    Image, Imu = ts.types["sensor_msgs/msg/Image"], ts.types["sensor_msgs/msg/Imu"]
    Header, Time = ts.types["std_msgs/msg/Header"], ts.types["builtin_interfaces/msg/Time"]
    Vec3, Quat = ts.types["geometry_msgs/msg/Vector3"], ts.types["geometry_msgs/msg/Quaternion"]
    cov = np.zeros(9, dtype=np.float64)
    tex, A = board_texture()
    imgs = [cv2.imread(f, cv2.IMREAD_GRAYSCALE) for f in intrinsics_frames]

    def header(t, frame):
        return Header(stamp=Time(sec=t // 1_000_000_000, nanosec=t % 1_000_000_000), frame_id=frame)

    def image(t, g):
        return Image(header=header(t, "basler"), height=g.shape[0], width=g.shape[1], encoding="mono8", is_bigendian=0,
                     step=g.shape[1], data=g.reshape(-1).astype(np.uint8))

    msgs = []
    with Writer(path, version=8) as w:
        cam = w.add_connection("/basler/image_raw", Image.__msgtype__, typestore=ts)
        imu = w.add_connection("/openrtk330/imu/data_raw", Imu.__msgtype__, typestore=ts)
        n_frames = int((INTR_S + MOVE_LEN_S) * 20)
        for i in range(n_frames):  # camera 20 Hz; receive time 3 ms after the header stamp
            s = i * 0.05
            t = T0 + i * 50_000_000
            if s < INTR_S:
                g = imgs[min(i // 10, len(imgs) - 1)]  # each intrinsics pose held for 0.5 s
            else:
                g = render_pose(tex, A, *camera_pose(s - MOVE_S))
            msgs.append((t + 3_000_000, cam, ts.serialize_cdr(image(t, g), Image.__msgtype__)))
        for k in range(int((INTR_S + MOVE_LEN_S) * 200)):  # IMU 200 Hz, own clock IMU_AHEAD_NS ahead
            s = k / 200.0
            t_host = T0 + k * 5_000_000
            if s < INTR_S:
                wv, a = np.zeros(3), -(camera_pose(0.0)[0] @ rod(R_CI_VEC)).T @ G_W  # at rest: specific force -g
            else:
                wv, a = imu_at(s - MOVE_S)
            m = Imu(header=header(t_host + IMU_AHEAD_NS, "imu_link"), orientation=Quat(x=0.0, y=0.0, z=0.0, w=1.0),
                    orientation_covariance=cov,
                    angular_velocity=Vec3(x=float(wv[0]), y=float(wv[1]), z=float(wv[2])), angular_velocity_covariance=cov,
                    linear_acceleration=Vec3(x=float(a[0]), y=float(a[1]), z=float(a[2])), linear_acceleration_covariance=cov)
            msgs.append((t_host + 1_000_000, imu, ts.serialize_cdr(m, Imu.__msgtype__)))
        for t, c, data in sorted(msgs, key=lambda x: x[0]):
            w.write(c, t, data)


def convert(bag, out, start, duration, imu=True, every=1):
    cmd = [sys.executable, "-I", CONVERT, "--bag", bag, "--out", out, "--image", "/basler/image_raw=cam0",
           "--start", str(start), "--duration", str(duration), "--every", str(every)]
    if imu:
        cmd += ["--imu", "/openrtk330/imu/data_raw=imu0"]
    if pkgs:
        cmd += ["--pkgs", pkgs]
    p = subprocess.run(cmd, capture_output=True, text=True)
    check(p.returncode == 0, p.stderr)
    with open(os.path.join(out, "sequence.json")) as f:
        return json.load(f)


def slot_of(cli, kind):
    for line in cli("status").splitlines():
        if line.startswith(kind + ":"):
            return line.strip()
    raise AssertionError(f"no {kind} slot in status")


def task_of(cli, kind):
    for line in cli("task", "list").splitlines():
        if f" {kind} " in f" {line} ":
            return line.split()[0]
    raise AssertionError(f"no {kind} task")


def angle_deg(Ra, Rb):
    return math.degrees(np.linalg.norm(cv2.Rodrigues(np.asarray(Ra).T @ np.asarray(Rb))[0]))


def main():
    cli = Cli(sys.argv[1], "rig_system")
    try:
        frames_dir = os.path.join(cli.root, "frames")
        os.makedirs(frames_dir)
        render(frames_dir)
        bag = os.path.join(cli.root, "rig_bag")
        write_bag(bag, sorted(glob.glob(os.path.join(frames_dir, "*.png"))))
        # Two windows of one bag: intrinsics (every 10th frame: one per board pose), camera-IMU.
        seq_i = convert(bag, os.path.join(cli.root, "w_intrinsics"), 0.0, INTR_S, imu=False, every=10)
        check(seq_i["streams"]["cam0"]["messages"] == 30, seq_i["streams"]["cam0"])
        seq_m = convert(bag, os.path.join(cli.root, "w_camera_imu"), MOVE_S + 0.5, MOVE_LEN_S - 1.0)
        check(seq_m["warnings"] == [], seq_m["warnings"])  # 15 ms apart: within the default search window
        cli("init", cli.ws)
        cli("sensor", "add", "basler", "--role", "camera")
        cli("sensor", "add", "openrtk330", "--role", "imu")
        cli("dataset", "import", os.path.join(cli.root, "w_intrinsics"), "--reader", "euroc_asl", "--bind", "cam0=basler")
        target = json.dumps({"type": "checkerboard", "rows": ROWS, "cols": COLS, "square_size_m": SQ})
        cli("task", "create", "--sensor", "basler", "--dataset", "latest", "--set", f"target={target}")
        cli("run", "latest")
        task_i = task_of(cli, "camera_intrinsics")
        # Validated within a declared area smaller than the camera-IMU stretch's corner reach.
        cli("task", "acceptance", task_i, "--threshold", f"radial_coverage={AREA_PX}")
        out = cli("validate", "latest")
        check(": passed" in out.splitlines()[0], out)
        cli("adopt", "latest", "--yes")
        intr = cli.latest_run()["result"]["intrinsics"]
        print(f"intrinsics: fx {intr['fx']:.2f} fy {intr['fy']:.2f} cx {intr['cx']:.2f} cy {intr['cy']:.2f} "
              f"(rendered 500 500 320 240); area r <= {AREA_PX} px declared on the intrinsics task and checked by "
              "its validation (radial_coverage passed), hence a validated area for camera-IMU")

        cli("dataset", "import", os.path.join(cli.root, "w_camera_imu"), "--reader", "euroc_asl", "--bind", "cam0=basler",
            "--bind", "imu0=openrtk330")
        out_t = cli("dataset", "timing", "latest")
        check("finding: converter:" not in out_t, out_t)
        out_r = cli("review", "camera-imu", "latest", "--target", target)
        check("enough: the recording meets these indicators" in out_r, out_r)
        m = re.search(r"intrinsics area of use: r <= (\d+) px \(validated\); (\d+) of (\d+) frames with the target keep "
                      r">= 12 corners inside it; (\d+) corners inside, (\d+) beyond", out_r)
        check(m is not None, out_r)
        review_frames, review_detected, review_beyond = int(m.group(2)), int(m.group(3)), int(m.group(5))

        cli("task", "create", "--kind", "camera_imu", "--sensor", "basler", "--sensor", "openrtk330", "--dataset", "latest",
            "--set", f"target={target}")
        cli("run", "latest")
        run = cli.latest_run()
        check(run["status"] == "succeeded", run["message"])
        a = run["diagnostics"]["intrinsics_area_of_use"]
        check(a["source"] == "validated" and a["radius_px"] == AREA_PX, a)
        check(a["corners_excluded"] > 0, f"no corner beyond the area: the test does not exercise the exclusion ({a})")
        check(a["max_corner_radius_used_px"] <= AREA_PX + 1e-6, a)
        check(run["inputs"][0]["area_of_use"]["radius_px"] == AREA_PX, run["inputs"][0])
        # The review counted what the run uses.
        check(review_beyond == a["corners_excluded"] and review_detected == a["views_detected"]
              and review_frames == a["views_detected"] - a["views_excluded"], (m.group(0), a))
        T = run["result"]["T_cam_imu"]
        rot = angle_deg(rod(R_CI_VEC), T["rotation"])
        dt_mm = 1e3 * float(np.linalg.norm(np.array(T["translation"]) - T_CI))
        shift_ms = run["result"]["timeshift_cam_imu_s"] * 1e3
        print(f"camera-IMU: {a['corners_excluded']} corners beyond r <= {AREA_PX} px excluded ({a['corners_used']} used, "
              f"{a['views_posed']} views posed); rotation {rot:.3f} deg, translation {dt_mm:.1f} mm from the known "
              f"T_cam_imu; time shift {shift_ms:.2f} ms (IMU stamps {IMU_AHEAD_NS / 1e6:.0f} ms ahead)")
        # Known-answer tolerances of the linear method on synthetic data (as test_camera_imu_area).
        check(rot < 0.5 and dt_mm < 20.0, (rot, dt_mm))
        check(abs(shift_ms - IMU_AHEAD_NS / 1e6) < 2.0, f"time shift {shift_ms:.2f} ms, expected +{IMU_AHEAD_NS / 1e6:.0f}")
        out = cli("validate", "latest")
        check(": passed" in out.splitlines()[0], out)
        check(f"r <= {AREA_PX} px" in out or f"{AREA_PX} px" in out, out)
        cli("adopt", "latest", "--yes")

        # Export and import back: same values, the area of use stated.
        exp = os.path.join(cli.root, "export")
        cli("export", "--slot", slot_of(cli, "camera_imu"), "--out", exp)
        with open(os.path.join(exp, "camchain-imucam.yaml")) as f:
            camchain = f.read()
        check(f"# intrinsics used within r <= {AREA_PX} px" in camchain, camchain)
        with open(os.path.join(exp, "calibration.json")) as f:
            inputs = json.load(f)["provenance"]["inputs"]
        check(any((i.get("area_of_use") or {}).get("radius_px") == AREA_PX for i in inputs), inputs)
        cli("params", "import", os.path.join(exp, "camchain-imucam.yaml"), "--kind", "camera_imu", "--sensor", "basler",
            "--sensor", "openrtk330", "--source-type", "prior_system", "--description", "mscal export round trip")
        params = [json.load(open(p)) for p in glob.glob(os.path.join(cli.ws, "params", "*.json"))]
        check(len(params) == 1, params)
        v = params[0]["values"]
        check(np.allclose(v["T_cam_imu"]["rotation"], T["rotation"], atol=1e-9)
              and np.allclose(v["T_cam_imu"]["translation"], T["translation"], atol=1e-9)
              and abs(v["timeshift_cam_imu_s"] - run["result"]["timeshift_cam_imu_s"]) < 1e-12, (v, T))
        print("rig system (synthetic): bag -> 2 windows -> convert -> import -> timing -> intrinsics (area 250 px) -> "
              "review -> camera_imu -> validate -> adopt -> export -> params import: OK")
    finally:
        cli.cleanup()


if __name__ == "__main__":
    main()
