"""sensor_msgs/CameraInfo and /tf_static of a bag as external parameters (synthetic bags, known answers).

scripts/convert/rosbag_params.py extracts them, `mscal params import` keeps them. Checked:
- intrinsics and the composed sensor-to-sensor transforms (camera-IMU, LiDAR-camera, LiDAR-IMU) equal what the bag
  states, the direction checked by mapping a point, through a tree with intermediate frames;
- ambiguous bags (12 cases) and frame selections (6) are refused, nothing is written;
- imported parameters stay external: usable as a task input, never adopted, and a camera-IMU run on CameraInfo
  intrinsics that happen to be exactly right still validates Inconclusive (no validated area of use).

usage: test_rosbag_params.py <path to mscal>   (needs MSCAL_ROSBAGS_PKGS or an importable `rosbags`)
"""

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
    sys.path.append(pkgs)
try:
    from rosbags.rosbag2 import Writer
    from rosbags.typesys import Stores, get_typestore
except ImportError:
    print("rosbags not available (set MSCAL_ROSBAGS_PKGS); skipping")
    sys.exit(SKIP)
from rig_sim import R_CI_VEC, T_CI, board_texture, camera_pose, imu_at, render_pose, rod  # noqa: E402
from test_cli_synthetic import COLS, CX, CY, FX, FY, ROWS, SQ  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
EXTRACT = os.path.join(HERE, "..", "..", "scripts", "convert", "rosbag_params.py")
T0 = 1_700_000_000_000_000_000
TS = get_typestore(Stores.ROS2_HUMBLE)


def pose(rvec, t):
    M = np.eye(4)
    M[:3, :3], M[:3, 3] = rod(rvec), t
    return M


def quat(R):
    """xyzw of a rotation matrix (through the rotation vector)."""
    v = cv2.Rodrigues(R)[0].ravel()
    a = np.linalg.norm(v)
    return np.append(np.sin(a / 2) * v / a, np.cos(a / 2)) if a > 1e-12 else np.array([0, 0, 0, 1.0])


# base_link -> mount -> camera_optical; base_link -> imu_link; base_link -> lidar_top (p_parent = M p_child)
T_BASE_MOUNT = pose([0.1, -0.2, 0.3], [0.2, 0.0, 0.5])
T_MOUNT_CAM = pose([-1.2, 1.1, -1.3], [0.03, 0.01, -0.02])
T_BASE_CAM = T_BASE_MOUNT @ T_MOUNT_CAM
T_CAM_IMU = pose(R_CI_VEC, T_CI)
T_BASE_IMU = T_BASE_CAM @ T_CAM_IMU
T_BASE_LIDAR = pose([0.02, 0.01, 3.0], [0.0, 0.1, 0.9])
TREE = [("base_link", "mount", T_BASE_MOUNT), ("mount", "camera_optical", T_MOUNT_CAM), ("base_link", "imu_link", T_BASE_IMU),
        ("base_link", "lidar_top", T_BASE_LIDAR), ("map", "marker", np.eye(4))]


def info_msg(**change):
    v = {"k": [FX, 0, CX, 0, FY, CY, 0, 0, 1], "d": [0.0] * 5, "model": "plumb_bob", "size": (640, 480), "binning": 0,
         "roi": (0, 0, 0, 0), "frame": "camera_optical", **change}
    t = TS.types
    Info, Roi = t["sensor_msgs/msg/CameraInfo"], t["sensor_msgs/msg/RegionOfInterest"]
    h = t["std_msgs/msg/Header"](stamp=t["builtin_interfaces/msg/Time"](sec=T0 // 10**9, nanosec=0), frame_id=v["frame"])
    return Info(header=h, height=v["size"][1], width=v["size"][0], distortion_model=v["model"], d=np.array(v["d"], float),
                k=np.array(v["k"], float), r=np.eye(3).ravel(), p=np.zeros(12), binning_x=v["binning"], binning_y=v["binning"],
                roi=Roi(x_offset=v["roi"][0], y_offset=v["roi"][1], width=v["roi"][2], height=v["roi"][3], do_rectify=False))


def tf_msg(edges, scale_q=1.0):
    t = TS.types
    out = []
    for parent, child, M in edges:
        q = quat(M[:3, :3]) * scale_q
        out.append(t["geometry_msgs/msg/TransformStamped"](
            header=t["std_msgs/msg/Header"](stamp=t["builtin_interfaces/msg/Time"](sec=0, nanosec=0), frame_id=parent),
            child_frame_id=child,
            transform=t["geometry_msgs/msg/Transform"](
                translation=t["geometry_msgs/msg/Vector3"](x=float(M[0, 3]), y=float(M[1, 3]), z=float(M[2, 3])),
                rotation=t["geometry_msgs/msg/Quaternion"](x=float(q[0]), y=float(q[1]), z=float(q[2]), w=float(q[3])))))
    return t["tf2_msgs/msg/TFMessage"](transforms=out)


def write_bag(path, infos=None, tfs=None):
    with Writer(path, version=8) as w:
        for topic, kind, msgs in (("/basler/camera_info", "sensor_msgs/msg/CameraInfo", infos), ("/tf_static", "tf2_msgs/msg/TFMessage", tfs)):
            if msgs:
                c = w.add_connection(topic, kind, typestore=TS)
                for i, m in enumerate(msgs):
                    w.write(c, T0 + i * 50_000_000, TS.serialize_cdr(m, kind))


def extract(bag, out, *what):
    return subprocess.run([sys.executable, "-I", EXTRACT, "--bag", bag, "--out", out, *what] + (["--pkgs", pkgs] if pkgs else []),
                          capture_output=True, text=True)


INFO, TF = ("--camera-info", "/basler/camera_info=cam0"), ("--tf-static",)


def refusals(cli):
    bad_parent = TREE + [("mount", "lidar_top", T_BASE_LIDAR)]
    conflict = TREE + [("base_link", "lidar_top", pose([0.02, 0.01, 3.0], [0.0, 0.1, 0.901]))]
    loop = [("a", "b", np.eye(4)), ("b", "a", np.eye(4))]
    cases = [
        ("uncalibrated", {"infos": [info_msg(k=[0] * 9)]}, INFO, "no calibration"),
        ("binning", {"infos": [info_msg(binning=2)]}, INFO, "binning"),
        ("roi", {"infos": [info_msg(roi=(100, 50, 400, 300))]}, INFO, "region of interest"),
        ("rational", {"infos": [info_msg(model="rational_polynomial", d=[0.0] * 8)]}, INFO, "rational_polynomial"),
        ("few_coefficients", {"infos": [info_msg(d=[])]}, INFO, "needs 5 coefficients"),
        ("changing", {"infos": [info_msg(), info_msg(k=[FX + 1, 0, CX, 0, FY, CY, 0, 0, 1])]}, INFO, "changes within the bag"),
        ("nan", {"infos": [info_msg(k=[float("nan"), 0, CX, 0, FY, CY, 0, 0, 1])]}, INFO, "not finite"),
        ("two_parents", {"tfs": [tf_msg(bad_parent)]}, TF, "two parents"),
        ("conflict", {"tfs": [tf_msg(conflict)]}, TF, "twice with different values"),
        ("not_unit", {"tfs": [tf_msg(TREE, scale_q=1.1)]}, TF, "not a rotation"),
        ("loop", {"tfs": [tf_msg(loop)]}, TF, "loop"),
        ("no_topic", {"infos": [info_msg()]}, TF, "is not in the bag"),
    ]
    for name, content, what, expect in cases:
        bag, out = os.path.join(cli.root, "bad_" + name), os.path.join(cli.root, "bad_out_" + name)
        write_bag(bag, **content)
        p = extract(bag, out, *what)
        check(p.returncode == 2 and expect in p.stderr, (name, p.returncode, p.stderr))
        check(not os.path.exists(out), f"{name}: files were written")
        print(f"  {name:17s} refused: {p.stderr.strip()}")


def fails(cli, *args):
    p = subprocess.run([cli.binary, *args], env=dict(os.environ, MSCAL_WORKSPACE=cli.ws), capture_output=True, text=True)
    check(p.returncode != 0, args)
    return p.stdout + p.stderr


def parameter_set(cli, text):
    """The imported parameter set whose id the command printed."""
    pid = text.split()[0]
    for folder, _, names in os.walk(cli.ws):
        for n in names:
            if n.endswith(".json"):
                with open(os.path.join(folder, n)) as f:
                    try:
                        j = json.load(f)
                    except ValueError:
                        continue
                if isinstance(j, dict) and j.get("id") == pid:
                    return pid, j
    raise AssertionError(f"no record of {pid}")


def camera_imu_stays_inconclusive(cli, intrinsics_id, tf_ids):
    """CameraInfo intrinsics that are exactly right, as the input of a good camera-IMU recording."""
    root, length = os.path.join(cli.root, "rec"), 12.0
    cam = os.path.join(root, "mav0", "cam0")
    os.makedirs(os.path.join(cam, "data"))
    os.makedirs(os.path.join(root, "mav0", "imu0"))
    tex, A = board_texture()
    with open(os.path.join(cam, "data.csv"), "w") as f:
        f.write("#timestamp [ns],filename\n")
        for i in range(int(length * 20)):
            t = T0 + i * 50_000_000
            cv2.imwrite(os.path.join(cam, "data", f"{t}.png"), render_pose(tex, A, *camera_pose(i * 0.05)))
            f.write(f"{t},{t}.png\n")
    with open(os.path.join(root, "mav0", "imu0", "data.csv"), "w") as f:
        f.write("#timestamp [ns],wx,wy,wz,ax,ay,az\n")
        for k in range(int(length * 200)):
            w, a = imu_at(k / 200.0)
            f.write(",".join([str(T0 + k * 5_000_000)] + [f"{x:.17g}" for x in (*w, *a)]) + "\n")
    cli("dataset", "import", root, "--reader", "euroc_asl", "--bind", "cam0=cam", "--bind", "imu0=imu")
    target = json.dumps({"type": "checkerboard", "rows": ROWS, "cols": COLS, "square_size_m": SQ})
    cli("task", "create", "--kind", "camera_imu", "--sensor", "cam", "--sensor", "imu", "--dataset", "latest",
        "--set", f"target={target}", "--input", f"intrinsics={intrinsics_id}")
    cli("run", "latest")
    run = cli.latest_run()
    check(run["status"] == "succeeded", run["message"])
    check(run["diagnostics"]["intrinsics_area_of_use"]["source"] == "none", run["diagnostics"]["intrinsics_area_of_use"])
    R, t = np.array(run["result"]["T_cam_imu"]["rotation"]), np.array(run["result"]["T_cam_imu"]["translation"])
    rot = np.degrees(np.linalg.norm(cv2.Rodrigues(R.T @ T_CAM_IMU[:3, :3])[0]))
    check(rot < 0.5 and np.linalg.norm(t - T_CI) < 0.02, (rot, t))
    out = cli("validate", "latest", expect=None)
    check(": inconclusive" in out.splitlines()[0], out)
    fails(cli, "adopt", "latest", "--yes")  # Inconclusive: not adoptable as validated
    for pid in [intrinsics_id, *tf_ids]:
        fails(cli, "adopt", pid, "--yes")  # an external parameter set is not a run
    print(f"camera-IMU on CameraInfo intrinsics: {rot:.3f} deg / {1e3 * np.linalg.norm(t - T_CI):.1f} mm, area of use 'none' -> inconclusive, not adoptable")


def main():
    cli = Cli(sys.argv[1], "rosbag_params")
    try:
        bag, out = os.path.join(cli.root, "bag"), os.path.join(cli.root, "params")
        # Two latched publishers, one of which repeats an edge (allowed when identical); leading '/' as in ROS 1.
        write_bag(bag, [info_msg(roi=(0, 0, 640, 480)) for _ in range(3)], [tf_msg(TREE[:3]), tf_msg([("/base_link", "/mount", T_BASE_MOUNT)] + TREE[3:])])
        p = extract(bag, out, *INFO, *TF)
        check(p.returncode == 0, p.stderr)
        print(p.stdout)
        cli("init", cli.ws, "--name", "bag parameters")
        for s, role in (("cam", "camera"), ("imu", "imu"), ("lidar", "lidar")):
            cli("sensor", "add", s, "--role", role)
        intr, rec = parameter_set(cli, cli("params", "import", os.path.join(out, "cam0_camera_info.yaml"), "--kind", "camera_intrinsics",
                                           "--sensor", "cam", "--source-type", "prior_system"))
        k = rec["values"]["intrinsics"]
        check([k["fx"], k["fy"], k["cx"], k["cy"]] == [FX, FY, CX, CY] and rec["source"]["format"] == "ros_camera_info", rec)
        check(rec["frames"]["frame_id"] == "camera_optical", rec["frames"])
        tf = os.path.join(out, "tf_static.yaml")
        ids = []
        for kind, sensors, select, key, want in (
                ("camera_imu", ("cam", "imu"), "camera=camera_optical,imu=imu_link", "T_cam_imu", T_CAM_IMU),
                ("lidar_camera", ("cam", "lidar"), "camera=camera_optical,lidar=lidar_top", "T_cam_lidar", np.linalg.inv(T_BASE_CAM) @ T_BASE_LIDAR),
                ("lidar_imu", ("lidar", "imu"), "imu=imu_link,lidar=lidar_top", "T_lidar_imu", np.linalg.inv(T_BASE_LIDAR) @ T_BASE_IMU)):
            pid, rec = parameter_set(cli, cli("params", "import", tf, "--kind", kind, "--sensor", sensors[0], "--sensor", sensors[1],
                                              "--select", select, "--source-type", "prior_system"))
            ids.append(pid)
            T = rec["values"][key]
            x = np.array([0.31, -1.7, 4.2])  # one point, both ways of getting there
            d = np.array(T["rotation"]) @ x + T["translation"] - (want[:3, :3] @ x + want[:3, 3])
            check(np.abs(d).max() < 1e-9, (kind, d))
            check("timeshift_cam_imu_s" not in rec["values"] and "unknown" in rec["frames"]["time"], rec)
            check(rec["source"]["format"] == "ros_tf_static", rec["source"])
        for select, expect in (("", "select the two sensors"), ("camera=camera_optical", "select the two sensors"),
                               ("camera=nope,imu=imu_link", "no frame 'nope'"), ("camera=marker,imu=imu_link", "not connected"),
                               ("camera=imu_link,imu=imu_link", "both sensors"), ("cam=camera_optical,imu=imu_link", "select the two sensors")):
            msg = fails(cli, "params", "import", tf, "--kind", "camera_imu", "--sensor", "cam", "--sensor", "imu", "--select", select,
                        "--source-type", "prior_system")
            check(expect in msg, (select, msg))
        refusals(cli)
        camera_imu_stays_inconclusive(cli, intr, ids)
        print("e2e_rosbag_params: OK")
        return 0
    finally:
        cli.cleanup()


if __name__ == "__main__":
    sys.exit(main())
