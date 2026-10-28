"""Reference calibrations of the public datasets and the comparison metrics of the benchmark
(docs/evidence/benchmark_plan.md). None of these references is ground truth: they are published
calibrations made by a calibration tool (Kalibr, the KITTI toolbox, the Hilti provider)."""
import numpy as np
import yaml

# ---------------------------------------------------------------- small helpers


def rot_deg(Ra, Rb):
    return float(np.degrees(np.arccos(np.clip((np.trace(Ra.T @ Rb) - 1) / 2, -1, 1))))


def mat4(R, t):
    M = np.eye(4)
    M[:3, :3] = np.asarray(R, float)
    M[:3, 3] = np.asarray(t, float).reshape(3)
    return M


def from_result(T):
    """{"rotation": 3x3, "translation": 3} as a 4x4 matrix."""
    return mat4(T["rotation"], T["translation"])


def pose_error(T_est, T_ref):
    """Rotation [deg], translation [m] and its axes (estimate - reference)."""
    dt = T_est[:3, 3] - T_ref[:3, 3]
    return {"rot_deg": rot_deg(T_est[:3, :3], T_ref[:3, :3]), "trans_m": float(np.linalg.norm(dt)), "dt_m": dt.tolist()}


def quat_xyzw(q):
    x, y, z, w = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def kitti_calib(path):
    out = {}
    for line in open(path):
        k, _, v = line.partition(":")
        try:
            out[k.strip()] = np.array([float(x) for x in v.split()])
        except ValueError:
            pass
    return out


# ---------------------------------------------------------------- camera models
# A camera: {"model": "radtan" | "equi", "K": 3x3, "D": coefficients, "size": (w, h), "source": str}


def cam_from_result(r):
    i, d = r["intrinsics"], r["distortion"]
    K = np.array([[i["fx"], 0, i["cx"]], [0, i["fy"], i["cy"]], [0, 0, 1]])
    model = "equi" if "equi" in r.get("model", "") or d.get("model") in ("equidistant", "equi") else "radtan"
    return {"model": model, "K": K, "D": np.array(d["coefficients"], float), "size": (r["width"], r["height"])}


def cam_euroc(sensor_yaml):
    s = yaml.safe_load(open(sensor_yaml))
    fx, fy, cx, cy = s["intrinsics"]
    return {"model": "radtan", "K": np.array([[fx, 0, cx], [0, fy, cy], [0, 0, 1]]), "D": np.array(s["distortion_coefficients"]),
            "size": tuple(s["resolution"]), "source": sensor_yaml}


def cam_kalibr(camchain, cam):
    c = yaml.safe_load(open(camchain))[cam]
    fx, fy, cx, cy = c["intrinsics"]
    model = "equi" if c["distortion_model"] == "equidistant" else "radtan"
    return {"model": model, "K": np.array([[fx, 0, cx], [0, fy, cy], [0, 0, 1]]), "D": np.array(c["distortion_coeffs"]),
            "size": tuple(c["resolution"]), "source": f"{camchain} {cam}"}


def cam_kitti(cam_to_cam, idx):
    c = kitti_calib(cam_to_cam)
    return {"model": "radtan", "K": c[f"K_{idx}"].reshape(3, 3), "D": c[f"D_{idx}"], "size": tuple(int(x) for x in c[f"S_{idx}"]),
            "source": f"{cam_to_cam} K_{idx}/D_{idx}"}


def cam_opencv_yml(path, size):
    """OpenCV FileStorage calibration (K/D or camera_matrix/distortion_coefficients); `size` (w, h) when
    the file does not store it."""
    import cv2
    fs = cv2.FileStorage(path, cv2.FILE_STORAGE_READ)
    K = (fs.getNode("K") if not fs.getNode("K").empty() else fs.getNode("camera_matrix")).mat()
    D = (fs.getNode("D") if not fs.getNode("D").empty() else fs.getNode("distortion_coefficients")).mat().reshape(-1)
    return {"model": "radtan", "K": K, "D": D, "size": tuple(size), "source": path}


def _equi_theta_d(theta, k):
    t2 = theta * theta
    return theta * (1 + k[0] * t2 + k[1] * t2 ** 2 + k[2] * t2 ** 3 + k[3] * t2 ** 4)


def _unproject(cam, px):
    """Unit bearing vectors of pixels."""
    K = cam["K"]
    if cam["model"] == "equi":  # exact equidistant (Kannala-Brandt): theta_d = |m|, Newton for theta
        m = np.column_stack([(px[:, 0] - K[0, 2]) / K[0, 0], (px[:, 1] - K[1, 2]) / K[1, 1]])
        rd = np.linalg.norm(m, axis=1)
        k = cam["D"][:4]
        theta = rd.copy()
        for _ in range(50):
            t2 = theta * theta
            f = _equi_theta_d(theta, k) - rd
            df = 1 + 3 * k[0] * t2 + 5 * k[1] * t2 ** 2 + 7 * k[2] * t2 ** 3 + 9 * k[3] * t2 ** 4
            theta = theta - f / df
        s = np.where(rd > 1e-12, np.sin(theta) / np.maximum(rd, 1e-12), 1.0)
        return np.column_stack([m[:, 0] * s, m[:, 1] * s, np.cos(theta)])
    import cv2  # iterative, tight criteria: the default 5 iterations are inaccurate at EuRoC's distortion
    crit = (cv2.TERM_CRITERIA_COUNT | cv2.TERM_CRITERIA_EPS, 200, 1e-12)
    xy = cv2.undistortPointsIter(px.reshape(-1, 1, 2).astype(np.float64), K, cam["D"].reshape(-1, 1), None, None, crit).reshape(-1, 2)
    b = np.column_stack([xy, np.ones(len(xy))])
    return b / np.linalg.norm(b, axis=1, keepdims=True)


def _project(cam, b):
    K = cam["K"]
    if cam["model"] == "equi":
        r = np.linalg.norm(b[:, :2], axis=1)
        theta = np.arctan2(r, b[:, 2])
        s = np.where(r > 1e-12, _equi_theta_d(theta, cam["D"][:4]) / np.maximum(r, 1e-12), 1.0)
        return np.column_stack([K[0, 0] * b[:, 0] * s + K[0, 2], K[1, 1] * b[:, 1] * s + K[1, 2]])
    import cv2
    obj = (b[:, :3] / b[:, 2:3]).reshape(-1, 1, 3)
    p, _ = cv2.projectPoints(obj, np.zeros(3), np.zeros(3), K, cam["D"].reshape(-1, 1))
    return p.reshape(-1, 2)


def model_difference(ref, est, frac=0.9, nx=32, ny=20):
    """Pixel difference between two camera models over the central `frac` of the reference image:
    unproject a grid with the reference, project with the estimate. RMS and max [px]. Grid points whose
    reference ray is 90 deg or more off the axis (fisheye image corners) are left out."""
    w, h = ref["size"]
    xs = np.linspace(w * (1 - frac) / 2, w * (1 + frac) / 2, nx)
    ys = np.linspace(h * (1 - frac) / 2, h * (1 + frac) / 2, ny)
    px = np.array([(x, y) for y in ys for x in xs])
    b = _unproject(ref, px)
    keep = b[:, 2] > 1e-3
    d = np.linalg.norm(_project(est, b[keep]) - px[keep], axis=1)
    return {"rms_px": float(np.sqrt(np.mean(d ** 2))), "max_px": float(d.max()), "grid_points": int(keep.sum())}


def intrinsics_error(est, ref):
    K, Kr = est["K"], ref["K"]
    out = {"dfx_pct": float((K[0, 0] - Kr[0, 0]) / Kr[0, 0] * 100), "dfy_pct": float((K[1, 1] - Kr[1, 1]) / Kr[1, 1] * 100),
           "dcx_px": float(K[0, 2] - Kr[0, 2]), "dcy_px": float(K[1, 2] - Kr[1, 2])}
    out.update(model_difference(ref, est))
    return out


# ---------------------------------------------------------------- extrinsics


def euroc_T_cam_imu(sensor_yaml):
    """EuRoC T_BS maps camera to body; the IMU's T_BS is identity, so T_cam_imu = T_BS^-1."""
    s = yaml.safe_load(open(sensor_yaml))
    return np.linalg.inv(np.array(s["T_BS"]["data"], float).reshape(4, 4))


def kalibr_T_cam_imu(camchain, cam):
    return np.array(yaml.safe_load(open(camchain))[cam]["T_cam_imu"], float)


def kitti_T_cam_velo(date_dir, idx):
    """T_camx_velo = T_x0 * T_0velo; R_0x/T_0x map cam0 coordinates to camera x (T_01 = -0.537 m)."""
    v = kitti_calib(f"{date_dir}/calib_velo_to_cam.txt")
    T0 = mat4(v["R"].reshape(3, 3), v["T"])
    if idx == "00":
        return T0
    c = kitti_calib(f"{date_dir}/calib_cam_to_cam.txt")
    return mat4(c[f"R_{idx}"].reshape(3, 3), c[f"T_{idx}"]) @ T0


def hilti_T_imu_lidar(calibration_yaml, imu):
    """Reference p_imu = T p_os_sensor for imu in {imu (Alphasense), os_imu, imu_adis}; ROS tf convention
    p_parent = R p_child + t, as checked in scripts/hilti/compare_lidar_imu.py."""
    s = yaml.safe_load(open(calibration_yaml))["sensors"]

    def T(e):
        return mat4(quat_xyzw(e["extrinsics"]["quaternion"]), e["extrinsics"]["translation"])

    T_imu_sensor = T(s["os_lidar"]) @ T(s["os_sensor"])
    return T_imu_sensor if imu == "imu" else np.linalg.inv(T(s[imu])) @ T_imu_sensor


# ---------------------------------------------------------------- IMU noise

TUM_IMU = {"gyro": {"N": 8.0e-5, "K": 2.2e-6}, "accel": {"N": 1.4e-3, "K": 8.6e-5}}  # TUM-VI page (from their Allan plots)


def imu_noise_error(r):
    out = {}
    for s in ("gyro", "accel"):
        for a in ("x", "y", "z"):
            ax = r[s]["axes"][a]
            for p in ("N", "K"):
                v = ax.get(p)
                out[f"{s}_{a}_{p}_ratio"] = (v / TUM_IMU[s][p]) if isinstance(v, (int, float)) else None
            out[f"{s}_{a}_B"] = ax.get("B")
    return out
