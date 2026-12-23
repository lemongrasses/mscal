"""How alike neighbouring pictures err: the turning of the camera between two pictures against the gyro's, for pictures 1, 2, 5, 10 and 20 apart. The same for the rig and for a simulation.
Corners, poses and IMU samples: a dump of camimu_tool (the program's search and pose, the intrinsics given to it). From the calibration only R_ci, the gyro bias and the time shift are used:
of a run's JSON (rig; there is no truth), or of a truth file (simulation; the bias is then the one put in). Each pair: gyro less its bias, straight between samples, turned up in steps of at most 5 ms; the angle of what is
left between the two turnings. Every pair counts whose pictures are at most 1.3 times the nominal time apart; nothing is left out as wrong. The number is the middle of all pairs.
usage: e38_neighbours.py <dump.json> <run.json|truth.json> [bias x y z] [shift added, ms]"""
import json, sys
import numpy as np
from scipy.spatial.transform import Rotation as Rot
SPACING = (1, 2, 5, 10, 20)

def calibration(path, bias=(0, 0, 0)):
    d = json.load(open(path))
    if "R_cam_imu" in d: return np.array(d["R_cam_imu"]), np.array(bias, float), d["timeshift_cam_imu_s"]
    r = (d[-1] if isinstance(d, list) else d)["result"]
    return np.array(r["T_cam_imu"]["rotation"]), np.array(r["gyro_bias_rad_s"]), r["timeshift_cam_imu_s"]

def measure(dump, R_ci, bias, shift, frame_dt=.05):
    imu = np.array(dump["imu"]); t = imu[:, 0]; w = imu[:, 1:4] - bias
    T = np.array([p["t"] for p in dump["poses"]]); R = np.array([p["R_ct"] for p in dump["poses"]]); out = []
    for k in SPACING:
        e = []
        for i in range(len(T) - k):
            j = i + k
            if T[j] - T[i] > 1.3 * k * frame_dt: continue
            g = np.linspace(T[i] + shift, T[j] + shift, max(3, int((T[j] - T[i]) / .005) + 2)); m = .5 * (g[1:] + g[:-1])
            Q = np.eye(3)
            for q in Rot.from_rotvec(np.stack([np.interp(m, t, w[:, a]) for a in range(3)], 1) * np.diff(g)[:, None]).as_matrix(): Q = Q @ q
            C = R_ci.T @ R[i] @ R[j].T @ R_ci
            e.append(np.degrees(np.linalg.norm(Rot.from_matrix(C.T @ Q).as_rotvec())))
        out.append((float(np.median(e)) if e else float("nan"), len(e)))
    return out

if __name__ == "__main__":
    a = sys.argv[1:]; b = [float(x) for x in a[2:5]] if len(a) >= 5 else (0, 0, 0); R, b, s = calibration(a[1], b); s += float(a[5]) / 1e3 if len(a) > 5 else 0
    d = json.load(open(a[0])); print(a[0].split("/")[-1], " ".join(f"{k}: {v:.3f} ({n})" for k, (v, n) in zip(SPACING, measure(d, R, b, s))))
