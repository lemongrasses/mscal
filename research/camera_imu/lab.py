"""Research only: helpers around camimu_tool (docs/evidence/camera_imu_methods.md)."""
import copy, json, os, subprocess, sys, tempfile
from concurrent.futures import ThreadPoolExecutor
import numpy as np
from scipy.spatial.transform import Rotation as Rot

W = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
B = os.path.join(W, "build", "research")
TOOL = os.path.join(B, "camimu_tool")
DATA = os.environ.get("MSCAL_DATASETS", "")  # docs/datasets.md; only read
JOBS, THREADS = 4, 2  # 8 in all: the PC is shared

# p_cam = R p_imu + t. EuRoC: inverse of T_BS(cam0); TUM-VI 1024: Kalibr's camchain-imucam.
def reference(name):
    if name.startswith("euroc"):
        p = DATA + "/euroc/calibration_datasets/imu_april/mav0/cam0/sensor.yaml"
        d = [float(x) for x in open(p).read().split("data:")[1].split("]")[0].replace("[", "").split(",")]
        T = np.linalg.inv(np.array(d).reshape(4, 4))
        return T[:3, :3], T[:3, 3]
    if name.startswith("tum"):
        import glob, yaml
        p = glob.glob(DATA + "/tum_vi/extracted/reference/pinhole-equi-1024/pinhole-equi-1024/camchain-imucam-imucalib.yaml")[0]
        T = np.array(yaml.safe_load(open(p))["cam0"]["T_cam_imu"])
        return T[:3, :3], T[:3, 3]
    return None

def load(name):
    return json.load(open(os.path.join(B, "dump", name + ".json")))

def save(d, name):
    p = os.path.join(B, "dump", name + ".json")
    json.dump(d, open(p, "w"))
    return p

def solve(name, **opt):
    opt.setdefault("threads", THREADS)
    f = tempfile.NamedTemporaryFile("w", suffix=".json", dir=os.path.join(B, "out"), delete=False)
    json.dump(opt, f); f.close()
    try:
        r = subprocess.run(["nice", "-n", "10", TOOL, "solve", os.path.join(B, "dump", name + ".json"), f.name],
                           capture_output=True, text=True)
        return json.loads(r.stdout) if r.returncode == 0 else {"error": r.stderr.strip()[-200:]}
    finally:
        os.unlink(f.name)

def many(jobs):  # [(name, options)] -> results in order
    with ThreadPoolExecutor(JOBS) as ex:
        return list(ex.map(lambda j: solve(j[0], **j[1]), jobs))

def ang(A, B): return float(np.degrees(np.linalg.norm(Rot.from_matrix(np.array(A).T @ np.array(B)).as_rotvec())))
def cam_in_imu(x):  # position of the camera in IMU axes, cm: what the tape measure gives
    return -np.array(x["R_ci"]).T @ np.array(x["t_ci"]) * 100
def err(name, x):
    ref = reference(name)
    return (ang(ref[0], x["R_ci"]), float(np.linalg.norm(np.array(x["t_ci"]) - ref[1])) * 1000) if ref else (np.nan, np.nan)
def span(d): return d["poses"][0]["t"], d["poses"][-1]["t"]
def diff(a, b): return ang(a["R_ci"], b["R_ci"]), float(np.linalg.norm(np.array(a["t_ci"]) - np.array(b["t_ci"]))) * 1000, abs(a["shift_s"] - b["shift_s"]) * 1000
