"""lidar_camera on one KITTI raw calibration drive from several initial guesses, both rotation_from
methods; errors vs the date's calib_velo_to_cam (reference-tool comparison) and validation outcome.
Writes <work>/<drive>/candidates.json (name -> rotation, translation) for board_outline.py.

usage: python3 -I scripts/kitti/prior_sensitivity.py <mscal> <kitti extracted root> <work dir> <drive>

Priors: the axis prior with t = 0 (default), a rough mount prior t = (0, -0.08, -0.27) m, and four
perturbations of the mount prior (about 4 deg about fixed axes, 0.15 m).
"""
import glob
import json
import os
import shutil
import subprocess
import sys

import numpy as np

M, K, W, DRIVE = sys.argv[1:5]
DATE = DRIVE[:10]
TGT = 'target={"type":"checkerboard_set","square_size_m":0.0995}'
AXES = np.array([[0, -1, 0], [0, 0, -1], [1, 0, 0]], float)


def rodrigues(w):
    th = np.linalg.norm(w)
    if th < 1e-12:
        return np.eye(3)
    k = w / th
    Kx = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    return np.eye(3) + np.sin(th) * Kx + (1 - np.cos(th)) * Kx @ Kx


d4 = np.radians(4.0)
PRIORS = {"default": (AXES, [0, 0, 0]), "mount": (AXES, [0, -0.08, -0.27])}
for i, (w, dt) in enumerate([((d4, 0, 0), (0.15, 0, 0)), ((0, d4, 0), (0, 0.15, 0)), ((0, 0, d4), (0, 0, 0.15)),
                             ((-d4 / 1.7, d4 / 1.7, -d4 / 1.7), (-0.1, -0.1, -0.1))]):
    PRIORS[f"mount_p{i + 1}"] = (rodrigues(np.array(w)) @ AXES, list(np.array([0, -0.08, -0.27]) + dt))


def calib(path):
    out = {}
    for line in open(path):
        k, _, v = line.partition(":")
        try:
            out[k.strip()] = np.array([float(x) for x in v.split()])
        except ValueError:
            pass
    return out


ws = os.path.join(W, DRIVE)
shutil.rmtree(ws, ignore_errors=True)
env = dict(os.environ, MSCAL_WORKSPACE=ws)
run = lambda *a: subprocess.run([M, *a], env=env, capture_output=True, text=True)
run("init", ws)
run("sensor", "add", "cam0", "--role", "camera")
run("sensor", "add", "velo", "--role", "lidar")
r = run("dataset", "import", f"{K}/{DATE}/{DRIVE}_extract", "--bind", "image_00=cam0", "--bind", "velodyne_points=velo")
if r.returncode:
    sys.exit(f"import failed: {r.stderr}")
run("params", "import", f"{K}/{DATE}/calib_cam_to_cam.txt", "--format", "kitti_cam_to_cam", "--kind", "camera_intrinsics",
    "--sensor", "cam0", "--select", "00", "--source-type", "reference_dataset", "--description",
    f"KITTI raw {DATE} calib_cam_to_cam.txt K_00/D_00", "--name", "KITTI K_00")
par = run("params", "list").stdout.split()[0]
c = calib(f"{K}/{DATE}/calib_velo_to_cam.txt")
R_ref, t_ref = c["R"].reshape(3, 3), c["T"]
cands = {"reference": {"rotation": R_ref.tolist(), "translation": t_ref.tolist()}}
for pname, (Rp, tp) in PRIORS.items():
    prior = json.dumps({"rotation": np.asarray(Rp).tolist(), "translation": list(map(float, tp))})
    for method in ("point_to_plane", "board_normals"):
        r = run("task", "create", "--kind", "lidar_camera", "--sensor", "cam0", "--sensor", "velo", "--dataset", "latest",
                "--set", TGT, "--input", f"intrinsics={par}", "--set", f"initial_T_cam_lidar={prior}",
                "--set", f"rotation_from={method}")
        if r.returncode:
            print(pname, method, "task failed", r.stderr.strip()); continue
        run("run", "latest")
        val = run("validate", "latest").stdout
        rec = json.load(open(sorted(glob.glob(ws + "/runs/run_*/run.json"), key=os.path.getmtime)[-1]))
        if rec["status"] != "succeeded":
            print(f"{DRIVE} {pname:9s} {method:14s} run {rec['status']}: {rec['message']}"); continue
        R = np.array(rec["result"]["T_cam_lidar"]["rotation"]); t = np.array(rec["result"]["T_cam_lidar"]["translation"])
        rot = np.degrees(np.arccos(np.clip((np.trace(R_ref.T @ R) - 1) / 2, -1, 1)))
        dt = (t - t_ref) * 100
        outcome = val.split("):")[1].split()[0] if "):" in val else "?"
        failed = [l.split()[2] for l in val.splitlines() if l.strip().startswith(("failed", "skipped"))]
        print(f"{DRIVE} {pname:9s} {method:14s} rot {rot:5.2f} deg  dt x {dt[0]:+5.1f} y {dt[1]:+5.1f} z {dt[2]:+5.1f} cm"
              f"  {outcome} {failed}", flush=True)
        cands[f"{method}/{pname}"] = {"rotation": R.tolist(), "translation": t.tolist(), "outcome": outcome,
                                      "rot_deg": rot, "dt_cm": dt.tolist()}
json.dump(cands, open(os.path.join(ws, "candidates.json"), "w"), indent=1)
