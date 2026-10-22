"""lidar_camera on all five KITTI raw calibration drives with each date's K_00/D_00 imported as an
external parameter set; errors vs that date's calib_velo_to_cam (reference-tool comparison).

usage: python3 -I scripts/kitti/lidar_camera_drives.py <mscal binary> <kitti extracted root> <work dir> [--set k=v ...]
"""
import glob
import json
import os
import shutil
import subprocess
import sys

import numpy as np

M, K, W = sys.argv[1], sys.argv[2], sys.argv[3]
extra = sys.argv[4:]
DRIVES = ["2011_09_26_drive_0119", "2011_09_28_drive_0225", "2011_09_29_drive_0108", "2011_09_30_drive_0072",
          "2011_10_03_drive_0058"]
TGT = 'target={"type":"checkerboard_set","square_size_m":0.0995}'


def calib(path):
    out = {}
    for line in open(path):
        k, _, v = line.partition(":")
        try:
            out[k.strip()] = np.array([float(x) for x in v.split()])
        except ValueError:
            pass
    return out


def mscal(*args, env):
    return subprocess.run([M, *args], env=env, capture_output=True, text=True)


rows = []
for drive in DRIVES:
    date = drive[:10]
    ws = os.path.join(W, drive)
    shutil.rmtree(ws, ignore_errors=True)
    env = dict(os.environ, MSCAL_WORKSPACE=ws)
    mscal("init", ws, env=env)
    mscal("sensor", "add", "cam0", "--role", "camera", env=env)
    mscal("sensor", "add", "velo", "--role", "lidar", env=env)
    r = mscal("dataset", "import", f"{K}/{date}/{drive}_extract", "--bind", "image_00=cam0", "--bind",
              "velodyne_points=velo", env=env)
    if r.returncode:
        print(drive, "import failed", r.stderr.strip()); continue
    mscal("params", "import", f"{K}/{date}/calib_cam_to_cam.txt", "--format", "kitti_cam_to_cam", "--kind",
          "camera_intrinsics", "--sensor", "cam0", "--select", "00", "--source-type", "reference_dataset",
          "--description", f"KITTI raw {date} calib_cam_to_cam.txt K_00/D_00", "--name", "KITTI K_00", env=env)
    par = mscal("params", "list", env=env).stdout.split()[0]
    sets = [a for x in extra for a in ("--set", x)]
    r = mscal("task", "create", "--kind", "lidar_camera", "--sensor", "cam0", "--sensor", "velo", "--dataset", "latest",
              "--set", TGT, "--input", f"intrinsics={par}", *sets, env=env)
    if r.returncode:
        print(drive, "task failed", r.stderr.strip()); continue
    mscal("run", "latest", env=env)
    val = mscal("validate", "latest", env=env).stdout
    run = json.load(open(sorted(glob.glob(ws + "/runs/run_*/run.json"), key=os.path.getmtime)[-1]))
    c = calib(f"{K}/{date}/calib_velo_to_cam.txt")
    R_ref, t_ref = c["R"].reshape(3, 3), c["T"]
    if run["status"] != "succeeded":
        print(f"{drive}: run {run['status']}: {run['message']}")
        rows.append((drive, None)); continue
    R = np.array(run["result"]["T_cam_lidar"]["rotation"]); t = np.array(run["result"]["T_cam_lidar"]["translation"])
    rot = np.degrees(np.arccos(np.clip((np.trace(R_ref.T @ R) - 1) / 2, -1, 1)))
    dt = (t - t_ref) * 100
    d = run["diagnostics"]
    outcome = val.split("):")[1].split()[0] if "):" in val else "?"
    failed = [l.split()[2] for l in val.splitlines() if l.strip().startswith(("failed", "skipped"))]
    held = d.get("normal_agreement_held_out_median_deg")
    print(f"{drive}: rot {rot:5.2f} deg  dt x {dt[0]:+5.1f} y {dt[1]:+5.1f} z {dt[2]:+5.1f} cm (|dt| {np.linalg.norm(dt):4.1f})"
          f"  boards {d.get('boards_with_points')}/{d.get('boards_detected')}  s {d.get('distance_scale', float('nan')):.4f}"
          f"  normals held-out {held if held is None else round(held, 2)}  {outcome} {failed}")
    rows.append((drive, (rot, dt)))
ok = [r[1] for r in rows if r[1]]
if ok:
    rots = np.array([o[0] for o in ok]); dts = np.array([o[1] for o in ok])
    print(f"mean over {len(ok)} drives: rot {rots.mean():.2f} deg, |dt| {np.linalg.norm(dts, axis=1).mean():.1f} cm,"
          f" mean dt x {dts[:,0].mean():+.1f} y {dts[:,1].mean():+.1f} z {dts[:,2].mean():+.1f} cm")
