"""Trial only (KI-52): part 2 of SURROUNDINGS.md. The old and the new way of the odometry on two public recordings of the Hilti SLAM Challenge 2021.

    KI52_BIN=<folder with mscal> MSCAL_DATASETS=... python3 surroundings_real.py run OUT [at once] [old]       old: the old way alone, a test of this script
    ... python3 surroundings_real.py table OUT <folder that holds the Python package rosbags>

Nothing of the recordings is copied; OUT holds the runs' records and paths and must not be committed.
"""
import os
os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")
import json
import pathlib
import shutil
import subprocess
import sys
from concurrent.futures import ThreadPoolExecutor

import numpy as np
import yaml
from scipy.spatial.transform import Rotation as Rot

import recording as rec
from surroundings import WAYS, calculated

HERE = pathlib.Path(__file__).resolve(); DATA = pathlib.Path(os.environ.get("MSCAL_DATASETS", ".")) / "hilti_2021"
RECORDINGS = {"UZH run 2": ("uzh_run2_full", ("--bag", "raw/rosbags/UZH_Tracking_Area_Run_2.bag"), "optitrack_marker"), "LAB Survey 2": ("lab_survey2_full", ("--groundtruth", "raw/ground_truth/LAB_Survey_2_imu.txt"), "imu")}
IMUS = {"imu": "imu0", "os_imu": "imu1", "imu_adis": "imu2"}  # of the cameras, of the LiDAR, a third one without a published place


def one(out, name, imu, way):
    key = f"{RECORDINGS[name][0]}_{imu}_{way}"; to = out / key
    if (to / "done").exists(): return
    shutil.rmtree(to, ignore_errors=True); w = to / "ws"; say = lambda *a: subprocess.run([rec.BIN / "mscal", *map(str, a)], capture_output=True, text=True)
    to.mkdir(parents=True); say("init", w, "--name", "trial"); say("-w", w, "sensor", "add", "os", "--role", "lidar"); say("-w", w, "sensor", "add", imu, "--role", "imu")
    d = say("-w", w, "dataset", "import", DATA / "converted" / RECORDINGS[name][0], "--bind", "lidar0=os", "--bind", f"{IMUS[imu]}={imu}")
    k = say("-w", w, "task", "create", "--kind", "lidar_imu", "--sensor", "os", "--sensor", imu, "--dataset", d.stdout.split()[0], *(x for v in WAYS[way] for x in ("--set", v)))
    r = say("-w", w, "run", k.stdout.split()[0]); say("-w", w, "validate", r.stdout.split()[1].rstrip(":")); (to / "done").touch(); print(key, "done", flush=True)


def against_the_gyro(run, traj, m):
    """How much the path turns against the gyro, one number: the slope of the LiDAR's turning rate over the gyro's, all axes together, from scan to scan. The gyro's bias
    is fitted, and pairs that are far off are left out. m: rows of time [s, from the first IMU row], gyro."""
    R = np.array(run["result"]["T_imu_lidar"]["rotation"]); T = traj["t_s"] + run["result"]["timeshift_lidar_imu_s"]; ok = traj["pair_ok"][1:] > 0
    Q = Rot.from_quat(np.c_[traj["qx"], traj["qy"], traj["qz"], traj["qw"]]); dt = np.diff(traj["t_s"]); w = (Q[:-1].inv() * Q[1:]).as_rotvec() / dt[:, None] @ R.T
    s = np.r_[[np.zeros(3)], np.cumsum((m[1:, 1:4] + m[:-1, 1:4]) / 2 * np.diff(m[:, 0])[:, None], axis=0)]; at = np.stack([np.interp(T, m[:, 0], s[:, a]) for a in range(3)], 1); g = (at[1:] - at[:-1]) / dt[:, None]
    ok &= (T[:-1] > m[0, 0]) & (T[1:] < m[-1, 0]); w, g = w[ok], g[ok]; keep = np.ones(len(w), bool)
    for _ in range(5):
        A, *_ = np.linalg.lstsq(np.c_[g[keep], np.ones(keep.sum())], w[keep], rcond=None); e = np.linalg.norm(w - np.c_[g, np.ones(len(g))] @ A, axis=1); keep = e < max(3 * np.median(e), 1e-3)
    return float(((w - A[3]) * g)[keep].sum() / (g * g)[keep].sum()), int(keep.sum()), len(dt)


def table(out, pkgs):
    s = yaml.safe_load((DATA / "raw/calibration.yaml").read_text())["sensors"]
    def T(e): M = np.eye(4); M[:3, :3] = Rot.from_quat(e["extrinsics"]["quaternion"]).as_matrix(); M[:3, 3] = e["extrinsics"]["translation"]; return M
    ref = {"imu": T(s["os_lidar"]) @ T(s["os_sensor"])}; ref["os_imu"] = np.linalg.inv(T(s["os_imu"])) @ ref["imu"]; turn, mean, length, mount, got, incomplete = [], [], [], [], {}, False
    for name, (folder, reference, point) in RECORDINGS.items():
        for way in WAYS:
            for imu in IMUS:
                w = out / f"{folder}_{imu}_{way}"
                if not (w / "done").exists(): continue
                (run,), (val,) = ([json.loads(f.read_text()) for f in (w / "ws").glob(g)] for g in ("runs/*/run.json", "validations/*.json")); failed = [(c["id"], c["value"]) for c in val["checks"] if c["status"] == "failed" and c["check_class"] != "advisory"]; r = got[name, imu, way] = {}
                if not run["result"]: print(f"{name} {imu} {way}: NO RESULT, {run['message']}"); continue
                m = np.genfromtxt(DATA / "converted" / folder / "mav0" / IMUS[imu] / "data.csv", delimiter=",", comments="#", usecols=(0, 1, 2, 3)); m[:, 0] = (m[:, 0] - m[0, 0]) * 1e-9; m = m[np.isfinite(m).all(1)]
                p = next((w / "ws/runs").glob("*/artifacts/lidar_trajectory.csv")); r["turn"], used, pairs = against_the_gyro(run, np.genfromtxt(p, delimiter=",", names=True), m); X = run["result"]["T_imu_lidar"]
                if imu in ref: r["deg"] = float(np.degrees(np.linalg.norm(Rot.from_matrix(np.array(X["rotation"]).T @ ref[imu][:3, :3]).as_rotvec()))); r["mm"] = float(1000 * np.linalg.norm(np.array(X["translation"]) - ref[imu][:3, 3]))
                if imu == "imu":
                    q = subprocess.run([sys.executable, HERE.parents[2] / "scripts/hilti/odometry_scale.py", "--run", p.parents[1], "--scans", DATA / "converted" / folder / "mav0/lidar0/data.csv", "--calibration", DATA / "raw/calibration.yaml", reference[0], DATA / reference[1], "--pkgs", pkgs, "--json", w / "length.json"], capture_output=True, text=True)
                    if q.returncode: sys.exit(q.stdout + q.stderr)
                    r["length"] = json.loads((w / "length.json").read_text())[point]["scale"]
                a = run["diagnostics"]["accel"]; print(f"{name} {imu} {way} ({run['algorithm_version']}): turns x {r['turn']:.4f} ({used} of {pairs} pairs)" + (f", length x {r['length']:.4f}" if "length" in r else "") + (f", {r['deg']:.3f} deg {r['mm']:.1f} mm from the provider" if imu in ref else "") + f"; {val['outcome']} {failed or ''}; scale {a.get('trajectory_scale', float('nan')):.4f}, {calculated(run):.0f} s")
        if any((name, i, way) not in got for i in IMUS for way in WAYS): incomplete = True; continue
        o, n = ({i: got[name, i, way] for i in IMUS} for way in WAYS)
        turn += [abs(n[i].get("turn", 9) - 1) < abs(o[i].get("turn", 9) - 1) for i in IMUS]; mean.append(np.mean([n[i].get("turn", 9) for i in IMUS])); length.append(abs(n["imu"].get("length", 9) - 1) - abs(o["imu"].get("length", 9) - 1)); mount += [(n[i].get("mm", 1e3) - o[i].get("mm", 1e3), n[i].get("deg", 99) - o[i].get("deg", 99)) for i in ref]
    if incomplete: return print("\nINCOMPLETE: no verdict")
    first, second, third = all(turn) and max(abs(np.array(mean) - 1)) <= .01, max(length) <= .005, all(a <= 5 and b <= .1 for a, b in mount); yes = lambda x: "HOLDS" if x else "FAILS"
    print(f"\nTurning: {yes(first)}: nearer to 1 in {sum(turn)} of {len(turn)}, mean of the three gyros {' and '.join(f'{x:.4f}' for x in mean)}\nLength: {yes(second)}: farther from 1 by {' and '.join(f'{x:+.4f}' for x in length)}\nMounting: {yes(third)}: farther from the provider's by " + ", ".join(f"{a:+.1f} mm {b:+.3f} deg" for a, b in mount))
    print("PART 2:", "holds on real recordings" if first and second and third else "not confirmed on real recordings" if not first else "mixed")


if __name__ == "__main__":
    out = pathlib.Path(sys.argv[2]).resolve()
    if sys.argv[1] == "table": table(out, sys.argv[3])
    else:
        with ThreadPoolExecutor(int(sys.argv[3]) if len(sys.argv) > 3 else 2) as ex: list(ex.map(lambda j: one(out, *j), [(n, i, w) for n in RECORDINGS for i in IMUS for w in WAYS if w in sys.argv[4:] or not sys.argv[4:]]))
