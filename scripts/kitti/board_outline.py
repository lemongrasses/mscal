"""Board-outline check on the KITTI calibration drives (independent of plane distances).

For each free-standing board: its LiDAR points (selected once, generously, then kept by a plane fit
in the LiDAR frame) are transformed by a candidate T_cam_lidar into the board's coordinates (PnP
with the date's K_00/D_00); the midpoint of their extent (0.5/99.5 percentiles) is compared with
the centre of the detected inner-corner grid. With symmetric board borders the correct extrinsic
gives offsets near 0; a wrong translation/pitch shifts every board the same way. Offsets are
reported in the camera frame (x right, y down) in cm.

usage: python3 -I scripts/kitti/board_outline.py <mscal> <kitti extracted root> <work> <p2p ws root> <bn ws root>

The workspace roots are the <work dir> of two lidar_camera_drives.py runs (default and
rotation_from=board_normals). Parses every ASCII Velodyne scan: needs several GB of memory.
"""
import glob
import json
import os
import subprocess
import sys

import cv2
import numpy as np

M, K, W, P2P, BN = sys.argv[1:6]
DRIVES = ["2011_09_26_drive_0119", "2011_09_28_drive_0225", "2011_09_29_drive_0108", "2011_10_03_drive_0058"]


def calib(path):
    out = {}
    for line in open(path):
        k, _, v = line.partition(":")
        try:
            out[k.strip()] = np.array([float(x) for x in v.split()])
        except ValueError:
            pass
    return out


def run_T(ws):
    run = json.load(open(sorted(glob.glob(ws + "/runs/run_*/run.json"), key=os.path.getmtime)[-1]))
    T = run["result"]["T_cam_lidar"]
    return np.array(T["rotation"]), np.array(T["translation"])


def trimmed_plane(S, thr=0.03):
    keep = np.ones(len(S), bool)
    for _ in range(5):
        m = S[keep].mean(0)
        n = np.linalg.svd(S[keep] - m)[2][2]
        e = np.abs((S - m) @ n)
        new = e < max(thr, 2.5 * np.std(e[keep]))
        if (new == keep).all():
            break
        keep = new
    return keep


summary = {}
for drive in DRIVES:
    date = drive[:10]
    ddir = f"{K}/{date}/{drive}_extract"
    cc = calib(f"{K}/{date}/calib_cam_to_cam.txt"); vc = calib(f"{K}/{date}/calib_velo_to_cam.txt")
    Kc, D = cc["K_00"].reshape(3, 3), cc["D_00"]
    cands = {"reference": (vc["R"].reshape(3, 3), vc["T"]), "point_to_plane": run_T(f"{P2P}/{drive}"),
             "board_normals": run_T(f"{BN}/{drive}")}
    img = f"{ddir}/image_00/data/0000000000.png"
    out = f"{W}/{drive}"
    subprocess.run([M, "detect", img, "--target", '{"type":"checkerboard_set","square_size_m":0.0995}', "--draw", out],
                   capture_output=True, check=True)
    pts = json.load(open(f"{out}/0000000000.json"))["points"]
    boards = {}
    for p in pts:
        boards.setdefault(p["board"], ([], []))
        boards[p["board"]][0].append(p["object"]); boards[p["board"]][1].append(p["image"])
    velo = np.concatenate([np.loadtxt(f, dtype=np.float32)[:, :3] for f in sorted(glob.glob(ddir + "/velodyne_points/data/*.txt"))]).astype(np.float64)
    velo = velo[(np.linalg.norm(velo, axis=1) < 30) & (velo[:, 0] > 0.5)]
    R0, t0 = cands["reference"]
    Pref = velo @ R0.T + t0
    offs = {c: [] for c in cands}
    used = 0
    for b, (o, i) in sorted(boards.items()):
        o = np.array(o, float); i = np.array(i, float)
        if len(o) < 12:
            continue
        _, rv, tv = cv2.solvePnP(o, i, Kc, D, flags=cv2.SOLVEPNP_IPPE)
        _, rv, tv = cv2.solvePnP(o, i, Kc, D, rv, tv, True, cv2.SOLVEPNP_ITERATIVE)
        Rb = cv2.Rodrigues(rv)[0]; tb = tv.ravel(); n = Rb[:, 2]; d = -n @ tb
        lo, hi = o[:, :2].min(0), o[:, :2].max(0)
        q = (Pref - tb) @ Rb
        margin = 0.5
        sel = (np.abs(Pref @ n + d) < 0.25) & np.all(q[:, :2] >= lo - margin, axis=1) & np.all(q[:, :2] <= hi + margin, axis=1)
        S = velo[sel]
        if len(S) < 50:
            continue
        S = S[trimmed_plane(S)]
        qs = ((S @ R0.T + t0) - tb) @ Rb
        lo_s, hi_s = np.percentile(qs[:, :2], 0.5, axis=0), np.percentile(qs[:, :2], 99.5, axis=0)
        if np.any(lo_s < lo - margin + 0.05) or np.any(hi_s > hi + margin - 0.05):
            continue  # not separated from its surroundings (e.g. flush with a wall)
        used += 1
        mid_grid = 0.5 * (lo + hi)
        for c, (R, t) in cands.items():
            qc = ((S @ R.T + t) - tb) @ Rb
            mid = 0.5 * (np.percentile(qc[:, :2], 0.5, axis=0) + np.percentile(qc[:, :2], 99.5, axis=0))
            v = Rb[:, :2] @ (mid - mid_grid)
            offs[c].append(v * 100)
    line = f"{drive}: {used} free-standing boards"
    for c in cands:
        a = np.array(offs[c])
        if len(a):
            line += f" | {c}: median x {np.median(a[:,0]):+5.1f} y {np.median(a[:,1]):+5.1f} cm"
            summary.setdefault(c, []).append(np.median(a[:, 1]))
    print(line)
for c, ys in summary.items():
    print(f"{c:15s} vertical board-outline offset per drive: {np.round(ys, 1)}  mean |y| {np.mean(np.abs(ys)):.1f} cm")
