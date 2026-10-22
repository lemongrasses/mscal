"""Board-outline check on one KITTI raw calibration drive (independent of plane distances).

For each free-standing board: its LiDAR points (selected once, generously, under the reference
extrinsic, then kept by a plane fit in the LiDAR frame) are transformed by a candidate T_cam_lidar
into the board's coordinates (PnP with the date's K_00/D_00); the midpoint of their extent
(0.5/99.5 percentiles) is compared with the centre of the detected inner-corner grid. With
symmetric board borders the correct extrinsic gives offsets near 0; a wrong translation or pitch
shifts the boards the same way. Offsets are in the camera frame (x right, y down), cm.

usage: python3 -I scripts/kitti/board_outline.py <mscal> <kitti extracted root> <work dir> <drive>
  reads <work dir>/<drive>/candidates.json (from prior_sensitivity.py).
Memory: one drive per process; every scan is cropped to the board neighbourhoods right after it is
read (float32), so only board-region points are kept. Run it under `ulimit -v` to bound it.
"""
import glob
import json
import os
import resource
import subprocess
import sys

import cv2
import numpy as np

M, K, W, DRIVE = sys.argv[1:5]
DATE = DRIVE[:10]
ddir = f"{K}/{DATE}/{DRIVE}_extract"
cands = json.load(open(f"{W}/{DRIVE}/candidates.json"))


def calib(path):
    out = {}
    for line in open(path):
        k, _, v = line.partition(":")
        try:
            out[k.strip()] = np.array([float(x) for x in v.split()])
        except ValueError:
            pass
    return out


def trimmed_plane(S, thr=0.03):
    keep = np.ones(len(S), bool)
    for _ in range(5):
        m = S[keep].mean(0)
        C = np.cov((S[keep] - m).T)  # 3x3; a full SVD of the points would allocate N x N
        n = np.linalg.eigh(C)[1][:, 0]
        e = np.abs((S - m) @ n)
        new = e < max(thr, 2.5 * np.std(e[keep]))
        if (new == keep).all():
            break
        keep = new
    return keep


cc = calib(f"{K}/{DATE}/calib_cam_to_cam.txt")
Kc, D = cc["K_00"].reshape(3, 3), cc["D_00"]
R0, t0 = np.array(cands["reference"]["rotation"]), np.array(cands["reference"]["translation"])

out = f"{W}/{DRIVE}/detect"
subprocess.run([M, "detect", f"{ddir}/image_00/data/0000000000.png", "--target",
                '{"type":"checkerboard_set","square_size_m":0.0995}', "--draw", out], capture_output=True, check=True)
boards = {}
for p in json.load(open(f"{out}/0000000000.json"))["points"]:
    boards.setdefault(p["board"], ([], []))
    boards[p["board"]][0].append(p["object"]); boards[p["board"]][1].append(p["image"])

MARGIN = 0.5
geo = []  # (board, Rb, tb, n, d, lo, hi)
for b, (o, i) in sorted(boards.items()):
    o = np.array(o, float); i = np.array(i, float)
    if len(o) < 12:
        continue
    _, rv, tv = cv2.solvePnP(o, i, Kc, D, flags=cv2.SOLVEPNP_IPPE)
    _, rv, tv = cv2.solvePnP(o, i, Kc, D, rv, tv, True, cv2.SOLVEPNP_ITERATIVE)
    Rb = cv2.Rodrigues(rv)[0]; tb = tv.ravel(); n = Rb[:, 2]
    geo.append((b, Rb, tb, n, -n @ tb, o[:, :2].min(0), o[:, :2].max(0)))


def near_boards(P):
    """Mask of reference-frame points within the generous window of any board."""
    m = np.zeros(len(P), bool)
    for _, Rb, tb, n, d, lo, hi in geo:
        q = (P - tb) @ Rb
        m |= (np.abs(P @ n + d) < 0.25) & np.all(q[:, :2] >= lo - MARGIN, axis=1) & np.all(q[:, :2] <= hi + MARGIN, axis=1)
    return m


parts = []
for f in sorted(glob.glob(ddir + "/velodyne_points/data/*.txt")):
    v = np.loadtxt(f, dtype=np.float32, usecols=(0, 1, 2))
    v = v[(np.linalg.norm(v, axis=1) < 30) & (v[:, 0] > 0.5)].astype(np.float64)
    parts.append(v[near_boards(v @ R0.T + t0)].astype(np.float32))
velo = np.concatenate(parts).astype(np.float64)
del parts
Pref = velo @ R0.T + t0

offs = {c: [] for c in cands}
used = []
for b, Rb, tb, n, d, lo, hi in geo:
    q = (Pref - tb) @ Rb
    sel = (np.abs(Pref @ n + d) < 0.25) & np.all(q[:, :2] >= lo - MARGIN, axis=1) & np.all(q[:, :2] <= hi + MARGIN, axis=1)
    S = velo[sel]
    if len(S) < 50:
        continue
    S = S[trimmed_plane(S)]
    qs = ((S @ R0.T + t0) - tb) @ Rb
    lo_s, hi_s = np.percentile(qs[:, :2], 0.5, axis=0), np.percentile(qs[:, :2], 99.5, axis=0)
    if np.any(lo_s < lo - MARGIN + 0.05) or np.any(hi_s > hi + MARGIN - 0.05):
        continue  # not separated from its surroundings (e.g. flush with a wall)
    used.append(b)
    mid_grid = 0.5 * (lo + hi)
    for c, T in cands.items():
        R, t = np.array(T["rotation"]), np.array(T["translation"])
        qc = ((S @ R.T + t) - tb) @ Rb
        mid = 0.5 * (np.percentile(qc[:, :2], 0.5, axis=0) + np.percentile(qc[:, :2], 99.5, axis=0))
        offs[c].append(Rb[:, :2] @ (mid - mid_grid) * 100)

print(f"{DRIVE}: {len(velo)} board-region points, free-standing boards {used}, "
      f"peak RSS {resource.getrusage(resource.RUSAGE_SELF).ru_maxrss / 1024:.0f} MB")
result = {}
for c, T in cands.items():
    a = np.array(offs[c])
    if not len(a):
        continue
    med = np.median(a, axis=0)
    result[c] = {"x_cm": float(med[0]), "y_cm": float(med[1]), "boards": len(a)}
    extra = f"  vs ref rot {T['rot_deg']:.2f} deg dt y {T['dt_cm'][1]:+.1f} cm  {T['outcome']}" if "rot_deg" in T else ""
    print(f"  {c:30s} outline offset median x {med[0]:+5.1f} y {med[1]:+5.1f} cm{extra}")
json.dump(result, open(f"{W}/{DRIVE}/outline.json", "w"), indent=1)
