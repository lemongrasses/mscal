"""How far apart two extrinsics put the same LiDAR point, at the boards and at other depths.

For each candidate in <work>/<drive>/candidates.json: |(R p + t) - (R_ref p + t_ref)| for p at each
detected board centre (PnP, from board_outline.py's detection) and at points on the optical axis
(2, 5, 10, 20 m) and 3 m left/right/above/below at 10 m; plus the image shift in pixels at 10 m.
Small displacements at the boards with large ones elsewhere mean the scene cannot tell the
candidates apart (rotation and translation trade off at the board depth).

usage: python3 -I scripts/kitti/displacement.py <kitti extracted root> <work dir> <drive>
"""
import json
import sys

import cv2
import numpy as np

K, W, DRIVE = sys.argv[1:4]
DATE = DRIVE[:10]
cands = json.load(open(f"{W}/{DRIVE}/candidates.json"))
cc = {}
for line in open(f"{K}/{DATE}/calib_cam_to_cam.txt"):
    k, _, v = line.partition(":")
    try:
        cc[k.strip()] = np.array([float(x) for x in v.split()])
    except ValueError:
        pass
Kc, D = cc["K_00"].reshape(3, 3), cc["D_00"]
boards = {}
for p in json.load(open(f"{W}/{DRIVE}/detect/0000000000.json"))["points"]:
    boards.setdefault(p["board"], ([], []))
    boards[p["board"]][0].append(p["object"]); boards[p["board"]][1].append(p["image"])
centres = []
for b, (o, i) in sorted(boards.items()):
    o = np.array(o, float); i = np.array(i, float)
    if len(o) < 12:
        continue
    _, rv, tv = cv2.solvePnP(o, i, Kc, D, flags=cv2.SOLVEPNP_IPPE)
    Rb = cv2.Rodrigues(rv)[0]
    centres.append(Rb @ np.append(o[:, :2].mean(0), 0) + tv.ravel())
centres = np.array(centres)
probes = {f"axis {z} m": np.array([0, 0, z]) for z in (2, 5, 10, 20)}
probes.update({"10 m left 3 m": np.array([-3, 0, 10]), "10 m right 3 m": np.array([3, 0, 10]),
               "10 m up 3 m": np.array([0, -3, 10]), "10 m down 1.5 m": np.array([0, 1.5, 10])})
R0, t0 = np.array(cands["reference"]["rotation"]), np.array(cands["reference"]["translation"])
print(f"{DRIVE}: {len(centres)} boards at {np.round(np.linalg.norm(centres, axis=1), 1)} m")
for c, T in cands.items():
    if c == "reference":
        continue
    R, t = np.array(T["rotation"]), np.array(T["translation"])
    disp = lambda x: np.linalg.norm((R @ (R0.T @ (x - t0)) + t) - x) * 100
    at_boards = np.array([disp(x) for x in centres])
    x10 = np.array([0, 0, 10.0]); y10 = R @ (R0.T @ (x10 - t0)) + t
    px = np.linalg.norm((Kc @ y10)[:2] / y10[2] - (Kc @ x10)[:2] / x10[2])
    line = f"  {c:26s} boards median {np.median(at_boards):5.1f} max {at_boards.max():5.1f} cm |"
    line += " ".join(f" {k} {disp(v):5.1f}" for k, v in probes.items())
    print(line + f" cm | image shift at 10 m {px:4.1f} px")
