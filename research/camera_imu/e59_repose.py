"""Corners of one stored recording with the calibration of another dump: poses solved again. usage: e59_repose.py <dump with the corners> <dump with the calibration> <new name>"""
import sys
from lab import *
import cv2
a, b, new = sys.argv[1:4]; d, c = load(a), load(b)["camera"]; k = c["intrinsics"]; K = np.array([[k["fx"], 0, k["cx"]], [0, k["fy"], k["cy"]], [0, 0, 1.]]); D = np.array(c["distortion"]["coefficients"], float)
for p in d["poses"]: R = np.array(p["R_ct"]); _, rv, tv = cv2.solvePnP(np.array(p["X"]), np.array(p["px"]), K, D, cv2.Rodrigues(R)[0], (-R @ np.array(p["p_tc"])).reshape(3, 1), True, cv2.SOLVEPNP_ITERATIVE); R = cv2.Rodrigues(rv)[0]; p["R_ct"], p["p_tc"] = R.tolist(), (-R.T @ tv[:, 0]).tolist()
save(dict(d, camera=c), new)
