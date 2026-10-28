"""How much the published references disagree with each other (a noise floor for comparisons with them):
KITTI cam0 intrinsics and velo_to_cam across the five calibration dates (one rig, recalibrated per
day), TUM-VI's 512 reference against its 1024 reference scaled by 1/2 (one camera, two exports).

usage: python3 -I scripts/bench/ref_spread.py <datasets root>
"""
import itertools
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import refs  # noqa: E402

D = sys.argv[1]
dates = ["2011_09_26", "2011_09_28", "2011_09_29", "2011_09_30", "2011_10_03"]
k = f"{D}/kitti_raw/extracted"
print("KITTI cam0 intrinsics, pairwise model difference between dates [px RMS / max], fx difference [%]")
cams = {d: refs.cam_kitti(f"{k}/{d}/calib_cam_to_cam.txt", "00") for d in dates}
for a, b in itertools.combinations(dates, 2):
    m = refs.model_difference(cams[a], cams[b])
    print(f"  {a} vs {b}: {m['rms_px']:.2f} / {m['max_px']:.2f}, fx {(cams[b]['K'][0, 0] / cams[a]['K'][0, 0] - 1) * 100:+.2f}")
print("KITTI velo_to_cam (cam0), pairwise between dates: rotation [deg], translation [cm]")
T = {d: refs.kitti_T_cam_velo(f"{k}/{d}", "00") for d in dates}
for a, b in itertools.combinations(dates, 2):
    e = refs.pose_error(T[b], T[a])
    print(f"  {a} vs {b}: {e['rot_deg']:.2f}, {e['trans_m'] * 100:.1f} (dt {np.round(np.array(e['dt_m']) * 100, 1)})")
t = f"{D}/tum_vi/extracted/reference"
for cam in ("cam0", "cam1"):
    c512 = refs.cam_kalibr(f"{t}/pinhole-equi-512/pinhole-equi-512/camchain-imucam-imucalib.yaml", cam)
    c1024 = refs.cam_kalibr(f"{t}/pinhole-equi-1024/pinhole-equi-1024/camchain-imucam-imucalib.yaml", cam)
    half = dict(c1024, K=c1024["K"].copy(), size=(512, 512))
    half["K"][:2, :] *= 0.5
    half["K"][0, 2] = (c1024["K"][0, 2] + 0.5) / 2 - 0.5  # pixel-centre convention of a 2x2 downscale
    half["K"][1, 2] = (c1024["K"][1, 2] + 0.5) / 2 - 0.5
    m = refs.model_difference(c512, half)
    print(f"TUM-VI {cam}: 512 reference vs 1024 reference / 2: {m['rms_px']:.2f} px RMS, {m['max_px']:.2f} px max, "
          f"fx {(c512['K'][0, 0] / half['K'][0, 0] - 1) * 100:+.2f} %")
    T512 = refs.kalibr_T_cam_imu(f"{t}/pinhole-equi-512/pinhole-equi-512/camchain-imucam-imucalib.yaml", cam)
    T1024 = refs.kalibr_T_cam_imu(f"{t}/pinhole-equi-1024/pinhole-equi-1024/camchain-imucam-imucalib.yaml", cam)
    e = refs.pose_error(T512, T1024)
    print(f"TUM-VI {cam}: T_cam_imu 512 vs 1024 reference: {e['rot_deg']:.3f} deg, {e['trans_m'] * 1e3:.1f} mm")
