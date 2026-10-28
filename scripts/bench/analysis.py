"""Derived evidence of the calibration benchmark: intrinsics repeatability over frame subsets, camera-IMU
stereo consistency (T_cam1_cam0 implied by the two cameras' results vs the reference), the LiDAR-camera
drive x camera matrix, validation disagreements with the reference. Markdown on stdout.

usage: python3 -I scripts/bench/analysis.py <datasets root> <results.jsonl> [more.jsonl ...]
       (a later file's row replaces an earlier one with the same case: harness-fix reruns)
"""
import collections
import json
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import refs  # noqa: E402

D = sys.argv[1]
by_case = {}
for f in sys.argv[2:]:
    for l in open(f):
        r = json.loads(l)
        by_case[r["case"]] = r
rows = list(by_case.values())

print("## Intrinsics repeatability over five 50 % frame subsets (fx, cx, cy; default settings otherwise)\n")
print("| Dataset | fx range [%] of default | cx range [px] | cy range [px] | model diff to default fit, worst subset [px RMS] |")
print("|---|---|---|---|---|")
groups = collections.defaultdict(dict)
for r in rows:
    if r["kind"] == "camera_intrinsics" and r["status"] == "succeeded":
        groups[r["dataset"]][r["variant"]] = r
for ds, v in sorted(groups.items()):
    if "default" not in v:
        continue
    subs = [v[k] for k in v if k.startswith("subset")]
    if not subs:
        continue
    d = v["default"]["result"]
    fx = [s["result"]["fx"] / d["fx"] * 100 - 100 for s in subs]
    cx = [s["result"]["cx"] - d["cx"] for s in subs]
    cy = [s["result"]["cy"] - d["cy"] for s in subs]

    def cam(res, size):
        K = np.array([[res["fx"], 0, res["cx"]], [0, res["fy"], res["cy"]], [0, 0, 1]])
        model = "equi" if "tumvi" in ds else "radtan"
        return {"model": model, "K": K, "D": np.array(res["dist"]), "size": size}

    size = {"euroc": (752, 480), "tumvi/calib-cam1_1024": (1024, 1024), "tumvi": (512, 512), "kitti": (1392, 512), "own": (1280, 720)}
    sz = next(s for k, s in size.items() if ds.startswith(k))
    worst = max(refs.model_difference(cam(d, sz), cam(s["result"], sz))["rms_px"] for s in subs)
    print(f"| {ds} | {min(fx):+.2f} … {max(fx):+.2f} | {min(cx):+.1f} … {max(cx):+.1f} | {min(cy):+.1f} … {max(cy):+.1f} | {worst:.2f} |")

print("\n## Camera-IMU stereo consistency: T_cam1_cam0 = T_cam1_imu T_cam0_imu^-1 from the two results vs the reference\n")
print("| Sequence | Variant | rotation [deg] | translation [mm] | baseline [mm] (ref) |\n|---|---|---|---|---|")
ci = {(r["dataset"].rsplit("/", 1)[0], r["dataset"].rsplit("/", 1)[1], r["variant"]): r for r in rows if r["kind"] == "camera_imu"}
t = f"{D}/tum_vi/extracted/reference/pinhole-equi-%s/pinhole-equi-%s/camchain-imucam-imucalib.yaml"
for (seq, cam, var), r0 in sorted(ci.items()):
    if cam != "cam0" or (seq, "cam1", var) not in ci:
        continue
    r1 = ci[(seq, "cam1", var)]
    if r0["status"] != "succeeded" or r1["status"] != "succeeded" or "T_cam_imu" not in r0 or "T_cam_imu" not in r1:
        print(f"| {seq} | {var} | - | - | one camera failed ({r0['status']}, {r1['status']}) |")
        continue
    if not seq.startswith("tumvi"):
        continue
    res = "1024" if "1024" in seq else "512"
    ref = refs.kalibr_T_cam_imu(t % (res, res), "cam1") @ np.linalg.inv(refs.kalibr_T_cam_imu(t % (res, res), "cam0"))
    est = np.array(r1["T_cam_imu"]) @ np.linalg.inv(np.array(r0["T_cam_imu"]))
    e = refs.pose_error(est, ref)
    print(f"| {seq} | {var} | {e['rot_deg']:.3f} | {e['trans_m'] * 1e3:.1f} | {np.linalg.norm(est[:3, 3]) * 1e3:.1f} ({np.linalg.norm(ref[:3, 3]) * 1e3:.1f}) |")

print("\n## LiDAR-camera, KITTI drive x camera (reference intrinsics, default prior; own intrinsics in brackets)\n")
print("| Drive | image_00 | image_01 | image_02 | image_03 |\n|---|---|---|---|---|")
lc = {(r["dataset"], r["variant"]): r for r in rows if r["kind"] == "lidar_camera"}


def cell(r):
    if r is None:
        return "-"
    v = (r.get("validation") or {}).get("outcome", "-")[0].upper()
    if r["status"] != "succeeded":
        return f"run failed ({v})"
    e = r["error"]
    return f"{e['rot_deg']:.2f}°/{e['trans_m'] * 100:.0f} cm {v}"


for drive in ["2011_09_26_drive_0119", "2011_09_28_drive_0225", "2011_09_29_drive_0108", "2011_09_30_drive_0072", "2011_10_03_drive_0058"]:
    cells = []
    for idx in ("00", "01", "02", "03"):
        ds = f"kitti/{drive}/image_{idx}"
        cells.append(f"{cell(lc.get((ds, 'ref_intr/default')))} [{cell(lc.get((ds, 'own_intr/default')))}]")
    print(f"| {drive} | " + " | ".join(cells) + " |")
print("\nP = validation passed, F = failed, I = inconclusive.\n")

print("## Validation disagreements with the reference (all kinds)\n")
print("| Case | Validation | Result vs reference | Not passed |\n|---|---|---|---|")
for r in rows:
    v = (r.get("validation") or {}).get("outcome")
    acc = r.get("accurate")
    if r["status"] != "succeeded" or acc is None:
        continue
    e = r.get("error") or {}
    severe = r["kind"] in ("lidar_camera", "camera_imu") and (e.get("rot_deg", 0) > 1.0 or e.get("trans_m", 0) > 0.1) or \
        r["kind"] == "camera_intrinsics" and e.get("rms_px", 0) > 10
    if (v == "passed" and not acc and severe) or (v != "passed" and acc):
        bad = ", ".join(c["id"] for c in (r.get("validation") or {}).get("not_passed", []))
        print(f"| {r['case']} | {v} | {r.get('summary', '')} | {bad} |")
