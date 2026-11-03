"""Secondary measure of benchmark plan addendum 2: the model difference to the reference inside the radius the data
supports (R_s, from the intrinsics validation 1.2 record) and between R_s and the valid image radius R_valid,
leaving out pixels where the reference model itself is not invertible (folded). Grid every 4 px over the image.
Markdown on stdout; reference-tool comparison (the references are not ground truth).

usage: python3 -I scripts/bench/area_errors.py <cycle2_revalidation.jsonl> <results.jsonl> ...   (MSCAL_DATASETS set)
"""
import collections
import glob
import json
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import refs  # noqa: E402

D = os.environ["MSCAL_DATASETS"]
t = f"{D}/tum_vi/extracted"
tref = f"{t}/reference/pinhole-equi-%s/pinhole-equi-%s/camchain-imucam-imucalib.yaml"
mh = f"{D}/euroc/extracted/MH_04_difficult/mav0"

reval = {json.loads(l)["case"]: json.loads(l) for l in open(sys.argv[1])}
runs = {}
for f in sys.argv[2:]:
    for l in open(f):
        r = json.loads(l)
        r["_root"] = os.path.dirname(f)
        runs[r["case"]] = r


def reference(case):
    name = case.split(" [")[0]
    if name.startswith("tumvi/"):
        res = name.split("_")[1].split("/")[0]
        return refs.cam_kalibr(tref % (res, res), name.split("/")[2])
    if name.startswith("euroc/") and name.endswith("cam0"):
        return refs.cam_euroc(f"{mh}/cam0/sensor.yaml")
    return None


def reachable(cam):
    """Largest distorted normalised radius before the radial mapping folds (or its range ends)."""
    k = cam["D"]
    if cam["model"] == "equi":
        x = np.linspace(1e-4, np.pi, 20000)
        f = refs._equi_theta_d(x, k[:4])
    else:
        x = np.linspace(1e-4, 10.0, 20000)
        k3 = k[4] if len(k) > 4 else 0.0
        f = x * (1 + k[0] * x ** 2 + k[1] * x ** 4 + k3 * x ** 6)
    d = np.diff(f)
    stop = np.argmax(d <= 0) if np.any(d <= 0) else len(f) - 1
    return f[stop]


def validation_area(r):
    vals = glob.glob(f"{r['_root']}/ws/*/validations/*.json")
    best = None
    for p in vals:
        v = json.load(open(p))
        if v.get("run_id") == r["run_id"] and v.get("validator_version") == "1.2.0":
            if best is None or os.path.getmtime(p) > best[0]:
                best = (os.path.getmtime(p), v)
    return best[1]["data"]["area_of_use"] if best else None


rows = []
for case, rv in sorted(reval.items()):
    if rv["kind"] != "camera_intrinsics" or case not in runs or rv["status"] != "succeeded":
        continue
    ref = reference(case)
    if ref is None:
        continue
    r = runs[case]
    area = validation_area(r)
    if area is None:
        continue
    res = r["result"]
    est = {"model": "equi" if case.startswith("tumvi") else "radtan",
           "K": np.array([[res["fx"], 0, res["cx"]], [0, res["fy"], res["cy"]], [0, 0, 1.0]]), "D": np.array(res["dist"], float),
           "size": ref["size"]}
    w, h = ref["size"]
    gx, gy = np.meshgrid(np.arange(2, w, 4), np.arange(2, h, 4))
    px = np.column_stack([gx.ravel(), gy.ravel()]).astype(float)
    K = ref["K"]
    rd = np.hypot((px[:, 0] - K[0, 2]) / K[0, 0], (px[:, 1] - K[1, 2]) / K[1, 1])
    ok = rd < reachable(ref)  # the reference is invertible there
    b = refs._unproject(ref, px[ok])
    front = b[:, 2] > 1e-3 if est["model"] == "radtan" else np.ones(len(b), bool)
    d = np.full(len(px), np.nan)
    idx = np.flatnonzero(ok)[front]
    d[idx] = np.linalg.norm(refs._project(est, b[front]) - px[idx], axis=1)
    pr = np.hypot(px[:, 0] - res["cx"], px[:, 1] - res["cy"])
    rs, rv_ = area["supported_radius_px"], area["valid_image_radius_px"]

    def rms(m):
        m = m & ~np.isnan(d)
        return float(np.sqrt(np.mean(d[m] ** 2))) if m.sum() else float("nan")

    rc = next((c for c in rv["new"]["not_passed"] if c["id"] == "radial_coverage"), None)
    rows.append(dict(case=case, family="TUM-VI 1024" if "1024" in case else "TUM-VI 512" if case.startswith("tumvi") else "EuRoC",
                     outcome=rv["new"]["outcome"], radial="failed" if rc else "passed", inside=rms(pr <= rs),
                     beyond=rms((pr > rs) & (pr <= rv_)), share=float(((pr > rs) & (pr <= rv_)).sum() / max(1, (pr <= rv_).sum()))))

print("| Family | radial_coverage | runs | RMS inside R_s: median (max) [px] | RMS R_s..R_valid: median (max) [px] | share of the valid area beyond R_s |")
print("|---|---|---|---|---|---|")
groups = collections.defaultdict(list)
for r in rows:
    groups[(r["family"], r["radial"])].append(r)
for (f, rc), g in sorted(groups.items()):
    ins = np.array([r["inside"] for r in g])
    bey = np.array([r["beyond"] for r in g])
    bey = bey[~np.isnan(bey)]
    sh = np.median([r["share"] for r in g])
    print(f"| {f} | {rc} | {len(g)} | {np.median(ins):.2f} ({ins.max():.2f}) | "
          + (f"{np.median(bey):.2f} ({bey.max():.2f})" if len(bey) else "—") + f" | {sh:.2f} |")
print()
for r in sorted(rows, key=lambda r: -r["beyond"] if not np.isnan(r["beyond"]) else 0)[:12]:
    print(f"- {r['case']}: {r['outcome']}, inside {r['inside']:.2f} px, beyond {r['beyond']:.2f} px (share {r['share']:.2f})")
