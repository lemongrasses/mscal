"""Calibration benchmark on the public datasets (plan: docs/evidence/benchmark_plan.md).

Every case runs in its own workspace through the mscal CLI (the same engine services as the GUI):
import, task, `mscal run` under /usr/bin/time -v (wall, CPU, peak RSS), validation with the default
acceptance settings, comparison with the dataset's reference. One JSON line per case goes to
<out>/results.jsonl, failures included; nothing is re-run to pass.

usage: python3 -I scripts/bench/bench.py <batch> --mscal <binary> --data <datasets root> --out <dir>
           [--only <substring>] [--list]
batches: intrinsics, imu_noise, camera_imu, lidar_camera, lidar_imu, holdout_* (see BATCHES)
"""
import argparse
import glob
import json
import os
import random
import re
import shutil
import subprocess
import sys
import time

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import refs  # noqa: E402

REPO = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
ACCURACY = {  # benchmark criteria, fixed in the plan before any run
    "camera_intrinsics": {"max_px": 1.0, "rms_px": 0.5},
    "imu_noise": {"N_ratio": (0.75, 1.25), "K_ratio": (0.5, 2.0)},
    "camera_imu": {"rot_deg": 0.5, "trans_m": 0.020, "shift_s": 0.002},
    "lidar_camera": {"rot_deg": 0.5, "trans_m": 0.050},
    "lidar_imu": {"rot_deg": 0.5, "trans_m": 0.030},
}


def revision():
    r = subprocess.run(["git", "-C", REPO, "rev-parse", "--short", "HEAD"], capture_output=True, text=True)
    d = subprocess.run(["git", "-C", REPO, "status", "--porcelain", "--", "src", "apps"], capture_output=True, text=True)
    return r.stdout.strip() + ("+dirty" if d.stdout.strip() else "")


class Workspace:
    def __init__(self, binary, root):
        self.m, self.root = binary, root
        shutil.rmtree(root, ignore_errors=True)
        os.makedirs(os.path.dirname(root), exist_ok=True)
        self.env = dict(os.environ, MSCAL_WORKSPACE=root)
        self.cli("init", root)

    def cli(self, *args, check=True):
        r = subprocess.run([self.m, *args], env=self.env, capture_output=True, text=True)
        if check and r.returncode:
            raise RuntimeError(f"mscal {' '.join(args[:3])}: {r.stderr.strip() or r.stdout.strip()}")
        return r.stdout

    def latest(self, sub, pattern):
        files = sorted(glob.glob(f"{self.root}/{sub}/{pattern}"), key=os.path.getmtime)
        return json.load(open(files[-1])) if files else None

    def params_from_run(self, run_id, kind, sensor, label):
        """A run's result as an external parameter set (mscal_json export, imported back)."""
        out = os.path.join(self.root, "_export_" + run_id)
        self.cli("export", "--run", run_id, "--out", out)
        files = [f for f in glob.glob(out + "/*.json") if "report" not in f]
        self.cli("params", "import", files[0], "--format", "mscal_json", "--kind", kind, "--sensor", sensor,
                 "--source-type", "manual", "--description", f"benchmark: mscal run {run_id} ({label})", "--name", label)
        return self.cli("params", "list").split()[0]

    def run_timed(self, task="latest"):
        """mscal run under /usr/bin/time -v; returns (run record, timing)."""
        t0 = time.time()
        r = subprocess.run(["/usr/bin/time", "-v", self.m, "run", task], env=self.env, capture_output=True, text=True)
        wall = time.time() - t0
        info = {"wall_s": wall, "exit": r.returncode}
        for key, pat in (("user_s", r"User time \(seconds\): ([\d.]+)"), ("sys_s", r"System time \(seconds\): ([\d.]+)"),
                         ("max_rss_mb", r"Maximum resident set size \(kbytes\): (\d+)")):
            m = re.search(pat, r.stderr)
            if m:
                info[key] = float(m.group(1)) / (1024 if key == "max_rss_mb" else 1)
        run = self.latest("runs", "run_*/run.json")
        return run, info

    def validate(self, run_id):
        r = self.cli("validate", run_id, check=False)
        v = self.latest("validations", "*.json")
        if not v or v.get("run_id") != run_id:
            return {"outcome": "not_run", "message": r.strip()[-300:]}
        bad = [{"id": c["id"], "status": c["status"], "class": c["check_class"], "value": c.get("value"), "threshold": c.get("threshold")}
               for c in v["checks"] if c["status"] not in ("passed",) and c.get("enabled", True)]
        return {"outcome": v["outcome"], "not_passed": bad}


def emit(out, row):
    with open(os.path.join(out, "results.jsonl"), "a") as f:
        f.write(json.dumps(row, default=float) + "\n")
    acc = row.get("accurate")
    print(f"{row['case']:<58} {row['status']:<10} val={row.get('validation', {}).get('outcome', '-'):<12} "
          f"acc={acc!s:<5} {row.get('summary', '')}  [{row.get('timing', {}).get('wall_s', 0):.0f} s]", flush=True)


def base_row(batch, case, kind, dataset, variant, settings):
    return {"batch": batch, "case": case, "kind": kind, "dataset": dataset, "variant": variant, "settings": settings,
            "revision": REV, "started": time.strftime("%Y-%m-%dT%H:%M:%S")}


def finish(row, ws, run, timing, evaluate):
    row["timing"] = timing
    if run is None:
        row.update(status="no_run", message="no run record")
        return row
    row["run_id"] = run["id"]
    row["status"] = run["status"]
    row["message"] = run.get("message", "")
    row["validation"] = ws.validate(run["id"])
    if run["status"] == "succeeded":
        try:
            row.update(evaluate(run))
        except Exception as e:  # evaluator problem: kept, reported
            row["eval_error"] = repr(e)
    return row


# ---------------------------------------------------------------- camera intrinsics

def asl_frames(root, cam):
    """Frames listed in data.csv whose image exists (the local EuRoC cam1 copies are incomplete)."""
    rows = [l.split(",")[1].strip() for l in open(f"{root}/mav0/{cam}/data.csv") if l[:1].isdigit()]
    return [f"mav0/{cam}/data/{f}" for f in rows if os.path.exists(f"{root}/mav0/{cam}/data/{f}")]


def intrinsics_cases(D, holdout):
    e, t = f"{D}/euroc/calibration_datasets", f"{D}/tum_vi/extracted"
    mh = f"{D}/euroc/extracted/MH_04_difficult/mav0"
    tref = f"{t}/reference/pinhole-equi-%s/pinhole-equi-%s/camchain-imucam-imucalib.yaml"
    cases = []
    for cam in (["cam1"] if holdout else ["cam0"]):
        ref = (lambda c=cam: refs.cam_euroc(f"{mh}/{c}/sensor.yaml")) if cam == "cam0" else None
        for seq, tgt in (("cam_april", "april_6x6.yaml"), ("cam_checkerboard", "checkerboard_7x6.yaml")):
            cases.append(dict(name=f"euroc/{seq}/{cam}", path=f"{e}/{seq}", reader="euroc_asl", stream=cam, model="pinhole-radtan",
                              target=["--target", f"{e}/{seq}/{tgt}"], ref=ref, frames=lambda p=f"{e}/{seq}", c=cam: asl_frames(p, c)))
        for res in ("512", "1024"):
            p = f"{t}/exported_euroc_{res}_16/dataset-calib-cam1_{res}_16"
            cases.append(dict(name=f"tumvi/calib-cam1_{res}/{cam}", path=p, reader="euroc_asl", stream=cam, model="pinhole-equi",
                              target=["--target", f"{t}/reference/april_6x6_80x80cm/april_6x6_80x80cm.yaml"],
                              ref=lambda r=res, c=cam: refs.cam_kalibr(tref % (r, r), c), frames=lambda p=p, c=cam: asl_frames(p, c)))
    for drive in KITTI_DRIVES:
        date = drive[:10]
        for idx in (["01", "02", "03"] if holdout else ["00"]):
            p = f"{D}/kitti_raw/extracted/{date}/{drive}_extract"
            cases.append(dict(name=f"kitti/{drive}/image_{idx}", path=p, reader="kitti_raw", stream=f"image_{idx}", model="pinhole-radtan",
                              target=["--set", KITTI_TARGET], ref=lambda d=date, i=idx: refs.cam_kitti(f"{D}/kitti_raw/extracted/{d}/calib_cam_to_cam.txt", i),
                              frames=lambda p=p, i=idx: [f"image_{i}/data/{f}" for f in sorted(os.listdir(f"{p}/image_{i}/data"))]))
    if holdout:  # TUM-VI sequences downloaded for the hold-out (never used in development), both cameras
        for n in range(2, 9):
            p = f"{t}/exported_euroc_512_16/dataset-calib-cam{n}_512_16"
            for cam in ("cam0", "cam1"):
                cases.append(dict(name=f"tumvi/calib-cam{n}_512/{cam}", path=p, reader="euroc_asl", stream=cam, model="pinhole-equi",
                                  target=["--target", f"{t}/reference/april_6x6_80x80cm/april_6x6_80x80cm.yaml"],
                                  ref=lambda c=cam: refs.cam_kalibr(tref % ("512", "512"), c), frames=lambda p=p, c=cam: asl_frames(p, c)))
    if not holdout:
        p = f"{D}/own/camera_checkerboard_smoke_002"
        cases.append(dict(name="own/smoke_002/left", path=p, reader="image_folder", stream="images", model="pinhole-radtan",
                          target=["--set", 'target={"type":"checkerboard","rows":8,"cols":9,"square_size_m":0.06}'],
                          ref=lambda: refs.cam_opencv_yml(f"{p}/ref_result/cam_left_0607.yml", (1280, 720)),
                          frames=lambda p=p: [f"images/{f}" for f in sorted(os.listdir(f"{p}/images"))]))
    return cases


def run_intrinsics_case(batch, c, variant, settings, out):
    ws = Workspace(ARGS.mscal, f"{out}/ws/{c['name'].replace('/', '__')}__{variant}")
    row = base_row(batch, f"{c['name']} [{variant}]", "camera_intrinsics", c["name"], variant, settings)
    try:
        ws.cli("sensor", "add", "cam", "--role", "camera")
        ws.cli("dataset", "import", c["path"], "--reader", c["reader"], "--bind", f"{c['stream']}=cam")
        sets = [a for k, v in settings.items() for a in ("--set", f"{k}={json.dumps(v)}")]
        ws.cli("task", "create", "--kind", "camera_intrinsics", "--sensor", "cam", "--dataset", "latest", *c["target"],
               "--set", f"camera_model={c['model']}", *sets)
    except RuntimeError as e:
        row.update(status="setup_failed", message=str(e))
        return row, None
    run, timing = ws.run_timed()

    def evaluate(run):
        r = run["result"]
        est = refs.cam_from_result(r)
        out = {"result": {"fx": r["intrinsics"]["fx"], "fy": r["intrinsics"]["fy"], "cx": r["intrinsics"]["cx"], "cy": r["intrinsics"]["cy"],
                          "dist": r["distortion"]["coefficients"], "rms_px": r.get("rms_reprojection_px")},
               "diagnostics": {k: run["diagnostics"].get(k) for k in ("views_used", "frames_detected", "frames_searched", "coverage_fraction")
                               if k in run["diagnostics"]}}
        if c["ref"] is None:
            out.update(accurate=None, summary="no reference")
            return out
        e = refs.intrinsics_error(est, c["ref"]())
        out["error"] = e
        a = ACCURACY["camera_intrinsics"]
        out["accurate"] = e["max_px"] <= a["max_px"] and e["rms_px"] <= a["rms_px"]
        out["summary"] = (f"model diff rms {e['rms_px']:.2f} max {e['max_px']:.2f} px, fx {e['dfx_pct']:+.2f}%, "
                          f"cx {e['dcx_px']:+.1f} cy {e['dcy_px']:+.1f} px, reproj {r.get('rms_reprojection_px', 0):.3f}")
        return out

    return finish(row, ws, run, timing, evaluate), ws


def batch_intrinsics(name, out, holdout=False):
    for c in intrinsics_cases(ARGS.data, holdout):
        if ARGS.only and ARGS.only not in c["name"]:
            continue
        variants = [("default", {})]
        if c["model"] == "pinhole-radtan":
            variants.append(("k3", {"estimate_k3": True}))
        frames = c["frames"]()
        n = len(frames)
        spread = [frames[int(round(i))] for i in np.linspace(0, n - 1, min(n, 300))]  # what the default searches
        for seed in range(1, 6):
            sub = sorted(random.Random(seed).sample(spread, max(1, len(spread) // 2)))
            variants.append((f"subset{seed}", {"frames": sub}))
        for v, s in variants:
            row, _ = run_intrinsics_case(name, c, v, s, out)
            if "frames" in s:
                row["settings"] = {"frames": f"{len(s['frames'])} of {len(spread)} (seed {v[-1]})"}
            emit(out, row)


# ---------------------------------------------------------------- IMU noise

def batch_imu_noise(name, out):
    npy = f"{ARGS.data}/tum_vi/raw/imu_static/dataset-calib-imu-static2.npy"
    length = 401088.76  # s (catalog, observed)
    windows = [("whole", 0.0, 0.0)]
    for n in (4, 12):
        windows += [(f"{n}x{i + 1}", length * i / n, length * (i + 1) / n) for i in range(n)]
    for label, a, b in windows:
        if ARGS.only and ARGS.only not in label:
            continue
        settings = {"start_s": a, "end_s": b}
        ws = Workspace(ARGS.mscal, f"{out}/ws/imu_noise__{label}")
        row = base_row(name, f"tumvi/imu-static2 [{label}]", "imu_noise", "tumvi/imu-static2", label, settings)
        try:
            ws.cli("sensor", "add", "imu", "--role", "imu")
            ws.cli("dataset", "import", npy, "--bind", "imu=imu")
            ws.cli("task", "create", "--kind", "imu_noise", "--sensor", "imu", "--dataset", "latest",
                   "--set", f"start_s={a}", "--set", f"end_s={b}")
        except RuntimeError as e:
            emit(out, dict(row, status="setup_failed", message=str(e)))
            continue
        run, timing = ws.run_timed()

        def evaluate(run):
            r = run["result"]
            e = refs.imu_noise_error(r)
            acc = ACCURACY["imu_noise"]
            ok = all(e[f"{s}_{x}_N_ratio"] is not None and acc["N_ratio"][0] <= e[f"{s}_{x}_N_ratio"] <= acc["N_ratio"][1] and
                     e[f"{s}_{x}_K_ratio"] is not None and acc["K_ratio"][0] <= e[f"{s}_{x}_K_ratio"] <= acc["K_ratio"][1]
                     for s in ("gyro", "accel") for x in "xyz")
            n = [e[f"{s}_{x}_N_ratio"] for s in ("gyro", "accel") for x in "xyz"]
            k = [e[f"{s}_{x}_K_ratio"] for s in ("gyro", "accel") for x in "xyz"]
            fmt = lambda v: "-" if v is None else f"{v:.2f}"  # noqa: E731
            return {"error": e, "accurate": ok, "hours": ((b or length) - a) / 3600,
                    "summary": f"N/ref {' '.join(fmt(v) for v in n)}  K/ref {' '.join(fmt(v) for v in k)}"}

        emit(out, finish(row, ws, run, timing, evaluate))


# ---------------------------------------------------------------- camera-IMU

def camera_imu_cases(D, holdout, res_extra=None):
    e, t = f"{D}/euroc/calibration_datasets", f"{D}/tum_vi/extracted"
    chain = f"{t}/reference/pinhole-equi-%s/pinhole-equi-%s/camchain-imucam-imucalib.yaml"
    cases = []
    if res_extra:  # extra hold-out (added after the first one): calib-imu2-4 at 1024 px, both cameras
        for n in (2, 3, 4):
            for cam in ("cam0", "cam1"):
                cases.append(dict(name=f"tumvi/calib-imu{n}_1024/{cam}", cam_seq=f"{t}/exported_euroc_1024_16/dataset-calib-cam1_1024_16",
                                  imu_seq=f"{t}/exported_euroc_1024_16/dataset-calib-imu{n}_1024_16", cam=cam, model="pinhole-equi",
                                  target=f"{t}/reference/april_6x6_80x80cm/april_6x6_80x80cm.yaml",
                                  cam_target=f"{t}/reference/april_6x6_80x80cm/april_6x6_80x80cm.yaml",
                                  ref=lambda c=cam: refs.kalibr_T_cam_imu(chain % ("1024", "1024"), c),
                                  ref_intrinsics=("kalibr", chain % ("1024", "1024")), intr_area=560))
        return cases
    for cam in (["cam1"] if holdout else ["cam0"]):
        cases.append(dict(name=f"euroc/imu_april/{cam}", cam_seq=f"{e}/cam_april", imu_seq=f"{e}/imu_april", cam=cam, model="pinhole-radtan",
                          target=f"{e}/imu_april/april_6x6.yaml", cam_target=f"{e}/cam_april/april_6x6.yaml",
                          ref=lambda c=cam: refs.euroc_T_cam_imu(f"{e}/imu_april/mav0/{c}/sensor.yaml"),
                          ref_intrinsics=("euroc", f"{D}/euroc/extracted/MH_04_difficult/mav0/{cam}/sensor.yaml") if cam == "cam0" else None,
                          intr_area=None))
        for res in ("512", "1024"):
            cases.append(dict(name=f"tumvi/calib-imu1_{res}/{cam}", cam_seq=f"{t}/exported_euroc_{res}_16/dataset-calib-cam1_{res}_16",
                              imu_seq=f"{t}/exported_euroc_{res}_16/dataset-calib-imu1_{res}_16", cam=cam, model="pinhole-equi",
                              target=f"{t}/reference/april_6x6_80x80cm/april_6x6_80x80cm.yaml",
                              cam_target=f"{t}/reference/april_6x6_80x80cm/april_6x6_80x80cm.yaml",
                              ref=lambda r=res, c=cam: refs.kalibr_T_cam_imu(chain % (r, r), c),
                              ref_intrinsics=("kalibr", chain % (res, res)), intr_area=560 if res == "1024" else 280))
    if holdout:  # downloaded TUM-VI sequences; mscal's intrinsics from calib-cam1_512 (same rig)
        for n in (2, 3, 4):
            for cam in ("cam0", "cam1"):
                cases.append(dict(name=f"tumvi/calib-imu{n}_512/{cam}", cam_seq=f"{t}/exported_euroc_512_16/dataset-calib-cam1_512_16",
                                  imu_seq=f"{t}/exported_euroc_512_16/dataset-calib-imu{n}_512_16", cam=cam, model="pinhole-equi",
                                  target=f"{t}/reference/april_6x6_80x80cm/april_6x6_80x80cm.yaml",
                                  cam_target=f"{t}/reference/april_6x6_80x80cm/april_6x6_80x80cm.yaml",
                                  ref=lambda c=cam: refs.kalibr_T_cam_imu(chain % ("512", "512"), c),
                                  ref_intrinsics=("kalibr", chain % ("512", "512")), intr_area=280))
    return cases


def euroc_as_camchain(sensor_yaml, path):
    """EuRoC sensor.yaml intrinsics written as a one-camera Kalibr camchain (for `params import`)."""
    import yaml
    s = yaml.safe_load(open(sensor_yaml))
    yaml.safe_dump({"cam0": {"camera_model": "pinhole", "intrinsics": s["intrinsics"], "distortion_model": "radtan",
                             "distortion_coeffs": s["distortion_coefficients"], "resolution": s["resolution"]}}, open(path, "w"))
    return path


def batch_camera_imu(name, out, holdout=False, res_extra=None):
    for c in camera_imu_cases(ARGS.data, holdout, res_extra):
        if ARGS.only and ARGS.only not in c["name"]:
            continue
        variants = [("own_intr", 0.1), ("own_intr_shift0.2", 0.2)]
        if c["ref_intrinsics"]:
            variants.append(("ref_intr", 0.1))
        for variant, shift in variants:
            ws = Workspace(ARGS.mscal, f"{out}/ws/{c['name'].replace('/', '__')}__{variant}")
            row = base_row(name, f"{c['name']} [{variant}]", "camera_imu", c["name"], variant, {"max_shift_s": shift})
            try:
                ws.cli("sensor", "add", "cam", "--role", "camera")
                ws.cli("sensor", "add", "imu", "--role", "imu")
                if variant.startswith("own"):  # mscal's intrinsics from the paired camera sequence, default settings
                    ws.cli("dataset", "import", c["cam_seq"], "--bind", f"{c['cam']}=cam")
                    ws.cli("task", "create", "--kind", "camera_intrinsics", "--sensor", "cam", "--dataset", "latest",
                           "--target", c["cam_target"], "--set", f"camera_model={c['model']}")
                    ws.cli("run", "latest")
                    irun = ws.latest("runs", "run_*/run.json")
                    if irun["status"] != "succeeded":
                        raise RuntimeError(f"intrinsics run {irun['status']}: {irun.get('message')}")
                    row["intrinsics_run"] = {"rms_px": irun["result"].get("rms_reprojection_px"), "fx": irun["result"]["intrinsics"]["fx"]}
                    if ARGS.intrinsics == "active":
                        # Addendum 4: as a user would, validate the intrinsics (within the case's declared radius for
                        # the fisheye TUM-VI lenses, as the dataset e2e) and adopt them; camera-IMU binds the Active
                        # result with its validated area of use. No fallback when the validation does not pass.
                        if c.get("intr_area"):
                            ws.cli("task", "acceptance", irun["task_id"], "--threshold", f"radial_coverage={c['intr_area']}")
                        iv = ws.validate(irun["id"])
                        row["intrinsics_validation"] = iv
                        if iv["outcome"] != "passed":
                            raise RuntimeError(f"intrinsics validation {iv['outcome']}: "
                                               + ", ".join(b["id"] for b in iv.get("not_passed", []) if b["class"] != "advisory"))
                        ws.cli("adopt", "latest", "--yes")
                        par = None
                    else:
                        par = ws.params_from_run(irun["id"], "camera_intrinsics", "cam", "mscal intrinsics")
                else:
                    fmt, path = c["ref_intrinsics"]
                    src = euroc_as_camchain(path, f"{ws.root}/_euroc_ref_camchain.yaml") if fmt == "euroc" else path
                    ws.cli("params", "import", src, "--format", "kalibr_camchain", "--kind", "camera_intrinsics", "--sensor", "cam",
                           "--select", "cam0" if fmt == "euroc" else c["cam"], "--source-type", "reference_dataset",
                           "--description", f"published reference intrinsics ({path})", "--name", "reference intrinsics")
                    par = ws.cli("params", "list").split()[0]
                ws.cli("dataset", "import", c["imu_seq"], "--bind", f"{c['cam']}=cam", "--bind", "imu0=imu")
                ws.cli("task", "create", "--kind", "camera_imu", "--sensor", "cam", "--sensor", "imu", "--dataset", "latest",
                       "--target", c["target"], *(["--input", f"intrinsics={par}"] if par else []), "--set", f"max_shift_s={shift}")
            except RuntimeError as e:
                emit(out, dict(row, status="setup_failed", message=str(e)))
                continue
            run, timing = ws.run_timed()

            def evaluate(run, c=c):
                T = refs.from_result(run["result"]["T_cam_imu"])
                err = refs.pose_error(T, c["ref"]())
                shift_s = run["result"]["timeshift_cam_imu_s"]
                a = ACCURACY["camera_imu"]
                d = run["diagnostics"]
                return {"error": dict(err, shift_s=shift_s), "T_cam_imu": T.tolist(),
                        "accurate": err["rot_deg"] <= a["rot_deg"] and err["trans_m"] <= a["trans_m"] and abs(shift_s) <= a["shift_s"],
                        "diagnostics": {k: d.get(k) for k in ("excitation_rad_s", "segments", "pairs", "inliers", "frames_posed", "frames",
                                                              "intrinsics_area_of_use")},
                        "summary": f"rot {err['rot_deg']:.3f} deg, trans {err['trans_m'] * 1e3:.1f} mm, shift {shift_s * 1e3:+.2f} ms"}

            emit(out, finish(row, ws, run, timing, evaluate))


# ---------------------------------------------------------------- LiDAR-camera

def perturbed(T, seed, rot_deg=0.0, trans_m=0.0):
    rng = np.random.default_rng(seed)
    axis = rng.normal(size=3)
    axis /= np.linalg.norm(axis)
    a = np.radians(rot_deg)
    Kx = np.array([[0, -axis[2], axis[1]], [axis[2], 0, -axis[0]], [-axis[1], axis[0], 0]])
    Rd = np.eye(3) + np.sin(a) * Kx + (1 - np.cos(a)) * Kx @ Kx
    d = rng.normal(size=3)
    d /= np.linalg.norm(d)
    return {"rotation": (Rd @ T[:3, :3]).tolist(), "translation": (T[:3, 3] + trans_m * d).tolist()}


def batch_lidar_camera(name, out, holdout=False):
    default_R = [[0, -1, 0], [0, 0, -1], [1, 0, 0]]
    for drive in KITTI_DRIVES:
        date = drive[:10]
        ddir = f"{ARGS.data}/kitti_raw/extracted/{date}"
        for idx in (["01", "02", "03"] if holdout else ["00"]):
            case = f"kitti/{drive}/image_{idx}"
            if ARGS.only and ARGS.only not in case:
                continue
            T_ref = refs.kitti_T_cam_velo(ddir, idx)
            priors = [("default", None), ("mount", {"rotation": default_R, "translation": [0, -0.08, -0.27]})]
            priors += [(f"ref_rot{a}", perturbed(T_ref, 100 + a, rot_deg=a)) for a in (2, 5, 10, 20)]
            priors += [(f"ref_trans{t}", perturbed(T_ref, 200 + int(t * 10), trans_m=t)) for t in (0.1, 0.3)]
            variants = [("ref_intr", p, v) for p, v in priors] + [("own_intr", "default", None)]
            for intr, prior, value in variants:
                variant = f"{intr}/{prior}"
                ws = Workspace(ARGS.mscal, f"{out}/ws/{case.replace('/', '__')}__{intr}__{prior}")
                settings = {"initial_T_cam_lidar": value} if value else {}
                row = base_row(name, f"{case} [{variant}]", "lidar_camera", case, variant, settings)
                try:
                    ws.cli("sensor", "add", "cam", "--role", "camera")
                    ws.cli("sensor", "add", "velo", "--role", "lidar")
                    ws.cli("dataset", "import", f"{ddir}/{drive}_extract", "--reader", "kitti_raw", "--bind", f"image_{idx}=cam",
                           "--bind", "velodyne_points=velo")
                    if intr == "ref_intr":
                        ws.cli("params", "import", f"{ddir}/calib_cam_to_cam.txt", "--format", "kitti_cam_to_cam", "--kind",
                               "camera_intrinsics", "--sensor", "cam", "--select", idx, "--source-type", "reference_dataset",
                               "--description", f"KITTI {date} K_{idx}/D_{idx}", "--name", "KITTI reference intrinsics")
                        par = ws.cli("params", "list").split()[0]
                    else:
                        ws.cli("task", "create", "--kind", "camera_intrinsics", "--sensor", "cam", "--dataset", "latest", "--set", KITTI_TARGET)
                        ws.cli("run", "latest")
                        irun = ws.latest("runs", "run_*/run.json")
                        if irun["status"] != "succeeded":
                            raise RuntimeError(f"intrinsics run {irun['status']}: {irun.get('message')}")
                        par = ws.params_from_run(irun["id"], "camera_intrinsics", "cam", "mscal intrinsics")
                    sets = ["--set", f"initial_T_cam_lidar={json.dumps(value)}"] if value else []
                    ws.cli("task", "create", "--kind", "lidar_camera", "--sensor", "cam", "--sensor", "velo", "--dataset", "latest",
                           "--set", KITTI_TARGET, "--input", f"intrinsics={par}", *sets)
                except RuntimeError as e:
                    emit(out, dict(row, status="setup_failed", message=str(e)))
                    continue
                run, timing = ws.run_timed()

                def evaluate(run, T_ref=T_ref):
                    T = refs.from_result(run["result"]["T_cam_lidar"])
                    err = refs.pose_error(T, T_ref)
                    a = ACCURACY["lidar_camera"]
                    d = run["diagnostics"]
                    return {"error": err, "accurate": err["rot_deg"] <= a["rot_deg"] and err["trans_m"] <= a["trans_m"],
                            "diagnostics": {k: d.get(k) for k in ("boards_detected", "boards_with_points", "normal_diversity", "distance_scale",
                                                                  "residual_rms_m", "board_distance_range_m", "camera_frame",
                                                                  "normal_agreement_held_out_median_deg")},
                            "summary": f"rot {err['rot_deg']:.2f} deg, trans {err['trans_m'] * 100:.1f} cm "
                                       f"(dx {err['dt_m'][0] * 100:+.1f} dy {err['dt_m'][1] * 100:+.1f} dz {err['dt_m'][2] * 100:+.1f})"}

                emit(out, finish(row, ws, run, timing, evaluate))


# ---------------------------------------------------------------- LiDAR-IMU

def batch_lidar_imu(name, out, holdout=False, sequence="uzh_run2"):
    conv = f"{ARGS.data}/hilti_2021/converted"
    cal = f"{ARGS.data}/hilti_2021/raw/calibration.yaml"
    if sequence == "lab_survey2":  # second recording (2026-10-29, owner-approved download), all three IMUs
        imus = {"imu0": "imu", "imu1": "os_imu", "imu2": "imu_adis"}
        windows = [("whole", f"{conv}/lab_survey2_full", {}), ("first_half", f"{conv}/lab_survey2_full", {"max_scans": 678})]
    else:
        imus = {"imu0": "imu", "imu1": "os_imu"} if not holdout else {"imu2": "imu_adis"}
        windows = [("w10_60", f"{conv}/uzh_run2_10s_60s", {})] if not holdout else []
        windows += [("whole", f"{conv}/uzh_run2_full", {}), ("first45", f"{conv}/uzh_run2_full", {"max_scans": 450}),
                    ("second45", f"{conv}/uzh_run2_45s_end", {}), ("whole_shift0.2", f"{conv}/uzh_run2_full", {"max_shift_s": 0.2})]
    for stream, ref_name in imus.items():
        for label, path, settings in windows:
            case = f"hilti/{sequence}/{ref_name} [{label}]"
            if ARGS.only and ARGS.only not in case:
                continue
            ws = Workspace(ARGS.mscal, f"{out}/ws/hilti__{sequence}__{ref_name}__{label}")
            row = base_row(name, case, "lidar_imu", f"hilti/{sequence}/{ref_name}", label, settings)
            try:
                ws.cli("sensor", "add", "ouster", "--role", "lidar")
                ws.cli("sensor", "add", "imu", "--role", "imu")
                ws.cli("dataset", "import", path, "--reader", "euroc_asl", "--bind", "lidar0=ouster", "--bind", f"{stream}=imu")
                sets = [a for k, v in settings.items() for a in ("--set", f"{k}={v}")]
                ws.cli("task", "create", "--kind", "lidar_imu", "--sensor", "ouster", "--sensor", "imu", "--dataset", "latest", *sets)
            except RuntimeError as e:
                emit(out, dict(row, status="setup_failed", message=str(e)))
                continue
            run, timing = ws.run_timed()

            def evaluate(run, ref_name=ref_name):
                T = refs.from_result(run["result"]["T_imu_lidar"])
                err = refs.pose_error(T, refs.hilti_T_imu_lidar(cal, ref_name))
                a = ACCURACY["lidar_imu"]
                d = run["diagnostics"]
                shift = run["result"]["timeshift_lidar_imu_s"]
                return {"error": dict(err, shift_s=shift), "accurate": err["rot_deg"] <= a["rot_deg"] and err["trans_m"] <= a["trans_m"],
                        "diagnostics": {k: d.get(k) for k in ("excitation_rad_s", "angular_acceleration_excitation_rad_s2", "odometry",
                                                              "segments", "accel", "scans", "rate_pairs", "correlation_peak")},
                        "summary": f"rot {err['rot_deg']:.3f} deg, trans {err['trans_m'] * 1e3:.1f} mm, shift {shift * 1e3:+.1f} ms"}

            emit(out, finish(row, ws, run, timing, evaluate))


# ---------------------------------------------------------------- shared constants

KITTI_DRIVES = ["2011_09_26_drive_0119", "2011_09_28_drive_0225", "2011_09_29_drive_0108", "2011_09_30_drive_0072", "2011_10_03_drive_0058"]
KITTI_TARGET = 'target={"type":"checkerboard_set","square_size_m":0.0995}'

BATCHES = {
    "intrinsics": lambda out: batch_intrinsics("intrinsics", out),
    "holdout_intrinsics": lambda out: batch_intrinsics("holdout_intrinsics", out, holdout=True),
    "imu_noise": lambda out: batch_imu_noise("imu_noise", out),
    "camera_imu": lambda out: batch_camera_imu("camera_imu", out),
    "holdout_camera_imu": lambda out: batch_camera_imu("holdout_camera_imu", out, holdout=True),
    "holdout2_camera_imu_1024": lambda out: batch_camera_imu("holdout2_camera_imu_1024", out, holdout=True, res_extra="1024"),
    "lidar_camera": lambda out: batch_lidar_camera("lidar_camera", out),
    "holdout_lidar_camera": lambda out: batch_lidar_camera("holdout_lidar_camera", out, holdout=True),
    "lidar_imu": lambda out: batch_lidar_imu("lidar_imu", out),
    "holdout_lidar_imu": lambda out: batch_lidar_imu("holdout_lidar_imu", out, holdout=True),
    "lidar_imu_lab": lambda out: batch_lidar_imu("lidar_imu_lab", out, sequence="lab_survey2"),
}

if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("batch", choices=sorted(BATCHES))
    ap.add_argument("--mscal", required=True)
    ap.add_argument("--data", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--only", default="")
    ap.add_argument("--intrinsics", choices=("params", "active"), default="params",
                    help="camera_imu own_* variants: mscal's intrinsics imported as a parameter set (cycles 1-3) or "
                         "validated and adopted (addendum 4)")
    ARGS = ap.parse_args()
    REV = revision()
    os.makedirs(ARGS.out, exist_ok=True)
    print(f"benchmark {ARGS.batch} on {REV}, binary {ARGS.mscal}", flush=True)
    BATCHES[ARGS.batch](ARGS.out)
