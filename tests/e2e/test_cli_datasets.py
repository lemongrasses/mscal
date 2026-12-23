"""CLI end to end on real datasets under $MSCAL_DATASETS (skipped when unset).

Numeric limits here are REGRESSION GUARDS derived from runs recorded in
docs/evidence/camera_intrinsics.md, not product acceptance tolerances.

usage: test_cli_datasets.py <path to mscal> [part ...]   (default: every part; ctest runs one entry for each)
A part whose data is not there is skipped (exit 77).
"""

import glob
import json
import os
import re
import sys

from mscal_e2e import SKIP, Cli, check, slot_of

ROOT = os.environ.get("MSCAL_DATASETS", "")


def euroc(binary):
    ds = os.path.join(ROOT, "euroc", "calibration_datasets", "cam_april")
    if not os.path.isdir(ds):
        print("EuRoC cam_april not found; skipping that part")
        return SKIP
    cli = Cli(binary, "euroc")
    try:
        cli("init", cli.ws)
        cli("sensor", "add", "cam0", "--role", "camera")
        cli("dataset", "import", ds, "--bind", "cam0=cam0")
        cli("task", "create", "--sensor", "cam0", "--dataset", "latest", "--target", os.path.join(ds, "april_6x6.yaml"))
        cli("run", "latest")
        run = cli.latest_run()
        check(run["status"] == "succeeded", run["message"])
        chosen = run["diagnostics"]["aprilgrid_border_probe"]["chosen"]
        check(chosen["tag_border_bits"] == 2, "EuRoC grid has 2-bit tag borders")
        check(run["diagnostics"]["frames_with_target"] >= 150, "AprilGrid detection yield regressed")
        check(run["diagnostics"]["rms_px"] < 0.8, "RMS regressed (guard)")
        cli("validate", "latest")
        cli("adopt", "latest", "--yes")
        out = cli("export", "--slot", slot_of(cli), "--out", os.path.join(cli.root, "export"))
        check(out.startswith("formal export"), out)
        print(f"EuRoC cam_april: fx={run['result']['intrinsics']['fx']:.2f} rms={run['diagnostics']['rms_px']:.3f}")
    finally:
        cli.cleanup()


def tum(binary):
    ds = os.path.join(ROOT, "tum_vi", "extracted", "exported_euroc_512_16", "dataset-calib-cam1_512_16")
    tgt = os.path.join(ROOT, "tum_vi", "extracted", "reference", "april_6x6_80x80cm", "april_6x6_80x80cm.yaml")
    if not (os.path.isdir(ds) and os.path.exists(tgt)):
        print("TUM-VI calib-cam1 not found; skipping that part")
        return SKIP
    cli = Cli(binary, "tum")
    try:
        cli("init", cli.ws)
        cli("sensor", "add", "cam0", "--role", "camera")
        cli("dataset", "import", ds, "--bind", "cam0=cam0")
        cli("task", "create", "--sensor", "cam0", "--dataset", "latest", "--target", tgt, "--set", "camera_model=pinhole-equi")
        cli("run", "latest")
        run = cli.latest_run()
        check(run["status"] == "succeeded", run["message"])
        cam = run["result"]["intrinsics"]
        # Reference comparison (Kalibr result shipped with TUM-VI): fx 190.978, cx 254.932, cy 256.897.
        # Guards: principal point within 2 px; focal within 2% (equidistant focal/k1 trade-off).
        check(abs(cam["cx"] - 254.932) < 2.0 and abs(cam["cy"] - 256.897) < 2.0, f"principal point {cam}")
        check(abs(cam["fx"] / 190.978 - 1.0) < 0.02, f"focal {cam['fx']}")
        # Validator 1.2 (requirement change, benchmark_plan.md addendum 2): the image is lit to the corners
        # (rays ~100 deg off the axis) but no target view reaches beyond ~80 deg: the distortion of the outer
        # band is not determined by the data, so the whole-image result fails radial_coverage.
        out = cli("validate", "latest", expect=3)
        check(": failed" in out.splitlines()[0], out)
        check(any(l.split()[:1] == ["failed"] and "radial_coverage" in l for l in out.splitlines()), out)
        # The user declares the part of the image they use (r <= 280 px, ~84 deg): validated within it, and
        # the validation and the export say so.
        task = cli_task(cli, "camera_intrinsics")
        cli("task", "acceptance", task, "--threshold", "radial_coverage=280")
        out = cli("validate", "latest")
        check(": passed" in out.splitlines()[0], out)
        check("area of use: r <= 280 px of the principal point (declared by the task" in out, out)
        cli("adopt", "latest", "--yes")
        exp = os.path.join(cli.root, "export")
        cli("export", "--slot", slot_of(cli), "--out", exp)
        with open(glob.glob(os.path.join(exp, "**", "calibration.json"), recursive=True)[0]) as f:
            area = json.load(f)["validation"]["area_of_use"]
        check(area["radius_px"] == 280 and area["source"].startswith("declared by the task"), area)
        with open(glob.glob(os.path.join(exp, "**", "opencv_camera.yaml"), recursive=True)[0]) as f:
            check("# validated within r <= 280 px" in f.read(), "area of use missing in opencv_camera.yaml")
        print(f"TUM-VI calib-cam1: fx={cam['fx']:.3f} cx={cam['cx']:.3f} cy={cam['cy']:.3f}")
    finally:
        cli.cleanup()


def own(binary):
    ds = os.path.join(ROOT, "own", "camera_checkerboard_smoke_002")
    if not os.path.isdir(ds):
        print("own checkerboard set not found; skipping that part")
        return SKIP
    cli = Cli(binary, "own")
    try:
        cli("init", cli.ws)
        cli("sensor", "add", "left", "--role", "camera")
        cli("dataset", "import", ds, "--reader", "image_folder", "--bind", "images=left")
        cli("task", "create", "--sensor", "left", "--dataset", "latest",
            "--set", 'target={"type":"checkerboard","rows":8,"cols":9,"square_size_m":0.06}',
            "--set", "max_detect_frames=0", "--set", "estimate_k3=true")
        cli("run", "latest")
        run = cli.latest_run()
        check(run["status"] == "succeeded", run["message"])
        check(len(run["result"]["distortion"]["coefficients"]) == 5, "k3 estimated")
        check(run["diagnostics"]["rms_px"] < 0.6, "RMS regressed (guard)")
        print(f"own smoke_002: fx={run['result']['intrinsics']['fx']:.2f} rms={run['diagnostics']['rms_px']:.3f}")
    finally:
        cli.cleanup()


def tum_imu(binary):
    npy = os.path.join(ROOT, "tum_vi", "raw", "imu_static", "dataset-calib-imu-static2.npy")
    if not os.path.exists(npy):
        print("TUM-VI imu-static2.npy not found; skipping that part")
        return SKIP
    cli = Cli(binary, "tum_imu")
    try:
        cli("init", cli.ws)
        cli("sensor", "add", "imu0", "--role", "imu")
        cli("dataset", "import", npy, "--bind", "imu=imu0")
        cli("task", "create", "--kind", "imu_noise", "--sensor", "imu0", "--dataset", "latest")
        cli("run", "latest")
        run = cli.latest_run()
        check(run["status"] == "succeeded", run["message"])
        res = run["result"]
        mean = lambda s, k: sum(res[s]["axes"][a][k] for a in "xyz") / 3
        # Reference comparison: TUM-VI published Allan values for this recording
        # (gyro N 8.0e-5, accel N 1.4e-3, gyro K 2.2e-6, accel K 8.6e-5). Guards: N within 20%,
        # K within a factor 2 (long-tau estimates are noisy).
        check(abs(mean("gyro", "N") / 8.0e-5 - 1) < 0.2, f"gyro N {mean('gyro', 'N')}")
        check(abs(mean("accel", "N") / 1.4e-3 - 1) < 0.2, f"accel N {mean('accel', 'N')}")
        check(0.5 < mean("gyro", "K") / 2.2e-6 < 2.0, f"gyro K {mean('gyro', 'K')}")
        check(0.5 < mean("accel", "K") / 8.6e-5 < 2.0, f"accel K {mean('accel', 'K')}")
        out = cli("validate", "latest")
        check(": passed" in out.splitlines()[0], out)
        print(f"TUM-VI imu-static2: gyro N {mean('gyro', 'N'):.3e} K {mean('gyro', 'K'):.3e}; "
              f"accel N {mean('accel', 'N'):.3e} K {mean('accel', 'K'):.3e}")
    finally:
        cli.cleanup()


def euroc_camera_imu(binary):
    base = os.path.join(ROOT, "euroc", "calibration_datasets")
    if not (os.path.isdir(os.path.join(base, "cam_april")) and os.path.isdir(os.path.join(base, "imu_april"))):
        print("EuRoC cam_april/imu_april not found; skipping that part")
        return SKIP
    import math
    cli = Cli(binary, "euroc_camimu")
    try:
        cli("init", cli.ws)
        cli("sensor", "add", "cam0", "--role", "camera")
        cli("sensor", "add", "imu0", "--role", "imu")
        cli("dataset", "import", os.path.join(base, "cam_april"), "--bind", "cam0=cam0")
        cli("task", "create", "--sensor", "cam0", "--dataset", "latest",
            "--target", os.path.join(base, "cam_april", "april_6x6.yaml"), "--set", "estimate_k3=true")
        # The camera-IMU task needs the Active intrinsics: missing input before adoption.
        cli("dataset", "import", os.path.join(base, "imu_april"), "--bind", "cam0=cam0", "--bind", "imu0=imu0")
        cli("task", "create", "--kind", "camera_imu_rotation", "--sensor", "cam0", "--sensor", "imu0",
            "--dataset", "latest", "--target", os.path.join(base, "imu_april", "april_6x6.yaml"))
        cli("run", "latest", expect=1)  # run.missing_input
        cli("run", cli_task(cli, "camera_intrinsics"))
        # Validator 1.2 (requirement change, benchmark_plan.md addendum 2): with k3 the polynomial folds back
        # before the image corners, inside the lit image: the Required distortion_monotonic fails.
        out = cli("validate", "latest", expect=3)
        check(any(l.split()[:1] == ["failed"] and "distortion_monotonic " in l + " " for l in out.splitlines()), out)
        # Without k3 (the default): passes, adopted, and the camera-IMU task binds it.
        cli("task", "create", "--sensor", "cam0", "--dataset", cli.latest_run()["datasets"][0]["dataset_id"],
            "--target", os.path.join(base, "cam_april", "april_6x6.yaml"))
        cli("run", "latest")
        out = cli("validate", "latest")
        check(": passed" in out.splitlines()[0], out)
        cli("adopt", "latest", "--yes")
        cli("run", cli_task(cli, "camera_imu_rotation"))
        run = cli.latest_run()
        check(run["status"] == "succeeded", run["message"])
        check(len(run["inputs"]) == 1 and run["inputs"][0]["name"] == "intrinsics", "intrinsics input bound")
        R = run["result"]["T_cam_imu"]["rotation"]
        # Reference: EuRoC sensor.yaml T_BS(cam0), sensor->body(IMU); T_cam_imu = inverse.
        with open(os.path.join(base, "imu_april", "mav0", "cam0", "sensor.yaml")) as f:
            data = [float(x) for x in f.read().split("data:")[1].split("]")[0].replace("[", "").split(",")]
        Rbs = [[data[0], data[1], data[2]], [data[4], data[5], data[6]], [data[8], data[9], data[10]]]
        # angle of R_ref^T R with R_ref = Rbs^T  ->  trace(Rbs R)
        tr = sum(Rbs[i][k] * R[k][i] for i in range(3) for k in range(3))
        angle = math.degrees(math.acos(max(-1.0, min(1.0, (tr - 1) / 2))))
        shift_ms = run["result"]["timeshift_cam_imu_s"] * 1e3
        # Guards (reference comparison): rotation within 0.5 deg of EuRoC's T_BS; |shift| < 2 ms
        # (EuRoC camera and IMU are hardware-synchronised).
        check(angle < 0.5, f"rotation differs from EuRoC T_BS by {angle:.3f} deg")
        check(abs(shift_ms) < 2.0, f"time shift {shift_ms:.2f} ms")
        out = cli("validate", "latest")
        check(": passed" in out.splitlines()[0], out)
        print(f"EuRoC camera-IMU rotation: {angle:.3f} deg from T_BS^-1, timeshift {shift_ms:.2f} ms")
        area_report(run, "EuRoC camera-IMU rotation")
        # Full extrinsic (kind camera_imu): translation vs T_BS^-1, t_ref = -R_BS^T t_BS.
        cli("task", "create", "--kind", "camera_imu", "--sensor", "cam0", "--sensor", "imu0",
            "--dataset", "latest", "--target", os.path.join(base, "imu_april", "april_6x6.yaml"))
        cli("run", "latest")
        run = cli.latest_run()
        check(run["status"] == "succeeded", run["message"])
        check(run["algorithm_id"] == "camera_imu.accel_lever_arm", run["algorithm_id"])  # the kind's default method
        t = run["result"]["T_cam_imu"]["translation"]
        t_bs = [data[3], data[7], data[11]]
        t_ref = [-sum(Rbs[k][i] * t_bs[k] for k in range(3)) for i in range(3)]
        dt_mm = 1000 * math.sqrt(sum((t[i] - t_ref[i]) ** 2 for i in range(3)))
        # Guard (reference comparison, recorded 10.0 mm): within 20 mm of EuRoC's T_BS translation.
        check(dt_mm < 20.0, f"translation differs from EuRoC T_BS^-1 by {dt_mm:.1f} mm")
        out = cli("validate", "latest")
        check(": passed" in out.splitlines()[0], out)
        print(f"EuRoC camera-IMU translation: {dt_mm:.1f} mm from T_BS^-1")
        # What is drawn and said of it (engine::sensor_pose): the camera in the IMU's axes, which is what T_BS documents, so
        # nothing is inverted here. Reference comparison; the guards are regression guards, not acceptance limits. The side
        # is checked where the documented offset is larger than the guard (x, y; z is only 1 cm).
        line = next(l for l in out.splitlines() if "Position of the camera in the IMU's axes" in l)
        shown = [float(v.replace("−", "-")) / 100 for v in re.findall(r"[xyz] ([+−]?[0-9.]+) cm", line)]
        check(len(shown) == 3, line)
        off_mm = 1000 * math.dist(shown, t_bs)
        check(off_mm < 20.0, f"shown {line.strip()}: {off_mm:.1f} mm from T_BS {t_bs}")
        check(all(shown[i] * t_bs[i] > 0 for i in (0, 1)), f"wrong side: {line.strip()}, T_BS {t_bs}")
        for name, column in (("x (right in the picture)", 0), ("y (down in the picture)", 1), ("z (viewing direction)", 2)):
            axis = max(range(3), key=lambda i: abs(Rbs[i][column]))
            expected = f"Camera {name}: IMU {'+' if Rbs[axis][column] > 0 else '−'}{'xyz'[axis]},"
            check(expected in out, f"not said: {expected}\n{out}")
        print(f"EuRoC camera-IMU drawing: {off_mm:.1f} mm from T_BS, same sides and axes")
        area_report(run, "EuRoC camera-IMU")

        def euroc_angle(R):
            tr = sum(Rbs[i][k] * R[k][i] for i in range(3) for k in range(3))
            return math.degrees(math.acos(max(-1.0, min(1.0, (tr - 1) / 2))))
        refined_camera_imu(cli, os.path.join(base, "imu_april", "april_6x6.yaml"), euroc_angle, t_ref, "EuRoC", 20.0)
        # Regression guards, 2026-12-23, measured 0.360 deg and 8.6 mm. Predicted before building: under 0.3 deg, missed; the camera
        # calibration made here moves every method by 0.1 to 0.2 deg (docs/evidence/camera_imu_comparison.md). 0.5 deg as for the others.
        gyro_attitude_camera_imu(cli, os.path.join(base, "imu_april", "april_6x6.yaml"), euroc_angle, t_ref, "EuRoC", 0.5, 10.0)
    finally:
        cli.cleanup()


def area_report(run, label):
    """Camera-IMU within the intrinsics' validated area of use (benchmark_plan.md addendum 3): the area comes from
    the adopted intrinsics' validation, no corner beyond it was used; prints the counts for the evidence."""
    a = run["diagnostics"]["intrinsics_area_of_use"]
    check(a["source"] == "validated", f"{label}: area of use source {a['source']}")
    check(a["max_corner_radius_used_px"] <= a["radius_px"] + 1e-6, f"{label}: corner used beyond the area")
    print(f"{label} area of use r <= {a['radius_px']:.0f} px: corners {a['corners_used']} used, {a['corners_excluded']} beyond; "
          f"views {a['views_posed']} of {a['views_posed_without_area']} posed kept ({a['views_excluded']} with < 12 corners left)")


def refined_camera_imu(cli, tgt, angle_from_ref, t_ref, label, guard_mm):
    """camera_imu with refine = ceres next to the linear result (skipped when the build has no Ceres).
    Reference comparison only: the references are Kalibr batch estimates, not ground truth."""
    import math
    import subprocess
    import time
    env = dict(os.environ, MSCAL_WORKSPACE=cli.ws)
    p = subprocess.run([cli.binary, "task", "create", "--kind", "camera_imu", "--sensor", "cam0", "--sensor", "imu0",
                        "--dataset", "latest", "--target", tgt, "--set", "refine=ceres"],
                       env=env, capture_output=True, text=True)
    if p.returncode != 0:
        print(f"{label}: refine=ceres not available in this build ({p.stderr.strip()[:80]}); skipping")
        return
    start = time.time()
    cli("run", "latest")
    seconds = time.time() - start
    run = cli.latest_run()
    check(run["status"] == "succeeded", run["message"])
    R = run["result"]["T_cam_imu"]["rotation"]
    t = run["result"]["T_cam_imu"]["translation"]
    angle = angle_from_ref(R)
    dt_mm = 1000 * math.sqrt(sum((t[i] - t_ref[i]) ** 2 for i in range(3)))
    shift_ms = run["result"]["timeshift_cam_imu_s"] * 1e3
    d = run["diagnostics"]["refined"]
    seg = d["segments"]
    out = cli("validate", "latest")
    area_report(run, f"{label} refined")
    print(f"{label} refined (ceres): rotation {angle:.3f} deg, translation {dt_mm:.1f} mm, timeshift {shift_ms:.2f} ms; "
          f"reprojection {d['reprojection_rms_px']:.3f} px, halves {seg['rotation_diff_deg']:.3f} deg / "
          f"{seg['translation_diff_m'] * 1000:.1f} mm / {seg['timeshift_diff_ms']:.2f} ms; "
          f"refine {d['seconds']:.1f} s ({d['threads']} threads), run {seconds:.1f} s; validation: "
          f"{out.splitlines()[0].split(': ')[-1]}")
    # Guards (reference comparison): no worse than the linear result's guard.
    check(dt_mm < guard_mm, f"{label} refined translation {dt_mm:.1f} mm")
    check(angle < 0.5, f"{label} refined rotation {angle:.3f} deg")


def gyro_attitude_camera_imu(cli, tgt, angle_from_ref, t_ref, label, guard_deg, guard_mm):
    """camera_imu by its second method (turning from the gyro), next to the standard one. Dataset replay against a published
    reference (a Kalibr batch estimate, not ground truth); the limits are regression guards, not acceptance limits."""
    import math
    cli("task", "create", "--kind", "camera_imu", "--algorithm", "camera_imu.gyro_attitude", "--sensor", "cam0", "--sensor", "imu0",
        "--dataset", "latest", "--target", tgt)
    cli("run", "latest")
    run = cli.latest_run()
    check(run["status"] == "succeeded", run["message"])
    check(run["algorithm_id"] == "camera_imu.gyro_attitude", run["algorithm_id"])
    angle = angle_from_ref(run["result"]["T_cam_imu"]["rotation"])
    t = run["result"]["T_cam_imu"]["translation"]
    dt_mm = 1000 * math.sqrt(sum((t[i] - t_ref[i]) ** 2 for i in range(3)))
    shift_ms = run["result"]["timeshift_cam_imu_s"] * 1e3
    d = run["diagnostics"]
    seg, own = d["segments"], d["gyro_attitude"]
    # Which rule was used is said with the run; with the 6 sigma rule off no picture is left out, and none is spoken of.
    check(own["leave_out_beyond_6_sigma"] is False and "left out" not in run["message"], run["message"])
    out = cli("validate", "latest")
    print(f"{label} turning from the gyro: rotation {angle:.3f} deg, translation {dt_mm:.1f} mm, timeshift {shift_ms:.2f} ms; "
          f"halves {seg['rotation_diff_deg']:.3f} deg / {seg['translation_diff_m'] * 1000:.1f} mm / {seg['timeshift_diff_ms']:.2f} ms; "
          f"scale {d['accel']['trajectory_scale']:.4f}, corners as {own['sigma_px']:.2f} px, {own['stretches']} stretches; "
          f"validation: {out.splitlines()[0].split(': ')[-1]}")
    check(angle < guard_deg, f"{label} rotation {angle:.3f} deg")
    check(dt_mm < guard_mm, f"{label} translation {dt_mm:.1f} mm")
    check(abs(shift_ms) < 1.0, f"{label} time shift {shift_ms:.2f} ms")
    # A candidate, whatever its checks say.
    check(": passed" in out.splitlines()[0] and "not formally accepted" in out, out)


def tum1024_camera_imu(binary):
    base = os.path.join(ROOT, "tum_vi", "extracted")
    cam = os.path.join(base, "exported_euroc_1024_16", "dataset-calib-cam1_1024_16")
    imu = os.path.join(base, "exported_euroc_1024_16", "dataset-calib-imu1_1024_16")
    tgt = os.path.join(base, "reference", "april_6x6_80x80cm", "april_6x6_80x80cm.yaml")
    ref = os.path.join(base, "reference", "pinhole-equi-1024", "pinhole-equi-1024", "camchain-imucam-imucalib.yaml")
    if not all(os.path.exists(p) for p in (cam, imu, tgt, ref)):
        print("TUM-VI 1024 calib-cam1/calib-imu1/reference not found; skipping that part")
        return SKIP
    import math
    import re
    with open(ref) as f:
        lines = f.read().split("T_cam_imu:")[1].splitlines()[1:4]
    Rref = [[float(x) for x in re.search(r"\[(.*)\]", l).group(1).split(",")[:3]] for l in lines]
    cli = Cli(binary, "tum1024_camimu")
    try:
        cli("init", cli.ws)
        cli("sensor", "add", "cam0", "--role", "camera")
        cli("sensor", "add", "imu0", "--role", "imu")
        cli("dataset", "import", cam, "--bind", "cam0=cam0")
        cli("task", "create", "--sensor", "cam0", "--dataset", "latest", "--target", tgt,
            "--set", "camera_model=pinhole-equi", "--set", "max_detect_frames=0")
        cli("run", "latest")
        run = cli.latest_run()
        check(run["status"] == "succeeded", run["message"])
        check(run["diagnostics"]["aprilgrid_border_probe"]["chosen"]["separate_corners"] == 1,
              "TUM-VI print needs corner separation")
        k = run["result"]["intrinsics"]
        # Reference comparison (Kalibr, pinhole-equi-1024): fx 380.81, cx 510.29, cy 514.33.
        check(abs(k["fx"] / 380.810 - 1.0) < 0.01, f"focal {k['fx']}")
        check(abs(k["cx"] - 510.295) < 2.0 and abs(k["cy"] - 514.330) < 2.0, f"principal point {k}")
        # Validator 1.2 (requirement change, addendum 2): the whole lit image is judged by how far the pictures reach. Whether
        # they do here depends on which pictures the fit keeps (KI-31: 34 of 50 before KI-18, reach too short; all 50 since, reach
        # enough), so what is tested is that the verdict follows the reach. That a reach too short fails: the 512 case above.
        p = cli.raw("validate", "latest", expect=None)
        out = p.stdout.strip()
        reach = [l.split() for l in out.splitlines() if "radial_coverage" in l]
        check(len(reach) == 1 and reach[0][4] == ">=", out)
        enough = float(reach[0][3]) >= float(reach[0][5])
        check(reach[0][0] == ("passed" if enough else "failed"), out)
        check((": passed" if enough else ": failed") in out.splitlines()[0], out)
        check(p.returncode == (0 if enough else 3), f"exit {p.returncode}\n{out}")
        # Validated for the declared area of use (r <= 560 px, ~84 deg, as the 512 case above).
        cli("task", "acceptance", cli_task(cli, "camera_intrinsics"), "--threshold", "radial_coverage=560")
        out = cli("validate", "latest")
        check(": passed" in out.splitlines()[0], out)
        cli("adopt", "latest", "--yes")
        cli("dataset", "import", imu, "--bind", "cam0=cam0", "--bind", "imu0=imu0")
        cli("task", "create", "--kind", "camera_imu_rotation", "--sensor", "cam0", "--sensor", "imu0",
            "--dataset", "latest", "--target", tgt)
        cli("run", "latest")
        run = cli.latest_run()
        check(run["status"] == "succeeded", run["message"])
        R = run["result"]["T_cam_imu"]["rotation"]
        tr = sum(Rref[k][i] * R[k][i] for i in range(3) for k in range(3))  # trace(Rref^T R)
        angle = math.degrees(math.acos(max(-1.0, min(1.0, (tr - 1) / 2))))
        shift_ms = run["result"]["timeshift_cam_imu_s"] * 1e3
        # Guards (reference comparison): rotation within 0.5 deg of TUM's T_cam_imu; |shift| < 2 ms
        # (TUM-VI reports 0.0 after hardware time synchronisation).
        check(angle < 0.5, f"rotation differs from TUM T_cam_imu by {angle:.3f} deg")
        check(abs(shift_ms) < 2.0, f"time shift {shift_ms:.2f} ms")
        out = cli("validate", "latest")
        check(": passed" in out.splitlines()[0], out)
        print(f"TUM-VI 1024 fx={k['fx']:.2f}; camera-IMU rotation {angle:.3f} deg from T_cam_imu, "
              f"timeshift {shift_ms:.2f} ms")
        area_report(run, "TUM-VI 1024 camera-IMU rotation")
        # Full extrinsic (kind camera_imu): translation vs TUM's Kalibr T_cam_imu.
        t_ref = [float(re.search(r"\[(.*)\]", l).group(1).split(",")[3]) for l in lines]
        cli("task", "create", "--kind", "camera_imu", "--sensor", "cam0", "--sensor", "imu0",
            "--dataset", "latest", "--target", tgt)
        cli("run", "latest")
        run = cli.latest_run()
        check(run["status"] == "succeeded", run["message"])
        t = run["result"]["T_cam_imu"]["translation"]
        dt_mm = 1000 * math.sqrt(sum((t[i] - t_ref[i]) ** 2 for i in range(3)))
        # Guard (reference comparison, recorded 1.4 mm): within 5 mm of TUM's T_cam_imu translation.
        check(dt_mm < 5.0, f"translation differs from TUM T_cam_imu by {dt_mm:.1f} mm")
        out = cli("validate", "latest")
        check(": passed" in out.splitlines()[0], out)
        print(f"TUM-VI 1024 camera-IMU translation: {dt_mm:.1f} mm from T_cam_imu")
        area_report(run, "TUM-VI 1024 camera-IMU")

        def tum_angle(R):
            tr = sum(Rref[k][i] * R[k][i] for i in range(3) for k in range(3))
            return math.degrees(math.acos(max(-1.0, min(1.0, (tr - 1) / 2))))
        refined_camera_imu(cli, tgt, tum_angle, t_ref, "TUM-VI 1024", 5.0)
        # Regression guards, 2026-12-23, measured 0.065 deg and 2.7 mm.
        gyro_attitude_camera_imu(cli, tgt, tum_angle, t_ref, "TUM-VI 1024", 0.2, 5.0)
    finally:
        cli.cleanup()


def kitti_lidar_camera(binary):
    base = os.path.join(ROOT, "kitti_raw", "extracted", "2011_09_26")
    drive = os.path.join(base, "2011_09_26_drive_0119_extract")
    if not os.path.isdir(os.path.join(drive, "velodyne_points")):
        print("KITTI 0119 extract not found; skipping that part")
        return SKIP
    target = 'target={"type": "checkerboard_set", "square_size_m": 0.0995}'
    cli = Cli(binary, "kitti_lc")
    try:
        cli("init", cli.ws)
        cli("sensor", "add", "cam0", "--role", "camera")
        cli("sensor", "add", "velo", "--role", "lidar")
        cli("dataset", "import", drive, "--bind", "image_00=cam0", "--bind", "velodyne_points=velo")
        cli("task", "create", "--sensor", "cam0", "--dataset", "latest", "--set", target, "--set", "estimate_k3=true")
        cli("run", "latest")
        run = cli.latest_run()
        check(run["status"] == "succeeded", run["message"])
        check(run["diagnostics"]["views_detected"] >= 12, "multi-board detection regressed")
        # Corrected expectation (validator 1.1, KI-5, 2026-10-29): the static scene is one distinct image,
        # so its 13 board views are one frame and validation fails on independent_frames. Before 1.1 this
        # single-image calibration passed and was adopted (cx off by up to 100 px on other cameras).
        out = cli("validate", "latest", expect=3)
        check(any(l.split()[:1] == ["failed"] and "independent_frames" in l for l in out.splitlines()), out)
        # The LiDAR-camera part uses KITTI's own K_00/D_00 as external intrinsics instead.
        cli("params", "import", os.path.join(base, "calib_cam_to_cam.txt"), "--format", "kitti_cam_to_cam", "--kind",
            "camera_intrinsics", "--sensor", "cam0", "--select", "00", "--source-type", "reference_dataset",
            "--description", "KITTI raw 2011_09_26 calib_cam_to_cam.txt K_00/D_00")
        par = cli("params", "list").split()[0]
        cli("task", "create", "--kind", "lidar_camera", "--sensor", "cam0", "--sensor", "velo", "--dataset", "latest",
            "--set", target, "--input", f"intrinsics={par}")
        cli("run", "latest")
        run = cli.latest_run()
        check(run["status"] == "succeeded", run["message"])
        d = run["diagnostics"]
        # Mechanics only (regression guards). Agreement with KITTI's toolbox calibration is NOT
        # guarded (KI-2, KI-3; docs/evidence/benchmark.md).
        check(d["boards_with_points"] >= 8, f"boards with LiDAR points {d['boards_with_points']}")
        check(d["normal_diversity"] >= 0.2, f"normal diversity {d['normal_diversity']}")
        out = cli("validate", "latest", expect=None)  # exit 3 when acceptance fails; not guarded
        # Addendum 5: KITTI's own intrinsics are external, with no validated area of use: never Passed.
        a = d["intrinsics_area_of_use"]
        check(a["source"] == "none" and a["unit"] == "boards", a)
        check(": passed" not in out.splitlines()[0], out)
        check(any("intrinsics_area_of_use" in l and l.split()[:1] == ["skipped"] for l in out.splitlines()), out)
        # KI-2 translation sensitivity (algorithm/validator 1.5): one Advisory row, shown as information,
        # with no comparator and no threshold, so it cannot move the outcome. Reported, never judged.
        check(d["translation_gain"] > 0, d.get("translation_gain_not_computed", "no translation_gain"))
        sens = [l for l in out.splitlines() if "translation_sensitivity" in l]
        check(len(sens) == 1, sens)
        fields = sens[0].split()
        check(fields[:2] == ["information", "advisory"], sens[0])
        check("-" in fields[4:6], f"a reported figure must show no threshold: {sens[0]}")
        print(f"KITTI lidar_camera: {d['boards_with_points']} boards, rms {d['residual_rms_m']*1e3:.1f} mm, "
              f"scale {d['distance_scale']:.4f}, validation: {out.splitlines()[0].split(': ')[-1]}; external intrinsics, "
              f"corners out to {a['max_corner_radius_used_px']:.0f} px used (no validated area); "
              f"translation sensitivity {d['translation_gain']:.1f} cm/cm (information only)")
    finally:
        cli.cleanup()


def cli_task(cli, kind):
    for line in cli("task", "list").splitlines():
        if f"{kind}." in line.split()[2]:
            return line.split()[0]
    raise AssertionError(f"no task of kind {kind}")


PARTS = {f.__name__: f for f in (euroc, tum, own, tum_imu, euroc_camera_imu, tum1024_camera_imu, kitti_lidar_camera)}


def main():
    names = sys.argv[2:] or list(PARTS)
    for name in names:
        if name not in PARTS:
            print(f"unknown part {name}; there are: {' '.join(PARTS)}", file=sys.stderr)
            return 2
    if not ROOT or not os.path.isdir(ROOT):
        print("MSCAL_DATASETS not set; skipping dataset end-to-end tests")
        return SKIP
    skipped = [name for name in names if PARTS[name](sys.argv[1]) == SKIP]
    if len(skipped) == len(names):
        return SKIP
    print("e2e_cli_datasets: OK" + (f" (skipped: {' '.join(skipped)})" if skipped else ""))
    return 0


if __name__ == "__main__":
    sys.exit(main())
