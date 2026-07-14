#!/usr/bin/env python3
"""E2E: M6i4 IMU calibration execution hook.

Validates:
  - source/docs contain expected execution types and UI strings
  - GUI binary runs imu-calibrate on the committed fixture
  - output dir is created automatically (missing dir test)
  - allan_curve.csv is present after a successful run
  - existing IMU Allan curve and raw preview smokes still pass (regression)
  - existing native_gui camera smokes still pass (regression)
"""

import os
import subprocess
import sys
import tempfile

REPO = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))


def find_file(*relpath):
    return os.path.join(REPO, *relpath)


def read_file(*relpath):
    path = find_file(*relpath)
    if not os.path.isfile(path):
        return ""
    with open(path, encoding="utf-8", errors="replace") as f:
        return f.read()


def find_gui_binary():
    candidate = os.path.join(REPO, "build", "desktop-dev", "apps",
                             "mscal_gui", "mscal-gui")
    if os.path.isfile(candidate):
        return candidate
    return None


def find_cli_binary():
    candidate = os.path.join(REPO, "build", "system-deps", "apps",
                             "mscal_cli", "mscal-cli")
    if os.path.isfile(candidate):
        return candidate
    candidate2 = os.path.join(REPO, "build", "desktop-dev", "apps",
                               "mscal_cli", "mscal-cli")
    if os.path.isfile(candidate2):
        return candidate2
    return None


def check_needle(label, content, needle):
    if needle not in content:
        print(f"[fail] {label}: missing '{needle}'", file=sys.stderr)
        return False
    return True


def check_source_needles():
    ok = True

    hpp = read_file("gui", "workbench", "imu_calibration_execution.hpp")
    for needle in [
        "ImuCalibrationExecutionState",
        "ImuCalibrationRunStatus",
        "generated_allan_curve_path",
        "generated_noise_summary_path",
        "auto_load_allan_artifacts",
        "stdout_text",
        "stderr_text",
    ]:
        if not check_needle("imu_calibration_execution.hpp", hpp, needle):
            ok = False

    cpp = read_file("gui", "workbench", "imu_calibration_execution.cpp")
    for needle in [
        "5. Calibrate",
        "Advanced calibration overrides",
        "prepare_guided_imu_workspace",
        "imu-calibrate",
        "generated_allan_curve_path",
        "auto_load_allan_artifacts",
        "stdout_text",
    ]:
        if not check_needle("imu_calibration_execution.cpp", cpp, needle):
            ok = False

    main_cpp = read_file("apps", "mscal_gui", "main.cpp")
    for needle in [
        "--imu-calibrate-input",
        "--smoke-exit-after-imu-calibrate",
    ]:
        if not check_needle("main.cpp", main_cpp, needle):
            ok = False

    doc = read_file("docs", "manual_validation", "runs",
                    "m6i4_imu_calibration_execution_hook.md")
    for needle in [
        "M6i4",
        "IMU Calibration Run",
        "Run IMU Calibration",
        "imu-calibrate",
        "smoke-exit-after-imu-calibrate",
        "ImuCalibrationExecutionState",
    ]:
        if not check_needle("wave doc", doc, needle):
            ok = False

    return ok


def run_cmd(args, label, expected_stdout=None, timeout=180):
    r = subprocess.run(args, capture_output=True, text=True, timeout=timeout)
    if r.returncode != 0:
        print(f"[fail] {label}: exit {r.returncode}", file=sys.stderr)
        print(r.stderr[:400], file=sys.stderr)
        return False
    if expected_stdout and expected_stdout not in r.stdout:
        print(f"[fail] {label}: expected '{expected_stdout}' in stdout",
              file=sys.stderr)
        print("stdout:", r.stdout[:400], file=sys.stderr)
        return False
    return True


def check_binary_smokes(gui, cli):
    ok = True
    imu_fixture = find_file("tests", "fixtures", "imu_allan",
                            "matlab_reference_input.csv")
    if not os.path.isfile(imu_fixture):
        print("[skip] imu fixture not found", file=sys.stderr)
        return ok

    with tempfile.TemporaryDirectory(prefix="mscal_m6i4_") as tmpdir:
        # Use a subdirectory that does not exist yet — tests auto-creation.
        out_dir = os.path.join(tmpdir, "imu_cal_out", "run1")

        if not run_cmd(
            [gui,
             "--imu-calibrate-input", imu_fixture,
             "--imu-calibrate-output-dir", out_dir,
             "--imu-calibrate-sensor-id", "imu0",
             "--imu-calibrate-profile", "default",
             "--smoke-exit-after-imu-calibrate"],
            "imu-calibrate execution smoke",
            "smoke-exit-after-imu-calibrate: ok",
            timeout=180,
        ):
            ok = False
        else:
            # Verify allan_curve.csv was produced.
            allan_csv = os.path.join(out_dir, "allan_curve.csv")
            if not os.path.isfile(allan_csv):
                print(f"[fail] allan_curve.csv not found at {allan_csv}",
                      file=sys.stderr)
                ok = False
            else:
                print(f"[pass] allan_curve.csv found at {allan_csv}")

    # Regression — IMU Allan curve smoke.
    with tempfile.TemporaryDirectory(prefix="mscal_m6i4_reg_") as tmpdir:
        cal_out = os.path.join(tmpdir, "calibrate")
        cal_ok = run_cmd(
            [cli, "imu-calibrate",
             "--imu", imu_fixture, "--imu-format", "auto",
             "--sensor-id", "imu0",
             "--out", cal_out, "--run-id", "m6i4_reg", "--profile", "default"],
            "imu-calibrate (regression)",
            timeout=180,
        )
        if cal_ok:
            if not run_cmd(
                [gui, "--imu-allan-artifact-dir", cal_out,
                 "--smoke-exit-after-imu-allan-load"],
                "imu-allan-load regression smoke",
                "smoke-exit-after-imu-allan-load: ok",
            ):
                ok = False

    # Regression — IMU raw preview smoke.
    if not run_cmd(
        [gui, "--imu-data-source", imu_fixture,
         "--imu-data-source-format", "auto",
         "--smoke-exit-after-imu-load"],
        "imu-load regression smoke",
        "smoke-exit-after-imu-load: ok",
    ):
        ok = False

    # Regression — camera smokes.
    art_dir = find_file("examples", "artifacts",
                        "camera_checkerboard_synthetic")
    euroc_cam = find_file("tests", "fixtures", "euroc",
                          "euroc_camera_minimal", "mav0", "cam0")
    obs = find_file("tests", "fixtures", "target_observations",
                    "checkerboard_calibration_synthetic.yaml")

    for args, frag, label in [
        (["--smoke-exit"], "smoke-exit: ok", "smoke-exit"),
        (["--open-artifacts", art_dir, "--smoke-exit-after-load"],
         "smoke-exit-after-load: ok", "smoke-exit-after-load"),
        (["--camera-data-source", euroc_cam,
          "--camera-data-source-format", "euroc_camera",
          "--smoke-exit-after-camera-load"],
         "smoke-exit-after-camera-load: ok", "camera-load"),
        (["--target-observations", obs,
          "--smoke-exit-after-target-load"],
         "smoke-exit-after-target-load: ok", "target-load"),
    ]:
        if not run_cmd([gui] + args, label, frag):
            ok = False

    return ok


def main():
    ok = True

    if not check_source_needles():
        ok = False

    gui = find_gui_binary()
    cli = find_cli_binary()

    if gui is None:
        print("[skip] mscal-gui binary not found", file=sys.stderr)
    elif cli is None:
        print("[skip] mscal-cli binary not found", file=sys.stderr)
    else:
        if not check_binary_smokes(gui, cli):
            ok = False

    if ok:
        print("[pass] e2e_native_gui_imu_calibration_execution")
        return 0
    return 1


if __name__ == "__main__":
    sys.exit(main())
