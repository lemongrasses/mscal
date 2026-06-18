#!/usr/bin/env python3
"""E2E: M6i3 IMU Allan curve review panel.

Validates:
  - source/docs contain expected Allan curve types and UI strings
  - GUI binary loads Allan artifacts from imu-calibrate (CSV summary)
  - GUI binary loads Allan artifacts from imu-allan-debug (YAML summary)
  - existing IMU raw preview smoke still passes (regression guard)
  - existing native_gui camera smokes still pass (regression guard)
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

    hpp = read_file("gui", "workbench", "imu_allan_curve_preview.hpp")
    for needle in [
        "ImuAllanCurvePreviewState",
        "ImuAllanCurveSample",
        "ImuNoiseSummaryValue",
        "tau_s",
        "noise_summary",
    ]:
        if not check_needle("imu_allan_curve_preview.hpp", hpp, needle):
            ok = False

    cpp = read_file("gui", "workbench", "imu_allan_curve_preview.cpp")
    for needle in [
        "Allan Curve Review",
        "Gyroscope Allan Deviation",
        "Accelerometer Allan Deviation",
        "noise density",
        "random walk",
        "bias instability",
        "allan_curve.csv",
        "allan_noise_summary.csv",
        "allan_noise_summary.yaml",
        "tau_s",
        "gyro x",
        "gyro y",
        "gyro z",
        "accel x",
        "accel y",
        "accel z",
    ]:
        if not check_needle("imu_allan_curve_preview.cpp", cpp, needle):
            ok = False

    main_cpp = read_file("apps", "mscal_gui", "main.cpp")
    for needle in [
        "--imu-allan-artifact-dir",
        "--smoke-exit-after-imu-allan-load",
    ]:
        if not check_needle("main.cpp", main_cpp, needle):
            ok = False

    doc = read_file("docs", "manual_validation", "runs",
                    "m6i3_imu_allan_curve_gui.md")
    for needle in [
        "M6i3",
        "Allan curve",
        "Gyroscope Allan Deviation",
        "Accelerometer Allan Deviation",
        "noise density",
        "random walk",
        "bias instability",
        "allan_noise_summary.csv",
        "allan_noise_summary.yaml",
        "ImuAllanCurvePreviewState",
        "smoke-exit-after-imu-allan-load",
    ]:
        if not check_needle("wave doc", doc, needle):
            ok = False

    return ok


def run_cmd(args, label, expected_stdout=None, timeout=120):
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

    with tempfile.TemporaryDirectory(prefix="mscal_m6i3_") as tmpdir:
        # Generate Allan artifacts via imu-calibrate.
        cal_out = os.path.join(tmpdir, "calibrate")
        cal_ok = run_cmd(
            [cli, "imu-calibrate",
             "--imu", imu_fixture, "--imu-format", "auto",
             "--sensor-id", "imu0",
             "--out", cal_out, "--run-id", "m6i3_e2e", "--profile", "default"],
            "imu-calibrate",
        )
        if not cal_ok:
            print("[fail] imu-calibrate failed — cannot test GUI smoke",
                  file=sys.stderr)
            ok = False
        else:
            # GUI smoke: CSV noise summary (imu-calibrate output).
            if not run_cmd(
                [gui, "--imu-allan-artifact-dir", cal_out,
                 "--smoke-exit-after-imu-allan-load"],
                "imu-allan-load smoke (csv summary)",
                "smoke-exit-after-imu-allan-load: ok",
            ):
                ok = False
            else:
                r = subprocess.run(
                    [gui, "--imu-allan-artifact-dir", cal_out,
                     "--smoke-exit-after-imu-allan-load"],
                    capture_output=True, text=True, timeout=60)
                if "rows=82" not in r.stdout:
                    print(f"[fail] imu-allan smoke: expected rows=82 in output",
                          file=sys.stderr)
                    print("stdout:", r.stdout[:400], file=sys.stderr)
                    ok = False
                if "noise_summary=18" not in r.stdout:
                    print(f"[fail] imu-allan smoke: expected noise_summary=18",
                          file=sys.stderr)
                    print("stdout:", r.stdout[:400], file=sys.stderr)
                    ok = False

        # Generate Allan artifacts via imu-allan-debug.
        debug_out = os.path.join(tmpdir, "debug")
        debug_ok = run_cmd(
            [cli, "imu-allan-debug",
             "--imu", imu_fixture, "--imu-format", "auto",
             "--sensor-id", "imu0", "--out", debug_out],
            "imu-allan-debug",
        )
        if not debug_ok:
            print("[fail] imu-allan-debug failed", file=sys.stderr)
            ok = False
        else:
            # GUI smoke: YAML noise summary (imu-allan-debug output).
            if not run_cmd(
                [gui, "--imu-allan-artifact-dir", debug_out,
                 "--smoke-exit-after-imu-allan-load"],
                "imu-allan-load smoke (yaml summary)",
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
        print("[pass] e2e_native_gui_imu_allan_curve_preview")
        return 0
    return 1


if __name__ == "__main__":
    sys.exit(main())
