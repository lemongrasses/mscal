#!/usr/bin/env python3
"""E2E: M6i2 IMU raw six-axis preview panel.

Validates:
  - source/docs contain expected IMU raw preview symbols and UI strings
  - GUI binary loads the committed IMU CSV fixture via headless smoke
  - existing native_gui camera smokes are unaffected (regression guard)
"""

import os
import subprocess
import sys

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


def check_needle(label, content, needle):
    if needle not in content:
        print(f"[fail] {label}: missing '{needle}'", file=sys.stderr)
        return False
    return True


def check_source_needles():
    ok = True

    # imu_raw_preview.hpp — types
    hpp = read_file("gui", "workbench", "imu_raw_preview.hpp")
    for needle in [
        "ImuRawPreviewState",
        "ImuDataSourceConfig",
        "ImuSamplePreview",
        "sample_rate_hz",
        "median_dt_s",
        "gap_count",
        "duplicate_timestamp_count",
        "nonfinite_sample_count",
    ]:
        if not check_needle("imu_raw_preview.hpp", hpp, needle):
            ok = False

    # imu_raw_preview.cpp — UI strings and plot labels
    cpp = read_file("gui", "workbench", "imu_raw_preview.cpp")
    for needle in [
        "1. Source",
        "2. Data Mapping",
        "3. Units / Sample Rate",
        "Load / Preview",
        "Raw Six-Axis Preview",
        "gyro x",
        "gyro y",
        "gyro z",
        "accel x",
        "accel y",
        "accel z",
        "Sample rate",
        "gap_count",
        "duplicate_timestamp_count",
        "nonfinite_sample_count",
    ]:
        if not check_needle("imu_raw_preview.cpp", cpp, needle):
            ok = False

    # main.cpp — smoke arg wiring
    main_cpp = read_file("apps", "mscal_gui", "main.cpp")
    for needle in [
        "--imu-data-source",
        "--smoke-exit-after-imu-load",
    ]:
        if not check_needle("main.cpp", main_cpp, needle):
            ok = False

    # wave doc
    doc = read_file("docs", "manual_validation", "runs",
                    "m6i2_imu_raw_six_axis_preview.md")
    for needle in [
        "M6i2",
        "IMU raw",
        "six-axis",
        "gyro x",
        "accel x",
        "sample_rate_hz",
        "median_dt_s",
        "gap_count",
        "ImuRawPreviewState",
        "smoke-exit-after-imu-load",
    ]:
        if not check_needle("wave doc", doc, needle):
            ok = False

    return ok


def run_gui_smoke(gui, args, expected_stdout_fragment, label):
    r = subprocess.run([gui] + args, capture_output=True, text=True, timeout=60)
    if r.returncode != 0:
        print(f"[fail] {label}: exit {r.returncode}", file=sys.stderr)
        print(r.stderr[:400], file=sys.stderr)
        return False
    if expected_stdout_fragment and expected_stdout_fragment not in r.stdout:
        print(f"[fail] {label}: expected '{expected_stdout_fragment}' in stdout",
              file=sys.stderr)
        print("stdout:", r.stdout[:400], file=sys.stderr)
        return False
    return True


def check_binary_smokes(gui):
    ok = True

    imu_fixture = find_file("tests", "fixtures", "imu_allan",
                            "matlab_reference_input.csv")

    # IMU load smoke — core M6i2 test.
    if os.path.isfile(imu_fixture):
        if not run_gui_smoke(
            gui,
            ["--imu-data-source", imu_fixture,
             "--imu-data-source-format", "auto",
             "--smoke-exit-after-imu-load"],
            "smoke-exit-after-imu-load: ok",
            "imu-load smoke (matlab_reference_input.csv)",
        ):
            ok = False
        else:
            # Verify rows reported
            r = subprocess.run(
                [gui, "--imu-data-source", imu_fixture,
                 "--imu-data-source-format", "auto",
                 "--smoke-exit-after-imu-load"],
                capture_output=True, text=True, timeout=60)
            if "rows=8192" not in r.stdout:
                print(f"[fail] imu-load smoke: expected rows=8192 in output",
                      file=sys.stderr)
                print("stdout:", r.stdout[:400], file=sys.stderr)
                ok = False
    else:
        print("[skip] imu-load smoke: fixture not found", file=sys.stderr)

    # Regression — existing camera smokes still pass.
    obs = find_file("tests", "fixtures", "target_observations",
                    "checkerboard_calibration_synthetic.yaml")
    euroc_cam = find_file("tests", "fixtures", "euroc",
                          "euroc_camera_minimal", "mav0", "cam0")
    art_dir = find_file("examples", "artifacts", "camera_checkerboard_synthetic")

    regression = [
        (["--smoke-exit"], "smoke-exit: ok", "smoke-exit"),
        (["--open-artifacts", art_dir, "--smoke-exit-after-load"],
         "smoke-exit-after-load: ok", "smoke-exit-after-load"),
        (["--camera-data-source", euroc_cam,
          "--camera-data-source-format", "euroc_camera",
          "--smoke-exit-after-camera-load"],
         "smoke-exit-after-camera-load: ok", "smoke-exit-after-camera-load"),
        (["--target-observations", obs, "--smoke-exit-after-target-load"],
         "smoke-exit-after-target-load: ok", "smoke-exit-after-target-load"),
    ]
    for args, fragment, label in regression:
        if not run_gui_smoke(gui, args, fragment, label):
            ok = False

    return ok


def main():
    ok = True

    if not check_source_needles():
        ok = False

    gui = find_gui_binary()
    if gui is None:
        print("[skip] mscal-gui binary not found", file=sys.stderr)
    else:
        if not check_binary_smokes(gui):
            ok = False

    if ok:
        print("[pass] e2e_native_gui_imu_raw_preview")
        return 0
    return 1


if __name__ == "__main__":
    sys.exit(main())
