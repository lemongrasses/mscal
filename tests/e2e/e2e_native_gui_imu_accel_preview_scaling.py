#!/usr/bin/env python3
"""E2E: M6j10 IMU accelerometer raw-preview scale mode.

Validates:
  - source contains the Shared / Per-axis scale toggle and per-axis sub-plots
  - the mode is explicitly visualization-only and never removes gravity
  - default shared-scale rendering keeps the M6i2 plot titles / series names
  - GUI binary still passes the headless IMU load smoke (regression guard)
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


def check_absent(label, content, needle):
    if needle in content:
        print(f"[fail] {label}: unexpected '{needle}'", file=sys.stderr)
        return False
    return True


def check_source_needles():
    ok = True

    # imu_raw_preview.hpp — session-persistent mode with safe default.
    hpp = read_file("gui", "workbench", "imu_raw_preview.hpp")
    for needle in [
        "accel_scale_per_axis = false",
        "gravity is not removed",
    ]:
        if not check_needle("imu_raw_preview.hpp", hpp, needle):
            ok = False

    # imu_raw_preview.cpp — toggle, per-axis sub-plots, disclaimer, and the
    # preserved M6i2 shared-scale plot.
    cpp = read_file("gui", "workbench", "imu_raw_preview.cpp")
    for needle in [
        "Accel scale:",
        "Shared##accel_scale",
        "Per-axis##accel_scale",
        "BeginSubplots",
        "ImPlotSubplotFlags_LinkAllX",
        "Visualization only",
        "gravity is not removed",
        "Accelerometer (x/y/z)",
        "accel x",
        "accel y",
        "accel z",
    ]:
        if not check_needle("imu_raw_preview.cpp", cpp, needle):
            ok = False

    # The preview must never modify the plotted values: no gravity constant
    # and no gravity-removal switch anywhere in the raw-preview path.
    for needle in ["9.80665", "9.81f", "remove_gravity", "gravity_removed"]:
        if not check_absent("imu_raw_preview.cpp", cpp, needle):
            ok = False
        if not check_absent("imu_raw_preview.hpp", hpp, needle):
            ok = False

    # wave doc
    doc = read_file("docs", "manual_validation", "runs",
                    "m6j10_imu_raw_preview_scaling.md")
    for needle in [
        "M6j10",
        "per-axis",
        "shared",
        "visualization",
        "gravity",
        "accel_scale_per_axis",
    ]:
        if not check_needle("wave doc", doc, needle):
            ok = False

    return ok


def check_binary_smokes(gui):
    ok = True

    imu_fixture = find_file("tests", "fixtures", "imu_allan",
                            "matlab_reference_input.csv")

    if os.path.isfile(imu_fixture):
        r = subprocess.run(
            [gui, "--imu-data-source", imu_fixture,
             "--imu-data-source-format", "auto",
             "--smoke-exit-after-imu-load"],
            capture_output=True, text=True, timeout=60)
        if r.returncode != 0:
            print(f"[fail] imu-load smoke: exit {r.returncode}",
                  file=sys.stderr)
            print(r.stderr[:400], file=sys.stderr)
            ok = False
        elif "smoke-exit-after-imu-load: ok" not in r.stdout:
            print("[fail] imu-load smoke: expected ok marker", file=sys.stderr)
            print("stdout:", r.stdout[:400], file=sys.stderr)
            ok = False
    else:
        print("[skip] imu-load smoke: fixture not found", file=sys.stderr)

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
        print("[pass] e2e_native_gui_imu_accel_preview_scaling")
        return 0
    return 1


if __name__ == "__main__":
    sys.exit(main())
