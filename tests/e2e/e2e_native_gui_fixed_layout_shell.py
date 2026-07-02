#!/usr/bin/env python3
"""E2E: M6j3 fixed-layout GUI shell (navigation widget updated in M6j5).

Validates:
  - source contains fixed-layout shell constructs (no docking)
  - DockingEnable is not set in main.cpp
  - ViewportsEnable is not set
  - IniFilename = nullptr is present (disable layout persistence)
  - left sidebar navigation is used (M6j5; replaced the M6j3 tab bar)
  - all five mode entries are present
  - existing smoke tests still pass (regression)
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
    for rel in [
        ("build", "system-deps", "apps", "mscal_cli", "mscal-cli"),
        ("build", "desktop-dev", "apps", "mscal_cli", "mscal-cli"),
    ]:
        p = os.path.join(REPO, *rel)
        if os.path.isfile(p):
            return p
    return None


def check_needle(label, content, needle):
    if needle not in content:
        print(f"[fail] {label}: missing '{needle}'", file=sys.stderr)
        return False
    return True


def check_absent(label, content, needle):
    if needle in content:
        print(f"[fail] {label}: should not contain '{needle}'", file=sys.stderr)
        return False
    return True


def check_source_needles():
    ok = True

    main_cpp = read_file("apps", "mscal_gui", "main.cpp")
    # DockingEnable must NOT be enabled.
    if not check_absent("main.cpp", main_cpp, "ImGuiConfigFlags_DockingEnable"):
        ok = False
    # ViewportsEnable must NOT be enabled.
    if not check_absent("main.cpp", main_cpp, "ImGuiConfigFlags_ViewportsEnable"):
        ok = False
    # ini persistence must be disabled.
    if not check_needle("main.cpp", main_cpp, "IniFilename = nullptr"):
        ok = False

    shell_cpp = read_file("gui", "workbench", "workbench_shell.cpp")
    for needle in [
        "##sidebar_nav",
        "Home / Session",
        "Camera Calibration",
        "IMU Calibration",
        "Artifact Review",
        "Reports / Export",
        "##mscal_root",
        "ImGuiWindowFlags_NoMove",
        "ImGuiWindowFlags_NoDocking",
        "draw_home_content",
        "draw_artifact_review_content",
    ]:
        if not check_needle("workbench_shell.cpp", shell_cpp, needle):
            ok = False
    # DockSpaceOverViewport must be gone.
    if not check_absent("workbench_shell.cpp", shell_cpp, "DockSpaceOverViewport"):
        ok = False
    # The old floating Workflow Mode window must be gone.
    if not check_absent("workbench_shell.cpp", shell_cpp, "draw_nav_sidebar"):
        ok = False

    wave_doc = read_file("docs", "manual_validation", "runs",
                         "m6j3_fixed_layout_gui_shell.md")
    for needle in [
        "M6j3",
        "fixed-layout",
        "no docking",
        "BeginTabBar",
        "imgui.ini",
        "Home / Session",
        "Camera Calibration",
        "IMU Calibration",
        "Artifact Review",
        "Reports / Export",
    ]:
        if not check_needle("wave doc", wave_doc, needle):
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
    art_dir = find_file("examples", "artifacts",
                        "camera_checkerboard_synthetic")
    camera_artifacts = os.path.join(art_dir, "artifacts.yaml")

    # Basic startup smoke.
    if not run_cmd([gui, "--smoke-exit"], "smoke-exit", "smoke-exit: ok"):
        ok = False

    # Artifact load smoke (regression).
    if os.path.isdir(art_dir):
        if not run_cmd(
            [gui, "--open-artifacts", art_dir, "--smoke-exit-after-load"],
            "artifact-load regression",
            "smoke-exit-after-load: ok",
        ):
            ok = False

    # IMU load smoke (regression).
    if os.path.isfile(imu_fixture):
        if not run_cmd(
            [gui, "--imu-data-source", imu_fixture,
             "--imu-data-source-format", "auto",
             "--smoke-exit-after-imu-load"],
            "imu-load regression",
            "smoke-exit-after-imu-load: ok",
        ):
            ok = False

    # Unified export smoke (regression).
    if cli and os.path.isfile(imu_fixture) and os.path.isfile(camera_artifacts):
        with tempfile.TemporaryDirectory(prefix="mscal_m6j3_") as tmpdir:
            imu_out = os.path.join(tmpdir, "imu")
            unified_out = os.path.join(tmpdir, "unified")
            cli_ok = run_cmd(
                [cli, "imu-calibrate",
                 "--imu", imu_fixture, "--imu-format", "auto",
                 "--sensor-id", "imu0", "--out", imu_out,
                 "--run-id", "m6j3_smoke", "--profile", "default"],
                "imu-calibrate for unified smoke",
                timeout=180,
            )
            if cli_ok:
                if not run_cmd(
                    [gui,
                     "--unified-camera-artifacts", camera_artifacts,
                     "--unified-imu-artifacts", imu_out,
                     "--unified-export-dir", unified_out,
                     "--smoke-exit-after-unified-export"],
                    "unified export regression",
                    "smoke-exit-after-unified-export: ok",
                    timeout=60,
                ):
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
    else:
        if not check_binary_smokes(gui, cli):
            ok = False

    if ok:
        print("[pass] e2e_native_gui_fixed_layout_shell")
        return 0
    return 1


if __name__ == "__main__":
    sys.exit(main())
