#!/usr/bin/env python3
"""E2E: M6j5 mockup-driven GUI layout redesign.

Validates:
  - workbench shell uses left sidebar navigation (no BeginTabBar and no
    ImGuiTabItemFlags_SetSelected for main workflow navigation)
  - fixed root window remains, no docking, no floating workflow windows
  - Camera page has Workflow Controls / Image Preview / Dataset Status zones
  - IMU page has Workflow Controls and Raw Six-Axis Preview / Allan Curve
    Review zones
  - Reports / Export page has Workflow Overview and Export Summary Package
  - imgui.ini remains ignored (IniFilename = nullptr)
  - wave doc records the redesign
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
    if not check_absent("main.cpp", main_cpp, "ImGuiConfigFlags_DockingEnable"):
        ok = False
    if not check_absent("main.cpp", main_cpp, "ImGuiConfigFlags_ViewportsEnable"):
        ok = False
    if not check_needle("main.cpp", main_cpp, "IniFilename = nullptr"):
        ok = False

    shell_cpp = read_file("gui", "workbench", "workbench_shell.cpp")
    for needle in [
        "##sidebar_nav",
        "ImGui::Selectable",
        "##mscal_root",
        "pending_mode.reset()",
        "Home / Session",
        "Camera Calibration",
        "IMU Calibration",
        "Artifact Review",
        "Reports / Export",
        "ImGuiWindowFlags_NoMove",
        "ImGuiWindowFlags_NoDocking",
        "fixed root window",
    ]:
        if not check_needle("workbench_shell.cpp", shell_cpp, needle):
            ok = False
    # Main workflow navigation must not use a tab bar or tab selection flags.
    for needle in [
        "BeginTabBar",
        "BeginTabItem",
        "ImGuiTabItemFlags_SetSelected",
        "DockSpaceOverViewport",
        "DockingEnable",
    ]:
        if not check_absent("workbench_shell.cpp", shell_cpp, needle):
            ok = False

    camera_cpp = read_file("gui", "workbench", "camera_data_source_panel.cpp")
    for needle in ["Workflow Controls", "Image Preview", "Dataset Status"]:
        if not check_needle("camera_data_source_panel.cpp", camera_cpp, needle):
            ok = False

    imu_cpp = read_file("gui", "workbench", "imu_raw_preview.cpp")
    for needle in ["Workflow Controls", "Raw Six-Axis Preview"]:
        if not check_needle("imu_raw_preview.cpp", imu_cpp, needle):
            ok = False

    allan_cpp = read_file("gui", "workbench", "imu_allan_curve_preview.cpp")
    if not check_needle("imu_allan_curve_preview.cpp", allan_cpp,
                        "Allan Curve Review"):
        ok = False

    unified_cpp = read_file("gui", "workbench", "unified_workflow_summary.cpp")
    for needle in ["Workflow Overview", "Export Summary Package"]:
        if not check_needle("unified_workflow_summary.cpp", unified_cpp, needle):
            ok = False

    ui_util_cpp = read_file("gui", "workbench", "ui_util.cpp")
    for needle in ["draw_page_title", "draw_section_card_begin",
                   "draw_primary_button", "draw_stepper"]:
        if not check_needle("ui_util.cpp", ui_util_cpp, needle):
            ok = False

    wave_doc = read_file("docs", "manual_validation", "runs",
                         "m6j5_mockup_gui_layout_redesign.md")
    for needle in [
        "M6j5",
        "mockup-driven GUI layout",
        "left sidebar navigation",
        "Home / Session",
        "Camera Calibration",
        "IMU Calibration",
        "Artifact Review",
        "Reports / Export",
        "Workflow Controls",
        "Image Preview",
        "Dataset Status",
        "Raw Six-Axis Preview",
        "Allan Curve Review",
        "Workflow Overview",
        "Export Summary Package",
        "fixed root window",
        "no docking",
        "no floating workflow windows",
        "no BeginTabBar for main workflow navigation",
        "no ImGuiTabItemFlags_SetSelected for main workflow navigation",
        "imgui.ini remains ignored",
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

    # --open-artifacts must still route to ArtifactReview (pending_mode path).
    if os.path.isdir(art_dir):
        if not run_cmd(
            [gui, "--open-artifacts", art_dir, "--smoke-exit-after-load"],
            "artifact-load (pending_mode route)",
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
        with tempfile.TemporaryDirectory(prefix="mscal_m6j5_") as tmpdir:
            imu_out = os.path.join(tmpdir, "imu")
            unified_out = os.path.join(tmpdir, "unified")
            cli_ok = run_cmd(
                [cli, "imu-calibrate",
                 "--imu", imu_fixture, "--imu-format", "auto",
                 "--sensor-id", "imu0", "--out", imu_out,
                 "--run-id", "m6j5_smoke", "--profile", "default"],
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
        print("[pass] e2e_native_gui_mockup_layout_redesign")
        return 0
    return 1


if __name__ == "__main__":
    sys.exit(main())
