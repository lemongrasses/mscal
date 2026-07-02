#!/usr/bin/env python3
"""E2E: M6j4 fixed-layout navigation switching stability
(navigation widget updated to a sidebar in M6j5).

Validates:
  - pending_mode is used to consume external mode changes exactly once
  - active_mode is the single navigation source of truth
  - workbench_set_mode() sets pending_mode, not active_mode directly
  - no tab bar / SetSelected flicker mechanism remains (M6j5 sidebar)
  - no docking re-enabled
  - all five navigation entry names present
  - existing smoke tests pass (regression)
"""

import ast
import os
import re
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
    shell_cpp = read_file("gui", "workbench", "workbench_shell.cpp")

    # pending_mode must exist (the stable external-switch mechanism).
    if not check_needle("workbench_shell.cpp", shell_cpp, "pending_mode"):
        ok = False

    # active_mode must still exist.
    if not check_needle("workbench_shell.cpp", shell_cpp, "active_mode"):
        ok = False

    # workbench_set_mode must exist.
    if not check_needle("workbench_shell.cpp", shell_cpp, "workbench_set_mode"):
        ok = False

    # Tab names still present.
    for tab in [
        "Home / Session",
        "Camera Calibration",
        "IMU Calibration",
        "Artifact Review",
        "Reports / Export",
    ]:
        if not check_needle("workbench_shell.cpp", shell_cpp, tab):
            ok = False

    # Docking must not be re-enabled.
    if not check_absent("workbench_shell.cpp", shell_cpp, "DockingEnable"):
        ok = False
    if not check_absent("workbench_shell.cpp", shell_cpp, "DockSpaceOverViewport"):
        ok = False

    # M6j5: main navigation is a sidebar; the tab bar and its SetSelected
    # forcing mechanism must be gone entirely.
    if not check_absent("workbench_shell.cpp", shell_cpp, "BeginTabBar"):
        ok = False
    if not check_absent("workbench_shell.cpp", shell_cpp,
                        "ImGuiTabItemFlags_SetSelected"):
        ok = False

    # pending_mode.reset() must appear (consumed once).
    if not check_needle("workbench_shell.cpp", shell_cpp, "pending_mode.reset()"):
        ok = False

    # workbench_set_mode should set pending_mode, not active_mode.
    # Find the workbench_set_mode function body and verify it uses pending_mode.
    # Heuristic: "pending_mode = mode" must appear near "workbench_set_mode".
    fn_start = shell_cpp.find("void workbench_set_mode(")
    if fn_start == -1:
        print("[fail] workbench_shell.cpp: workbench_set_mode() not found",
              file=sys.stderr)
        ok = False
    else:
        fn_body = shell_cpp[fn_start: fn_start + 200]
        if "pending_mode" not in fn_body:
            print("[fail] workbench_shell.cpp: workbench_set_mode() does not "
                  "use pending_mode", file=sys.stderr)
            ok = False
        if "active_mode = mode" in fn_body:
            print("[fail] workbench_shell.cpp: workbench_set_mode() sets "
                  "active_mode directly (should use pending_mode)", file=sys.stderr)
            ok = False

    # Wave doc.
    wave_doc = read_file("docs", "manual_validation", "runs",
                         "m6j4_fix_tab_switch_flicker.md")
    for needle in [
        "M6j4",
        "pending_mode",
        "SetSelected",
        "Home / Session",
        "Camera Calibration",
        "IMU Calibration",
        "Artifact Review",
        "Reports / Export",
        "no docking",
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
        with tempfile.TemporaryDirectory(prefix="mscal_m6j4_") as tmpdir:
            imu_out = os.path.join(tmpdir, "imu")
            unified_out = os.path.join(tmpdir, "unified")
            cli_ok = run_cmd(
                [cli, "imu-calibrate",
                 "--imu", imu_fixture, "--imu-format", "auto",
                 "--sensor-id", "imu0", "--out", imu_out,
                 "--run-id", "m6j4_smoke", "--profile", "default"],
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
        print("[pass] e2e_native_gui_fixed_layout_tab_switch")
        return 0
    return 1


if __name__ == "__main__":
    sys.exit(main())
