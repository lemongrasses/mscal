#!/usr/bin/env python3
"""E2E: M6h5 native GUI camera calibration run integration.

Validates:
  - source files contain CameraCalibrationRunState and related types/fields
  - wave doc and design docs contain expected M6h5 content
  - binary smoke: --smoke-exit-after-calibration-run produces expected output
    using committed synthetic fixtures (no real EuRoC data)
  - all prior GUI smokes remain intact (regression guard)
"""

import os
import shutil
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
    """Locate the mscal-gui binary (desktop-dev build)."""
    candidate = os.path.join(REPO, "build", "desktop-dev", "apps",
                             "mscal_gui", "mscal-gui")
    if os.path.isfile(candidate):
        return candidate
    return None


def grep_file(content, needle):
    return needle in content


def check_needle(label, content, needle):
    if not grep_file(content, needle):
        print(f"[fail] {label}: missing '{needle}'", file=sys.stderr)
        return False
    return True


def check_source_needles():
    """Confirm calibration run types and fields appear in source files."""
    hpp = read_file("gui", "workbench", "camera_calibration_run.hpp")
    cpp = read_file("gui", "workbench", "camera_calibration_run.cpp")
    src = hpp + cpp
    ok = True

    header_needles = [
        "CameraCalibrationRunState",
        "CameraCalibrationRunStatus",
        "max_views",
        "selected_observations_path",
        "generated_artifacts_path",
        "auto_load_artifacts",
        "selection_stdout_text",
        "calibration_stdout_text",
        "selection_command_line",
        "calibration_command_line",
        "selection_exit_code",
        "calibration_exit_code",
        "draw_camera_calibration_run_section",
        "get_calibration_run_state",
        "CalibrationRunSmokeResult",
        "smoke_run_calibration",
    ]
    for n in header_needles:
        if not check_needle("header/source", src, n):
            ok = False

    # Command strings
    cmd_needles = [
        "select-target-observations",
        "camera-calibrate",
        "--max-views",
        "--strategy",
        "--camera-config",
        "Calibrate",
        "prepare_camera_workflow_configuration",
        "auto_load_artifacts",
    ]
    for n in cmd_needles:
        if not check_needle("source", src, n):
            ok = False

    # Shared CLI utils reused
    utils_hpp = read_file("gui", "workbench", "camera_cli_utils.hpp")
    utils_needles = [
        "find_mscal_cli_binary",
        "shell_quote",
        "run_command_capture",
    ]
    for n in utils_needles:
        if not check_needle("camera_cli_utils.hpp", utils_hpp, n):
            ok = False

    # get_loaded_observations_path must exist
    obs_hpp = read_file("gui", "workbench", "camera_target_observation_panel.hpp")
    if not check_needle("camera_target_observation_panel.hpp", obs_hpp,
                        "get_loaded_observations_path"):
        ok = False

    # workbench integration (ArtifactReview auto-switch)
    if not check_needle("source", src, "ArtifactReview"):
        ok = False
    if not check_needle("source", src, "workbench_load_artifact_directory"):
        ok = False
    if not check_needle("source", src, "workbench_set_mode"):
        ok = False

    return ok


def check_doc_needles():
    """Confirm wave doc contains required M6h5 content."""
    doc = read_file("docs", "manual_validation", "runs",
                    "m6h5_gui_camera_calibration_run.md")
    ok = True
    doc_needles = [
        "M6h5",
        "CameraCalibrationRunState",
        "CameraCalibrationRunStatus",
        "select-target-observations",
        "camera-calibrate",
        "Run Selection + Calibration",
        "auto_load_artifacts",
        "auto-load",
        "blocking",
        "exit 3",
        "artifacts.yaml",
        "selected_observations_path",
        "generated_artifacts_path",
    ]
    for n in doc_needles:
        if not check_needle("wave doc", doc, n):
            ok = False

    # Design doc updated
    design = read_file("docs", "native_gui_calibration_workflow_design.md")
    if not check_needle("design doc", design, "M6h5"):
        ok = False

    return ok


def run_gui_smoke(gui, args, expected_stdout_fragment, label):
    """Run mscal-gui with args; confirm exit 0 and expected stdout."""
    r = subprocess.run([gui] + args, capture_output=True, text=True, timeout=120)
    if r.returncode != 0:
        print(f"[fail] {label}: exit {r.returncode}", file=sys.stderr)
        print(r.stderr[:800], file=sys.stderr)
        return False
    if expected_stdout_fragment and expected_stdout_fragment not in r.stdout:
        print(f"[fail] {label}: expected '{expected_stdout_fragment}' in stdout",
              file=sys.stderr)
        print("stdout:", r.stdout[:400], file=sys.stderr)
        return False
    return True


def check_binary_smokes(gui):
    """Run the calibration smoke and all regression smokes."""
    ok = True

    # Calibration run smoke (M6h5).
    obs = find_file("tests", "fixtures", "target_observations",
                    "checkerboard_calibration_synthetic.yaml")
    cam_cfg = find_file("tests", "fixtures", "camera_configs", "sensor_640x480.yaml")
    if not os.path.isfile(obs) or not os.path.isfile(cam_cfg):
        print("[skip] calibration smoke: missing fixture files", file=sys.stderr)
    else:
        with tempfile.TemporaryDirectory(prefix="mscal_gui_calib_smoke_") as tmp:
            sel_out = os.path.join(tmp, "selected")
            cal_out = os.path.join(tmp, "calib")
            os.makedirs(sel_out, exist_ok=True)
            os.makedirs(cal_out, exist_ok=True)
            if not run_gui_smoke(
                gui,
                [
                    "--calibration-input-observations", obs,
                    "--calibration-camera-config", cam_cfg,
                    "--selection-output-dir", sel_out,
                    "--calibration-output-dir", cal_out,
                    "--smoke-exit-after-calibration-run",
                ],
                "smoke-exit-after-calibration-run: ok",
                "calibration run smoke",
            ):
                ok = False
            else:
                arts = os.path.join(cal_out, "artifacts.yaml")
                if not os.path.isfile(arts):
                    print("[fail] calibration smoke: artifacts.yaml not found",
                          file=sys.stderr)
                    ok = False

    # Regression smokes.
    euroc_cam = find_file("tests", "fixtures", "euroc",
                          "euroc_camera_minimal", "mav0", "cam0")
    art_dir = find_file("examples", "artifacts", "camera_checkerboard_synthetic")
    obs_file = find_file("tests", "fixtures", "target_observations",
                         "checkerboard_calibration_synthetic.yaml")

    regression = [
        (["--smoke-exit"], "smoke-exit: ok", "smoke-exit"),
        (
            ["--open-artifacts", art_dir, "--smoke-exit-after-load"],
            "smoke-exit-after-load: ok",
            "smoke-exit-after-load",
        ),
        (
            ["--camera-data-source", euroc_cam,
             "--camera-data-source-format", "euroc_camera",
             "--smoke-exit-after-camera-load"],
            "smoke-exit-after-camera-load: ok",
            "smoke-exit-after-camera-load",
        ),
        (
            ["--target-observations", obs_file, "--smoke-exit-after-target-load"],
            "smoke-exit-after-target-load: ok",
            "smoke-exit-after-target-load",
        ),
        (
            ["--target-observations", obs_file, "--smoke-exit-after-coverage"],
            "smoke-exit-after-coverage: ok",
            "smoke-exit-after-coverage",
        ),
        (
            ["--camera-data-source", euroc_cam,
             "--camera-data-source-format", "euroc_camera",
             "--smoke-exit-after-config-load"],
            "smoke-exit-after-config-load: ok",
            "smoke-exit-after-config-load",
        ),
    ]
    for args, fragment, label in regression:
        if not run_gui_smoke(gui, args, fragment, label):
            ok = False

    return ok


def main():
    ok = True

    if not check_source_needles():
        ok = False

    if not check_doc_needles():
        ok = False

    gui = find_gui_binary()
    if gui is None:
        print("[skip] mscal-gui binary not found (desktop-dev build not present)",
              file=sys.stderr)
    else:
        if not check_binary_smokes(gui):
            ok = False

    if ok:
        print("[pass] e2e_native_gui_camera_calibration_run")
        return 0
    return 1


if __name__ == "__main__":
    sys.exit(main())
