#!/usr/bin/env python3
"""E2E: M6h6 end-to-end camera workflow demo pass.

Validates:
  - source/docs contain expected end-to-end workflow content
  - output directory auto-creation is implemented
  - step-by-step workflow guidance is present in source
  - calibration run smoke works with non-existent output directories
    (proving auto-create is active)
  - all prior smoke tests remain intact (regression guard)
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
    """Confirm end-to-end workflow content in source and docs."""
    ok = True

    # camera_data_source_panel.cpp — step guidance.
    panel = read_file("gui", "workbench", "camera_data_source_panel.cpp")
    panel_needles = [
        "Camera Calibration Workflow",
        "Load a camera data source",
        "Configure Target and Camera settings",
        "Click Detect",
        "Review Dataset Quality, then click Calibrate",
        "Artifact Review",
    ]
    for n in panel_needles:
        if not check_needle("camera_data_source_panel.cpp", panel, n):
            ok = False

    # Output directory auto-creation in detector execution.
    detector = read_file("gui", "workbench", "camera_detector_execution.cpp")
    if not check_needle("camera_detector_execution.cpp", detector,
                        "create_directories"):
        ok = False
    if not check_needle("camera_detector_execution.cpp", detector,
                        "Failed to create output directory"):
        ok = False

    # Output directory auto-creation in calibration run.
    cal_run = read_file("gui", "workbench", "camera_calibration_run.cpp")
    if not check_needle("camera_calibration_run.cpp", cal_run,
                        "create_directories"):
        ok = False
    if not check_needle("camera_calibration_run.cpp", cal_run,
                        "Failed to create selection output directory"):
        ok = False
    if not check_needle("camera_calibration_run.cpp", cal_run,
                        "Failed to create calibration output directory"):
        ok = False

    # Wave doc.
    doc = read_file("docs", "manual_validation", "runs",
                    "m6h6_camera_workflow_demo_pass.md")
    doc_needles = [
        "M6h6",
        "end-to-end",
        "Camera Calibration workflow",
        "output directory",
        "target detection",
        "coverage guidance",
        "select-target-observations",
        "camera-calibrate",
        "auto-load",
        "artifacts.yaml",
        "generated_artifacts_path",
        "blocking",
    ]
    for n in doc_needles:
        if not check_needle("wave doc", doc, n):
            ok = False

    # Design doc updated.
    design = read_file("docs", "native_gui_calibration_workflow_design.md")
    if not check_needle("design doc", design, "M6h6"):
        ok = False

    return ok


def run_gui_smoke(gui, args, expected_stdout_fragment, label):
    r = subprocess.run([gui] + args, capture_output=True, text=True, timeout=120)
    if r.returncode != 0:
        print(f"[fail] {label}: exit {r.returncode}", file=sys.stderr)
        print(r.stderr[:600], file=sys.stderr)
        return False
    if expected_stdout_fragment and expected_stdout_fragment not in r.stdout:
        print(f"[fail] {label}: expected '{expected_stdout_fragment}' in stdout",
              file=sys.stderr)
        print("stdout:", r.stdout[:400], file=sys.stderr)
        return False
    return True


def check_binary_smokes(gui):
    ok = True

    obs = find_file("tests", "fixtures", "target_observations",
                    "checkerboard_calibration_synthetic.yaml")
    cam_cfg = find_file("tests", "fixtures", "camera_configs", "sensor_640x480.yaml")

    # Calibration run smoke with non-existent output directories (M6h6 auto-create).
    if os.path.isfile(obs) and os.path.isfile(cam_cfg):
        with tempfile.TemporaryDirectory(prefix="mscal_gui_m6h6_smoke_") as tmp:
            # Intentionally do NOT pre-create subdirectories.
            sel_out = os.path.join(tmp, "new_subdir", "selected")
            cal_out = os.path.join(tmp, "new_subdir", "calib")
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
                "calibration smoke with non-existent dirs (auto-create)",
            ):
                ok = False
            else:
                arts = os.path.join(cal_out, "artifacts.yaml")
                if not os.path.isfile(arts):
                    print("[fail] auto-create smoke: artifacts.yaml not found",
                          file=sys.stderr)
                    ok = False
    else:
        print("[skip] calibration smoke: missing fixtures", file=sys.stderr)

    # Regression smokes.
    euroc_cam = find_file("tests", "fixtures", "euroc",
                          "euroc_camera_minimal", "mav0", "cam0")
    art_dir = find_file("examples", "artifacts", "camera_checkerboard_synthetic")
    obs_file = obs

    regression = [
        (["--smoke-exit"], "smoke-exit: ok", "smoke-exit"),
        (["--open-artifacts", art_dir, "--smoke-exit-after-load"],
         "smoke-exit-after-load: ok", "smoke-exit-after-load"),
        (["--camera-data-source", euroc_cam,
          "--camera-data-source-format", "euroc_camera",
          "--smoke-exit-after-camera-load"],
         "smoke-exit-after-camera-load: ok", "smoke-exit-after-camera-load"),
        (["--target-observations", obs_file, "--smoke-exit-after-target-load"],
         "smoke-exit-after-target-load: ok", "smoke-exit-after-target-load"),
        (["--target-observations", obs_file, "--smoke-exit-after-coverage"],
         "smoke-exit-after-coverage: ok", "smoke-exit-after-coverage"),
        (["--camera-data-source", euroc_cam,
          "--camera-data-source-format", "euroc_camera",
          "--smoke-exit-after-config-load"],
         "smoke-exit-after-config-load: ok", "smoke-exit-after-config-load"),
        (["--calibration-input-observations", obs,
          "--calibration-camera-config", cam_cfg,
          "--selection-output-dir", "/tmp/mscal_gui_m6h6_reg/sel",
          "--calibration-output-dir", "/tmp/mscal_gui_m6h6_reg/cal",
          "--smoke-exit-after-calibration-run"],
         "smoke-exit-after-calibration-run: ok", "smoke-exit-after-calibration-run"),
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
        print("[skip] mscal-gui binary not found (desktop-dev build not present)",
              file=sys.stderr)
    else:
        if not check_binary_smokes(gui):
            ok = False

    if ok:
        print("[pass] e2e_native_gui_camera_workflow_demo_pass")
        return 0
    return 1


if __name__ == "__main__":
    sys.exit(main())
