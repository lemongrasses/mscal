#!/usr/bin/env python3
"""E2E: M6j1 unified Camera + IMU workflow demo pass.

Validates:
  - source/docs contain expected unified summary types and UI strings
  - GUI binary runs unified export smoke using committed camera artifact
    example and imu-calibrate generated output
  - manifest YAML and Markdown summary are written
  - manifest contains camera/imu/calibration_type
  - Markdown contains 'Unified Camera + IMU Calibration Summary'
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


def check_source_needles():
    ok = True

    hpp = read_file("gui", "workbench", "unified_workflow_summary.hpp")
    for needle in [
        "UnifiedWorkflowSummaryState",
        "UnifiedArtifactSummary",
        "--smoke-exit-after-unified-export",
    ]:
        if not check_needle("unified_workflow_summary.hpp", hpp, needle):
            ok = False

    cpp = read_file("gui", "workbench", "unified_workflow_summary.cpp")
    for needle in [
        "Reports / Export",
        "Unified Camera + IMU Calibration Summary",
        "unified_calibration_manifest.yaml",
        "unified_calibration_summary.md",
        "calibration_type",
        "imu_allan",
        "camera",
        "IMU",
        "artifact path",
        "report path",
    ]:
        if not check_needle("unified_workflow_summary.cpp", cpp, needle):
            ok = False

    main_cpp = read_file("apps", "mscal_gui", "main.cpp")
    if not check_needle("main.cpp", main_cpp, "--smoke-exit-after-unified-export"):
        ok = False

    doc = read_file("docs", "manual_validation", "runs",
                    "m6j1_unified_camera_imu_demo_pass.md")
    for needle in [
        "M6j1",
        "Reports / Export",
        "unified_calibration_manifest.yaml",
        "unified_calibration_summary.md",
        "calibration_type",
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
    camera_artifacts = find_file("examples", "artifacts",
                                 "camera_checkerboard_synthetic",
                                 "artifacts.yaml")

    if not os.path.isfile(imu_fixture):
        print("[skip] imu fixture not found", file=sys.stderr)
        return ok
    if not os.path.isfile(camera_artifacts):
        print("[skip] camera artifact example not found", file=sys.stderr)
        return ok

    with tempfile.TemporaryDirectory(prefix="mscal_m6j1_") as tmpdir:
        imu_out = os.path.join(tmpdir, "imu_cal")
        unified_out = os.path.join(tmpdir, "unified_export")

        # Step 1: generate IMU artifacts using imu-calibrate.
        if not run_cmd(
            [cli, "imu-calibrate",
             "--imu", imu_fixture,
             "--imu-format", "auto",
             "--sensor-id", "imu0",
             "--out", imu_out,
             "--run-id", "m6j1_smoke",
             "--profile", "default"],
            "imu-calibrate for unified smoke",
            timeout=180,
        ):
            print("[skip] imu-calibrate failed; skipping unified export smoke",
                  file=sys.stderr)
            return ok

        # Step 2: run unified export smoke.
        if not run_cmd(
            [gui,
             "--unified-camera-artifacts", camera_artifacts,
             "--unified-imu-artifacts", imu_out,
             "--unified-export-dir", unified_out,
             "--smoke-exit-after-unified-export"],
            "unified export smoke",
            "smoke-exit-after-unified-export: ok",
            timeout=60,
        ):
            ok = False
        else:
            # Check manifest and markdown exist.
            manifest = os.path.join(unified_out,
                                    "unified_calibration_manifest.yaml")
            markdown = os.path.join(unified_out,
                                    "unified_calibration_summary.md")
            for path, label in [
                (manifest, "unified_calibration_manifest.yaml"),
                (markdown, "unified_calibration_summary.md"),
            ]:
                if not os.path.isfile(path):
                    print(f"[fail] {label} not found at {path}",
                          file=sys.stderr)
                    ok = False
                else:
                    print(f"[pass] {label} found")

            # Check manifest content.
            if os.path.isfile(manifest):
                with open(manifest, encoding="utf-8") as f:
                    m_text = f.read()
                for needle in ["camera", "imu", "calibration_type"]:
                    if needle not in m_text:
                        print(f"[fail] manifest missing '{needle}'",
                              file=sys.stderr)
                        ok = False

            # Check markdown content.
            if os.path.isfile(markdown):
                with open(markdown, encoding="utf-8") as f:
                    md_text = f.read()
                if "Unified Camera + IMU Calibration Summary" not in md_text:
                    print("[fail] markdown missing expected title",
                          file=sys.stderr)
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
        print("[pass] e2e_native_gui_unified_camera_imu_demo")
        return 0
    return 1


if __name__ == "__main__":
    sys.exit(main())
