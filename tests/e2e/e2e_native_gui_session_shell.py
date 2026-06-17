#!/usr/bin/env python3
"""M6h1: Native GUI session shell source/docs presence check.

Validates that:
- The calibration_session.hpp header exists with the required types.
- The workbench_shell.cpp contains the top-level navigation and placeholder panels.
- The wave doc exists with the expected content.
- The GUI binary smoke paths still succeed (if the binary is present).
"""

import os
import subprocess
import sys

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))

SESSION_HEADER = os.path.join(REPO, "gui", "workbench", "calibration_session.hpp")
WORKBENCH_SHELL = os.path.join(REPO, "gui", "workbench", "workbench_shell.cpp")
WAVE_DOC = os.path.join(
    REPO, "docs", "manual_validation", "runs", "m6h1_native_gui_session_shell.md"
)
GUI_BINARY = os.path.join(
    REPO, "build", "desktop-dev", "apps", "mscal_gui", "mscal-gui"
)
CHECKERBOARD_ARTIFACTS = os.path.join(
    REPO, "examples", "artifacts", "camera_checkerboard_synthetic", "artifacts.yaml"
)

HEADER_NEEDLES = [
    "CalibrationWorkflowMode",
    "CalibrationType",
    "WorkflowStageStatus",
    "CalibrationSession",
    "Home",
    "CameraCalibration",
    "ImuCalibration",
    "ArtifactReview",
    "ReportsExport",
    "CameraIntrinsics",
    "ImuAllan",
    "session_name",
    "artifact_bundle_paths",
]

SHELL_NEEDLES = [
    "CalibrationWorkflowMode",
    "Home / Session",
    "Camera Calibration",
    "IMU Calibration",
    "Existing Artifact Review",
    "Reports / Export",
    "draw_home_panel",
    "draw_camera_workflow_placeholder",
    "draw_imu_workflow_placeholder",
    "draw_reports_export_placeholder",
    "draw_nav_sidebar",
    "workbench_set_mode",
    "M6h2",
    "M6i1",
]

WAVE_DOC_NEEDLES = [
    "M6h1",
    "session shell",
    "Home / Session",
    "Camera Calibration",
    "IMU Calibration",
    "Existing Artifact Review",
    "Reports / Export",
    "CalibrationSession",
    "CalibrationWorkflowMode",
]


def check_needles(path: str, needles: list[str], label: str) -> list[str]:
    if not os.path.isfile(path):
        return [f"file not found: {os.path.relpath(path, REPO)}"]
    text = open(path, encoding="utf-8").read()
    errors = []
    for needle in needles:
        if needle not in text:
            errors.append(f"  [{label}] missing: {needle!r}")
    return errors


def run_binary_smoke(binary: str, args: list[str], label: str) -> list[str]:
    if not os.path.isfile(binary):
        print(f"  SKIP {label}: binary not found (not a desktop-dev build)")
        return []
    try:
        result = subprocess.run(
            [binary] + args,
            capture_output=True,
            text=True,
            timeout=15,
        )
        if result.returncode != 0:
            return [
                f"  [{label}] exited {result.returncode}",
                f"    stderr: {result.stderr.strip()}",
            ]
        return []
    except subprocess.TimeoutExpired:
        return [f"  [{label}] timed out"]
    except Exception as exc:
        return [f"  [{label}] error: {exc}"]


def main() -> int:
    errors: list[str] = []

    errors += check_needles(SESSION_HEADER, HEADER_NEEDLES, "calibration_session.hpp")
    errors += check_needles(WORKBENCH_SHELL, SHELL_NEEDLES, "workbench_shell.cpp")
    errors += check_needles(WAVE_DOC, WAVE_DOC_NEEDLES, "wave doc")

    errors += run_binary_smoke(GUI_BINARY, ["--smoke-exit"], "--smoke-exit")
    errors += run_binary_smoke(
        GUI_BINARY,
        ["--open-artifacts", CHECKERBOARD_ARTIFACTS, "--smoke-exit-after-load"],
        "--open-artifacts --smoke-exit-after-load",
    )

    if errors:
        print("FAIL: e2e_native_gui_session_shell", file=sys.stderr)
        for e in errors:
            print(e, file=sys.stderr)
        return 1

    print(
        f"OK: session shell checks passed "
        f"({len(HEADER_NEEDLES)} header + {len(SHELL_NEEDLES)} shell + "
        f"{len(WAVE_DOC_NEEDLES)} doc needles)"
    )
    return 0


if __name__ == "__main__":
    sys.exit(main())
