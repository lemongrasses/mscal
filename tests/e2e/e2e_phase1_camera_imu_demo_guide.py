#!/usr/bin/env python3
"""Docs presence check for the Phase 1 Camera + IMU GUI demo guide (M6j2)."""

import os
import sys

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
GUIDE = os.path.join(
    REPO, "docs", "demo", "phase1_camera_imu_gui_operator_guide.md"
)
CHECKLIST = os.path.join(
    REPO, "docs", "demo", "phase1_camera_imu_gui_demo_checklist.md"
)


def read(path):
    with open(path, encoding="utf-8") as f:
        return f.read()


def main():
    errors = []

    if not os.path.isfile(GUIDE):
        errors.append("missing docs/demo/phase1_camera_imu_gui_operator_guide.md")
    if not os.path.isfile(CHECKLIST):
        errors.append("missing docs/demo/phase1_camera_imu_gui_demo_checklist.md")

    if errors:
        for e in errors:
            print("[fail] " + e, file=sys.stderr)
        return 1

    guide = read(GUIDE)
    checklist = read(CHECKLIST)

    for needle in (
        "Phase 1 Camera + IMU GUI operator guide",
        "Camera workflow demo",
        "IMU workflow demo",
        "Reports / Export demo",
        "unified_calibration_manifest.yaml",
        "unified_calibration_summary.md",
        "tests/fixtures/imu_allan/matlab_reference_input.csv",
        "examples/artifacts/camera_checkerboard_synthetic/artifacts.yaml",
        "No stereo calibration",
        "No camera-IMU extrinsic calibration",
        "No live camera stream",
        "No live IMU stream",
        "blocking",
        "Troubleshooting",
        "Presentation script",
    ):
        if needle not in guide:
            errors.append("operator guide missing: " + needle)

    if "demo checklist" not in checklist.lower():
        errors.append("checklist missing: demo checklist")

    for e in errors:
        print("[fail] " + e, file=sys.stderr)
    if errors:
        return 1

    print("[pass] e2e_phase1_camera_imu_demo_guide")
    return 0


if __name__ == "__main__":
    sys.exit(main())
