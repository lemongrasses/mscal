#!/usr/bin/env python3
"""M6f2: Docs presence check for the Phase 1 camera calibration release note."""

import os
import sys

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
RELEASE_NOTE = os.path.join(
    REPO, "docs", "manual_validation",
    "camera_calibration_phase1_release_note.md"
)


def read(path):
    with open(path, encoding="utf-8") as f:
        return f.read()


def main():
    errors = []
    if not os.path.isfile(RELEASE_NOTE):
        errors.append(
            "missing docs/manual_validation/camera_calibration_phase1_release_note.md"
        )
        for e in errors:
            print("[fail] " + e, file=sys.stderr)
        return 1

    doc = read(RELEASE_NOTE)
    for needle in (
        "Phase 1 release note",
        "target-config",
        "camera-config",
        "sensor.yaml",
        "detect-targets-debug",
        "select-target-observations",
        "camera-calibrate",
        "result.yaml",
        "quality.yaml",
        "reprojection_report.yaml",
        "reprojection_residuals.yaml",
        "calibration_report.md",
        "artifacts.yaml",
        "camera_checkerboard_synthetic",
        "camera_aprilgrid_synthetic",
        "developer_environment.md",
        "CMake >= 3.23",
        "system-deps",
        "Known limitations",
        "Phase 2",
    ):
        if needle not in doc:
            errors.append("release note missing: " + needle)

    for e in errors:
        print("[fail] " + e, file=sys.stderr)
    if errors:
        return 1

    print("[pass] e2e_camera_calibration_phase1_release_note")
    return 0


if __name__ == "__main__":
    sys.exit(main())
