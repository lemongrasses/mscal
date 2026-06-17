#!/usr/bin/env python3
"""Docs presence check for Phase 1 camera calibration consolidation (M6f1)."""

import os
import sys

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
CONSOLIDATION_DOC = os.path.join(
    REPO, "docs", "manual_validation",
    "camera_calibration_phase1_consolidation.md"
)


def read(path):
    with open(path, encoding="utf-8") as f:
        return f.read()


def main():
    errors = []
    if not os.path.isfile(CONSOLIDATION_DOC):
        errors.append(
            "missing docs/manual_validation/camera_calibration_phase1_consolidation.md"
        )
        for e in errors:
            print("[fail] " + e, file=sys.stderr)
        return 1

    doc = read(CONSOLIDATION_DOC)
    for needle in (
        "Phase 1",
        "target-config",
        "camera-config",
        "sensor.yaml",
        "resolution: [width, height]",
        "detect-targets-debug",
        "select-target-observations",
        "camera-calibrate",
        "passed_with_warnings",
        "quality_summary",
        "gate_results",
        "artifacts.yaml",
        "reprojection_residuals.yaml",
        "native GUI",
        "AprilGrid",
        "checkerboard",
        "cam_april/cam0",
        "cam_checkerboard/cam0",
        "Known limitations",
        "Phase 1 signoff",
    ):
        if needle not in doc:
            errors.append("consolidation doc missing: " + needle)

    for e in errors:
        print("[fail] " + e, file=sys.stderr)
    if errors:
        return 1

    print("[pass] e2e_camera_calibration_phase1_consolidation")
    return 0


if __name__ == "__main__":
    sys.exit(main())
