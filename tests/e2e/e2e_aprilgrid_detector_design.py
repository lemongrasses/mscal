#!/usr/bin/env python3
"""Docs presence check for AprilGrid detector design (M5ar)."""

import os
import sys

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
DESIGN_DOC = os.path.join(REPO, "docs", "aprilgrid_detector_design.md")
EUROC_REVIEW = os.path.join(
    REPO, "docs", "manual_validation", "euroc_calibration_dataset_review.md"
)


def read(path):
    with open(path, encoding="utf-8") as f:
        return f.read()


def main():
    errors = []
    if not os.path.isfile(DESIGN_DOC):
        errors.append("missing docs/aprilgrid_detector_design.md")
        for e in errors:
            print("[fail] " + e, file=sys.stderr)
        return 1

    doc = read(DESIGN_DOC)
    for needle in (
        "AprilGrid",
        "cam_april",
        "imu_april",
        "tagRows",
        "tagCols",
        "tagSize",
        "tagSpacing",
        "target_observations.yaml",
        "object point builder",
        "detect-targets-debug",
        "apriltag",
        "wave/phase1-m5as-aprilgrid-target-model",
    ):
        if needle not in doc:
            errors.append("design doc missing: " + needle)

    if "OpenCV" not in doc and "ArUco" not in doc:
        errors.append("design doc missing OpenCV ArUco backend discussion")

    if os.path.isfile(EUROC_REVIEW):
        review = read(EUROC_REVIEW)
        if "aprilgrid_detector_design" not in review:
            errors.append("EuRoC review missing link to aprilgrid design")
    else:
        errors.append("missing euroc_calibration_dataset_review.md")

    if errors:
        for e in errors:
            print("[fail] " + e, file=sys.stderr)
        return 1

    print("[pass] e2e_aprilgrid_detector_design")
    return 0


if __name__ == "__main__":
    sys.exit(main())
