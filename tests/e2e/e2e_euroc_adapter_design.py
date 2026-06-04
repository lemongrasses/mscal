#!/usr/bin/env python3
"""Docs presence check for EuRoC adapter design (M5aj)."""

import os
import sys

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
DESIGN_DOC = os.path.join(REPO, "docs", "euroc_dataset_adapter_design.md")
REVIEW_DOC = os.path.join(
    REPO, "docs", "manual_validation", "euroc_calibration_dataset_review.md"
)


def read(path):
    with open(path, encoding="utf-8") as f:
        return f.read()


def main():
    errors = []
    if not os.path.isfile(DESIGN_DOC):
        errors.append("missing docs/euroc_dataset_adapter_design.md")
        for e in errors:
            print("[fail] " + e, file=sys.stderr)
        return 1

    doc = read(DESIGN_DOC)
    for needle in (
        "euroc_camera",
        "M5ak",
        "M5al",
        "euroc_imu",
        "#timestamp [ns]",
        "w_RS_S_x",
        "a_RS_S_x",
        "AprilGrid",
        "wave/phase1-m5ak-euroc-camera-adapter",
        "wave/phase1-m5al-euroc-imu-adapter",
        "wave/phase1-m5an-aprilgrid-detector-design",
    ):
        if needle not in doc:
            errors.append("design doc missing: " + needle)

    if os.path.isfile(REVIEW_DOC):
        review = read(REVIEW_DOC)
        if "euroc_dataset_adapter_design" not in review:
            errors.append("review doc missing link to adapter design")
    else:
        errors.append("missing euroc_calibration_dataset_review.md")

    if errors:
        for e in errors:
            print("[fail] " + e, file=sys.stderr)
        return 1

    print("[pass] e2e_euroc_adapter_design")
    return 0


if __name__ == "__main__":
    sys.exit(main())
