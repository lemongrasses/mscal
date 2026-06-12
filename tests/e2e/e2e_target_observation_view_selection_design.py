#!/usr/bin/env python3
"""Docs presence check for target observation view selection design (M5ap)."""

import os
import sys

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
DESIGN_DOC = os.path.join(REPO, "docs", "target_observation_view_selection_design.md")
M5AO_DOC = os.path.join(
    REPO,
    "docs",
    "manual_validation",
    "runs",
    "euroc_m5ao_checkerboard_calibration_review.md",
)


def read(path):
    with open(path, encoding="utf-8") as f:
        return f.read()


def main():
    errors = []
    if not os.path.isfile(DESIGN_DOC):
        errors.append("missing docs/target_observation_view_selection_design.md")
        for e in errors:
            print("[fail] " + e, file=sys.stderr)
        return 1

    doc = read(DESIGN_DOC)
    for needle in (
        "select-target-observations",
        "uniform_by_observation_order",
        "uniform_by_frame_index",
        "timestamp_ns",
        "selection_report.yaml",
        "artifacts.yaml",
        "EuRoC",
        "AprilGrid",
        "wave/phase1-m5aq-target-observation-selector-cli",
    ):
        if needle not in doc:
            errors.append("design doc missing: " + needle)

    if os.path.isfile(M5AO_DOC):
        m5ao = read(M5AO_DOC)
        if "target_observation_view_selection_design" not in m5ao:
            errors.append("M5ao review missing link to view selection design")
    else:
        errors.append("missing euroc_m5ao_checkerboard_calibration_review.md")

    if errors:
        for e in errors:
            print("[fail] " + e, file=sys.stderr)
        return 1

    print("[pass] e2e_target_observation_view_selection_design")
    return 0


if __name__ == "__main__":
    sys.exit(main())
