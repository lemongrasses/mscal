#!/usr/bin/env python3
"""Docs presence check for M6d1 native GUI target observation review."""

import os
import sys

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
REVIEW_DOC = os.path.join(
    REPO,
    "docs",
    "manual_validation",
    "runs",
    "m6d1_native_gui_target_observation_review.md",
)

REQUIRED = (
    "native GUI",
    "checkerboard",
    "AprilGrid",
    "target_observations.yaml",
    "reprojection_residuals.yaml",
    "quality.yaml",
    "artifacts.yaml",
    "calibration_report.md",
    "known limitations",
    "recommended next wave",
)


def main():
    errors = []
    if not os.path.isfile(REVIEW_DOC):
        errors.append("missing m6d1_native_gui_target_observation_review.md")
        for e in errors:
            print("[fail] " + e, file=sys.stderr)
        return 1

    with open(REVIEW_DOC, encoding="utf-8") as f:
        doc = f.read()

    for needle in REQUIRED:
        if needle not in doc:
            errors.append("review doc missing: " + needle)

    if errors:
        for e in errors:
            print("[fail] " + e, file=sys.stderr)
        return 1

    print("[pass] e2e_native_gui_target_observation_review")
    return 0


if __name__ == "__main__":
    sys.exit(main())
