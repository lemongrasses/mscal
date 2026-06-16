#!/usr/bin/env python3
"""Docs presence check for target-config Phase 1 signoff (M6b3)."""

import os
import sys

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
SIGNOFF_DOC = os.path.join(
    REPO, "docs", "manual_validation", "target_config_phase1_signoff.md"
)

REQUIRED_STRINGS = (
    "--target-config",
    "AprilGrid",
    "checkerboard",
    "tagRows",
    "targetRows",
    "detect-targets-debug",
    "select-target-observations",
    "camera-calibrate",
    "cam_april/cam0",
    "cam_april/cam1",
    "imu_april/cam0",
    "cam_checkerboard/cam0",
    "passed_with_warnings",
    "known limitations",
)


def main():
    errors = []
    if not os.path.isfile(SIGNOFF_DOC):
        errors.append("missing docs/manual_validation/target_config_phase1_signoff.md")
        for e in errors:
            print("[fail] " + e, file=sys.stderr)
        return 1

    with open(SIGNOFF_DOC, encoding="utf-8") as f:
        doc = f.read()

    for needle in REQUIRED_STRINGS:
        if needle not in doc:
            errors.append("signoff doc missing: " + needle)

    if errors:
        for e in errors:
            print("[fail] " + e, file=sys.stderr)
        return 1

    print("[pass] e2e_target_config_phase1_signoff")
    return 0


if __name__ == "__main__":
    sys.exit(main())
