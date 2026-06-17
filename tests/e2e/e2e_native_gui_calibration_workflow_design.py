#!/usr/bin/env python3
"""M6h0: Native GUI calibration workflow architecture doc presence check.

Validates that docs/native_gui_calibration_workflow_design.md exists and
contains the required content describing the camera and IMU workflow stages,
the CalibrationSession model, missing GUI models, and proposed implementation waves.
"""

import os
import sys

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
DOC = os.path.join(REPO, "docs", "native_gui_calibration_workflow_design.md")

NEEDLES = [
    "calibration workflow workbench",
    "artifact review",
    "CalibrationSession",
    "Camera Calibration",
    "IMU Calibration",
    "image_folder",
    "euroc_camera",
    "live camera",
    "detect-targets-debug",
    "select-target-observations",
    "camera-calibrate",
    "coverage guidance",
    "imu-calibrate",
    "Allan deviation",
    "gyro x/y/z",
    "accel x/y/z",
    "AllanCurveViewModel",
    "artifact bundle",
    "M6h1",
    "M6i2",
    "M6i3",
]


def main() -> int:
    if not os.path.isfile(DOC):
        print(f"FAIL: doc not found: {DOC}", file=sys.stderr)
        return 1

    text = open(DOC, encoding="utf-8").read()
    errors: list[str] = []

    for needle in NEEDLES:
        if needle not in text:
            errors.append(f"  missing needle: {needle!r}")

    if errors:
        print(f"FAIL: {os.path.relpath(DOC, REPO)}", file=sys.stderr)
        for e in errors:
            print(e, file=sys.stderr)
        return 1

    print(f"OK: {len(NEEDLES)} needles found in {os.path.relpath(DOC, REPO)}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
