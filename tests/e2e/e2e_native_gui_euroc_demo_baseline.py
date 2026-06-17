#!/usr/bin/env python3
"""M6g1: Native GUI EuRoC demo baseline doc presence checks.

Validates that docs/manual_validation/runs/m6g1_native_gui_euroc_demo_baseline.md
exists and contains the required content sections for the EuRoC demo workflow.

No runtime required. Checked from the repo root via path traversal.
"""

import os
import sys

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
DOC = os.path.join(
    REPO,
    "docs",
    "manual_validation",
    "runs",
    "m6g1_native_gui_euroc_demo_baseline.md",
)

NEEDLES = [
    "EuRoC",
    "native GUI",
    "cam_april/cam0",
    "cam_checkerboard/cam0",
    "target-config",
    "camera-config",
    "artifacts.yaml",
    "target_observations.yaml",
    "reprojection_residuals.yaml",
    "quality_summary",
    "gate_results",
    "calibration_report.md",
    "AprilGrid",
    "checkerboard",
    "GUI demo load instructions",
    "Known limitations",
    "passed_with_warnings",
    "desktop-dev",
    "detect-targets-debug",
    "camera-calibrate",
    "select-target-observations",
    "GLFW",
    "Recommendation",
]


def main() -> int:
    errors: list[str] = []

    if not os.path.isfile(DOC):
        print(f"FAIL: doc not found: {DOC}", file=sys.stderr)
        return 1

    text = open(DOC, encoding="utf-8").read()

    for needle in NEEDLES:
        if needle not in text:
            errors.append(f"  missing needle: {needle!r}")

    if errors:
        print(f"FAIL: {DOC}", file=sys.stderr)
        for e in errors:
            print(e, file=sys.stderr)
        return 1

    print(f"OK: {len(NEEDLES)} needles found in {os.path.relpath(DOC, REPO)}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
