#!/usr/bin/env python3
"""Docs presence check for EuRoC camera-config real smoke (M6e2)."""

import os
import sys

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
SMOKE_DOC = os.path.join(
    REPO, "docs", "manual_validation", "runs",
    "euroc_m6e2_camera_config_smoke.md"
)


def read(path):
    with open(path, encoding="utf-8") as f:
        return f.read()


def main():
    errors = []
    if not os.path.isfile(SMOKE_DOC):
        errors.append("missing docs/manual_validation/runs/euroc_m6e2_camera_config_smoke.md")
        for e in errors:
            print("[fail] " + e, file=sys.stderr)
        return 1

    doc = read(SMOKE_DOC)
    for needle in (
        "--camera-config",
        "sensor.yaml",
        "resolution: [752, 480]",
        "cam_april/cam0",
        "cam_checkerboard/cam0",
        "explicit",
        "mismatch",
        "missing",
        "Known limitations",
    ):
        if needle not in doc:
            errors.append("smoke doc missing: " + needle)

    for e in errors:
        print("[fail] " + e, file=sys.stderr)
    if errors:
        return 1

    print("[pass] e2e_camera_config_real_smoke_doc")
    return 0


if __name__ == "__main__":
    sys.exit(main())
