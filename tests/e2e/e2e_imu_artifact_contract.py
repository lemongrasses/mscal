#!/usr/bin/env python3
"""E2E: M6i1 IMU artifact contract audit — docs presence check.

Verifies that docs/imu_artifact_contract.md and the M6i1 wave doc contain
all expected terms, confirming the audit is complete and the contract is
documented.
"""

import os
import sys

REPO = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))


def read_file(*relpath):
    path = os.path.join(REPO, *relpath)
    if not os.path.isfile(path):
        return ""
    with open(path, encoding="utf-8", errors="replace") as f:
        return f.read()


def check_needle(label, content, needle):
    if needle not in content:
        print(f"[fail] {label}: missing '{needle}'", file=sys.stderr)
        return False
    return True


def check_contract_doc():
    doc = read_file("docs", "imu_artifact_contract.md")
    label = "imu_artifact_contract.md"
    ok = True

    needles = [
        "IMU artifact contract",
        "imu-calibrate",
        "imu-allan-debug",
        "inspect-dataset --imu",
        "artifacts.yaml",
        "result.yaml",
        "quality.yaml",
        "allan_curves.yaml",
        "diagnostics.yaml",
        "calibration_report.md",
        "gyro x",
        "gyro y",
        "gyro z",
        "accel x",
        "accel y",
        "accel z",
        "Allan deviation",
        "noise density",
        "random walk",
        "bias instability",
        "units",
        "M6i2",
        "M6i3",
        "M6i4",
        "M6i5",
    ]
    for n in needles:
        if not check_needle(label, doc, n):
            ok = False
    return ok


def check_wave_doc():
    doc = read_file("docs", "manual_validation", "runs",
                    "m6i1_imu_artifact_contract_audit.md")
    label = "m6i1_imu_artifact_contract_audit.md"
    ok = True

    needles = [
        "M6i1",
        "imu-calibrate",
        "imu-allan-debug",
        "inspect-dataset",
        "artifacts.yaml",
        "allan_curve.csv",
        "result.yaml",
        "quality.yaml",
        "diagnostics.yaml",
        "calibration_report.md",
        "noise density",
        "random walk",
        "bias instability",
        "Allan",
        "M6i2",
        "M6i3",
    ]
    for n in needles:
        if not check_needle(label, doc, n):
            ok = False
    return ok


def check_design_doc():
    doc = read_file("docs", "native_gui_calibration_workflow_design.md")
    label = "native_gui_calibration_workflow_design.md"
    ok = True
    for n in ["M6i1", "M6i2", "M6i3", "M6i4"]:
        if not check_needle(label, doc, n):
            ok = False
    return ok


def main():
    ok = True
    if not check_contract_doc():
        ok = False
    if not check_wave_doc():
        ok = False
    if not check_design_doc():
        ok = False

    if ok:
        print("[pass] e2e_imu_artifact_contract")
        return 0
    return 1


if __name__ == "__main__":
    sys.exit(main())
