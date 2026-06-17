#!/usr/bin/env python3
"""M6d4: Camera example artifact bundle completeness and portability checks.

Validates that:
  - camera_calibrate_minimal has the full six-file solver-run artifact set
  - camera_checkerboard_synthetic has the full six-file set with quality_summary
  - camera_aprilgrid_synthetic has the full six-file set with quality_summary
  - artifacts.yaml in each bundle indexes all expected files
  - indexed files exist on disk
  - quality.yaml in modern bundles has quality_summary and gate_results
  - calibration_report.md contains quality gate decisions
  - no committed artifact contains /tmp or local dataset root strings
"""

import os
import sys

import yaml

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
EXAMPLES = os.path.join(REPO, "examples", "artifacts")

SIX_FILE_SET = {
    "result.yaml",
    "quality.yaml",
    "reprojection_report.yaml",
    "reprojection_residuals.yaml",
    "calibration_report.md",
    "artifacts.yaml",
}

MACHINE_PATH_NEEDLES = ("/tmp/", "/home/", "DATASET_ROOT", "point001", "point-3050",
                        "lemongrass/datasets")


def read_text(path):
    with open(path, encoding="utf-8") as f:
        return f.read()


def read_yaml(path):
    with open(path, encoding="utf-8") as f:
        return yaml.safe_load(f)


def check_bundle(bundle_name, require_quality_summary=False):
    errors = []
    bundle_dir = os.path.join(EXAMPLES, bundle_name)

    if not os.path.isdir(bundle_dir):
        errors.append(f"missing example bundle directory: {bundle_name}")
        return errors

    present = set(os.listdir(bundle_dir))
    for fname in SIX_FILE_SET:
        if fname not in present:
            errors.append(f"{bundle_name}: missing {fname}")

    artifacts_path = os.path.join(bundle_dir, "artifacts.yaml")
    if os.path.isfile(artifacts_path):
        data = read_yaml(artifacts_path)
        named = (data or {}).get("named") or {}
        for key, fname in named.items():
            fpath = os.path.join(bundle_dir, fname)
            if not os.path.isfile(fpath):
                errors.append(f"{bundle_name}/artifacts.yaml indexes {fname} but file is missing")

    quality_path = os.path.join(bundle_dir, "quality.yaml")
    if os.path.isfile(quality_path):
        content = read_text(quality_path)
        if require_quality_summary:
            if "quality_summary" not in content:
                errors.append(f"{bundle_name}/quality.yaml missing quality_summary")
            if "gate_results" not in content:
                errors.append(f"{bundle_name}/quality.yaml missing gate_results")

    report_path = os.path.join(bundle_dir, "calibration_report.md")
    if os.path.isfile(report_path):
        report = read_text(report_path)
        if "quality" not in report.lower() and "gate" not in report.lower():
            errors.append(
                f"{bundle_name}/calibration_report.md missing quality gate section"
            )

    for fname in SIX_FILE_SET:
        fpath = os.path.join(bundle_dir, fname)
        if not os.path.isfile(fpath):
            continue
        content = read_text(fpath)
        for needle in MACHINE_PATH_NEEDLES:
            if needle in content:
                errors.append(
                    f"{bundle_name}/{fname} contains machine-specific path: {needle!r}"
                )

    return errors


def main():
    errors = []

    errors += check_bundle("camera_calibrate_minimal", require_quality_summary=False)
    errors += check_bundle("camera_checkerboard_synthetic", require_quality_summary=True)
    errors += check_bundle("camera_aprilgrid_synthetic", require_quality_summary=True)

    for e in errors:
        print("[fail] " + e, file=sys.stderr)
    if errors:
        return 1

    print("[pass] e2e_camera_example_artifacts")
    return 0


if __name__ == "__main__":
    sys.exit(main())
