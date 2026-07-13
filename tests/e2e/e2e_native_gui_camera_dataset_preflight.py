#!/usr/bin/env python3
"""M7b: Camera dataset preflight GUI/source/doc checks.

Validates that:
  - the core preflight module exists, documents its formulas/thresholds, and
    labels orientation metrics as image-space proxies
  - the Camera workflow renders the Dataset Preflight section from loaded
    observations with an explicit unavailable state
  - the artifact bundle model/loader expose optional dataset preflight
    parsing with legacy tolerance
  - the Artifact Review camera panel renders the preflight summary and the
    advisory labeling
  - the bounded-height fix for stretching ScrollX tables is in place
  - legacy example bundles do not contain the M7b artifacts
  - docs describe the M7b diagnostics

No desktop runtime required. C++ compiled tests require MSCAL_WITH_GUI=ON
(desktop-dev preset) which is off in the headless CI presets.
"""

import os
import sys

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
WORKBENCH_DIR = os.path.join(REPO, "gui", "workbench")
CORE_DIR = os.path.join(REPO, "calibration", "camera_intrinsics")
M7B_DOC = os.path.join(
    REPO,
    "docs",
    "manual_validation",
    "runs",
    "m7b_single_camera_dataset_preflight_quality.md",
)


def read(path):
    return open(path, encoding="utf-8").read()


def test_core_module():
    errors = []
    hdr = os.path.join(CORE_DIR, "include", "mscal", "calibration",
                       "camera_intrinsics", "camera_dataset_preflight.hpp")
    src = os.path.join(CORE_DIR, "src", "camera_dataset_preflight.cpp")
    for path in (hdr, src):
        if not os.path.isfile(path):
            errors.append("missing " + os.path.relpath(path, REPO))
            return errors
    hdr_text = read(hdr)
    for needle in (
        "compute_camera_dataset_preflight",
        "make_camera_preflight_input",
        "IMAGE-SPACE PROXIES",
        "ADVISORY ONLY",
        "bbox_area_ratio",
        "detection_ratio",
        "redundancy_candidate",
        "readiness",
        "never feeds back",
    ):
        if needle not in hdr_text:
            errors.append("camera_dataset_preflight.hpp missing: " + needle)
    src_text = read(src)
    for needle in (
        "kMinDetectedViewsWarn",
        "kDetectionRatioInsufficient",
        "kCoveredCellsWarn",
        "kRedundantCentroidDistNorm",
        "kOrientationBinWidthDeg",
        "no views are removed or deselected",
        "does not replace or modify the",
    ):
        if needle not in src_text:
            errors.append("camera_dataset_preflight.cpp missing: " + needle)
    return errors


def test_sharpness_helper():
    errors = []
    hdr = os.path.join(REPO, "backends", "opencv_detectors", "include",
                       "mscal", "backend", "opencv_detectors",
                       "image_sharpness.hpp")
    if not os.path.isfile(hdr):
        errors.append("missing image_sharpness.hpp")
        return errors
    text = read(hdr)
    for needle in ("compute_image_sharpness", "Variance-of-Laplacian"):
        if needle not in text:
            errors.append("image_sharpness.hpp missing: " + needle)
    return errors


def test_workflow_panel():
    errors = []
    panel = os.path.join(WORKBENCH_DIR, "camera_preflight_panel.cpp")
    if not os.path.isfile(panel):
        errors.append("missing camera_preflight_panel.cpp")
        return errors
    src = read(panel)
    for needle in (
        "draw_camera_dataset_preflight_section",
        "Dataset Preflight",
        "Dataset diagnostics unavailable",
        "advisory only",
        "smoke_compute_dataset_preflight",
        "image-space proxies",
        "draw_badge",
        "draw_key_value",
    ):
        if needle not in src:
            errors.append("camera_preflight_panel.cpp missing: " + needle)
    data_source = read(os.path.join(WORKBENCH_DIR, "camera_data_source_panel.cpp"))
    if "draw_camera_dataset_preflight_section" not in data_source:
        errors.append("camera_data_source_panel.cpp does not draw the "
                      "dataset preflight section")
    coverage_idx = data_source.find("draw_camera_coverage_section(obs")
    preflight_idx = data_source.find("draw_camera_dataset_preflight_section(obs")
    if coverage_idx == -1 or (preflight_idx != -1 and
                              preflight_idx < coverage_idx):
        errors.append("coverage guidance must remain and precede the "
                      "preflight section")
    return errors


def test_bundle_model_and_loader():
    errors = []
    model = read(os.path.join(WORKBENCH_DIR, "artifact_bundle_model.hpp"))
    for needle in (
        "CameraDatasetPreflightSummary",
        "dataset_preflight",
        "detection_ratio",
        "covered_cell_count",
        "orientation_bin_count",
        "redundancy_candidate_count",
        "findings",
        "readiness",
    ):
        if needle not in model:
            errors.append("artifact_bundle_model.hpp missing: " + needle)
    loader = read(os.path.join(WORKBENCH_DIR, "artifact_bundle_loader.cpp"))
    for needle in (
        "parse_dataset_preflight",
        "dataset_quality_summary.yaml",
        "dataset_view_quality.csv",
    ):
        if needle not in loader:
            errors.append("artifact_bundle_loader.cpp missing: " + needle)
    return errors


def test_artifact_review_panel():
    errors = []
    panel = read(os.path.join(WORKBENCH_DIR, "camera_panel.cpp"))
    for needle in (
        "draw_dataset_preflight_section",
        "Dataset preflight",
        "Dataset diagnostics unavailable",
        "advisory only; not a quality gate",
        "no frames were removed",
        "bounded_table_height",
    ):
        if needle not in panel:
            errors.append("camera_panel.cpp missing: " + needle)
    ui = read(os.path.join(WORKBENCH_DIR, "ui_util.hpp"))
    if "bounded_table_height" not in ui:
        errors.append("ui_util.hpp missing bounded_table_height")
    return errors


def test_legacy_bundles_have_no_m7b_artifacts():
    errors = []
    for bundle in (
        "camera_calibrate_minimal",
        "camera_checkerboard_synthetic",
        "camera_aprilgrid_synthetic",
    ):
        bundle_dir = os.path.join(REPO, "examples", "artifacts", bundle)
        if not os.path.isdir(bundle_dir):
            errors.append("missing example bundle: " + bundle)
            continue
        for fname in ("dataset_quality_summary.yaml",
                      "dataset_view_quality.csv"):
            if os.path.isfile(os.path.join(bundle_dir, fname)):
                errors.append(
                    bundle + " unexpectedly contains M7b artifact " + fname +
                    " (legacy compatibility fixture)")
    return errors


def test_docs():
    errors = []
    if not os.path.isfile(M7B_DOC):
        errors.append("missing m7b_single_camera_dataset_preflight_quality.md")
        return errors
    doc = read(M7B_DOC)
    for needle in (
        "M7b",
        "dataset_quality_summary.yaml",
        "dataset_view_quality.csv",
        "bbox_area_ratio",
        "median",
        "advisory",
        "image-space prox",
        "system-deps",
        "Xvfb",
    ):
        if needle not in doc:
            errors.append(
                "m7b_single_camera_dataset_preflight_quality.md missing: "
                + needle)
    return errors


def main():
    errors = []
    errors.extend(test_core_module())
    errors.extend(test_sharpness_helper())
    errors.extend(test_workflow_panel())
    errors.extend(test_bundle_model_and_loader())
    errors.extend(test_artifact_review_panel())
    errors.extend(test_legacy_bundles_have_no_m7b_artifacts())
    errors.extend(test_docs())

    if errors:
        for e in errors:
            print("[fail] " + e, file=sys.stderr)
        return 1

    print("[pass] e2e_native_gui_camera_dataset_preflight")
    return 0


if __name__ == "__main__":
    sys.exit(main())
