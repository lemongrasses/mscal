#!/usr/bin/env python3
"""M7a: Camera calibration quality diagnostics GUI/source/doc checks.

Validates that:
  - the diagnostics model struct exposes aggregate and worst-view fields
  - the bundle loader parses optional quality_summary.yaml and tolerates its
    absence (legacy bundles) and malformed content
  - camera_panel.cpp renders the quality diagnostics section with an explicit
    "unavailable" state and an informational-only outlier label
  - legacy example bundles do not contain the M7a artifacts (they remain the
    backward-compatibility fixtures)
  - docs describe the M7a diagnostics

No desktop runtime required. C++ compiled tests require MSCAL_WITH_GUI=ON
(desktop-dev preset) which is off in the headless CI presets.
"""

import os
import sys

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
WORKBENCH_DIR = os.path.join(REPO, "gui", "workbench")
NATIVE_DOC = os.path.join(REPO, "docs", "native_gui_workbench.md")
M7A_DOC = os.path.join(
    REPO,
    "docs",
    "manual_validation",
    "runs",
    "m7a_single_camera_quality_diagnostics.md",
)


def read(path):
    return open(path, encoding="utf-8").read()


def test_model_structs():
    """CameraQualityDiagnosticsSummary must expose aggregates + worst views."""
    errors = []
    model_hdr = os.path.join(WORKBENCH_DIR, "artifact_bundle_model.hpp")
    if not os.path.isfile(model_hdr):
        errors.append("missing artifact_bundle_model.hpp")
        return errors
    src = read(model_hdr)
    for needle in (
        "CameraQualityDiagnosticsSummary",
        "CameraQualityDiagnosticsView",
        "quality_diagnostics",
        "total_observation_count",
        "median_view_rmse_px",
        "p95_view_rmse_px",
        "max_view_rmse_px",
        "outlier_method",
        "outlier_candidate_count",
        "worst_views",
        "worst_rank",
    ):
        if needle not in src:
            errors.append("artifact_bundle_model.hpp missing: " + needle)
    return errors


def test_loader_parsing():
    """Loader must parse quality_summary.yaml as an optional artifact."""
    errors = []
    loader = os.path.join(WORKBENCH_DIR, "artifact_bundle_loader.cpp")
    if not os.path.isfile(loader):
        errors.append("missing artifact_bundle_loader.cpp")
        return errors
    src = read(loader)
    for needle in (
        "parse_quality_diagnostics",
        "quality_summary.yaml",
        "view_quality.csv",
        "outlier_candidates",
        "worst_views",
        "worst_rank",
        "candidate_count",
    ):
        if needle not in src:
            errors.append("artifact_bundle_loader.cpp missing: " + needle)
    # Optional-file registration: legacy bundles must not error on absence.
    if "kCameraOptionalFiles" not in src:
        errors.append("artifact_bundle_loader.cpp missing kCameraOptionalFiles")
    return errors


def test_panel_display():
    """camera_panel.cpp must render diagnostics + explicit unavailable state."""
    errors = []
    panel = os.path.join(WORKBENCH_DIR, "camera_panel.cpp")
    if not os.path.isfile(panel):
        errors.append("missing camera_panel.cpp")
        return errors
    src = read(panel)
    for needle in (
        "draw_quality_diagnostics_section",
        "Quality diagnostics",
        "Quality diagnostics unavailable",
        "calibrated_view_count",
        "median_view_rmse_px",
        "p95_view_rmse_px",
        "max_view_rmse_px",
        "outlier_candidate_count",
        "informational only",
        "Worst views by per-view RMS",
        "quality_diag_worst_views",
        "draw_value_ellipsized",
    ):
        if needle not in src:
            errors.append("camera_panel.cpp missing: " + needle)
    return errors


def test_legacy_bundles_have_no_m7a_artifacts():
    """Committed example bundles stay legacy: no M7a files, and loaders must
    keep working with them (covered by unit_artifact_bundle_loader)."""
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
        for fname in ("quality_summary.yaml", "view_quality.csv"):
            if os.path.isfile(os.path.join(bundle_dir, fname)):
                errors.append(
                    bundle + " unexpectedly contains M7a artifact " + fname +
                    " (legacy compatibility fixture)")
    return errors


def test_core_diagnostics_sources():
    """Core diagnostics module must exist with the documented outlier rule."""
    errors = []
    hdr = os.path.join(
        REPO, "calibration", "camera_intrinsics", "include", "mscal",
        "calibration", "camera_intrinsics", "camera_quality_diagnostics.hpp")
    src = os.path.join(REPO, "calibration", "camera_intrinsics", "src",
                       "camera_quality_diagnostics.cpp")
    for path in (hdr, src):
        if not os.path.isfile(path):
            errors.append("missing " + os.path.relpath(path, REPO))
            return errors
    hdr_text = read(hdr)
    for needle in (
        "compute_camera_quality_diagnostics",
        "worst_views_by_rmse",
        "median_mad_z3",
        "never removed",
    ):
        if needle not in hdr_text:
            errors.append("camera_quality_diagnostics.hpp missing: " + needle)
    src_text = read(src)
    for needle in ("kMadScale", "1.4826", "no views are removed"):
        if needle not in src_text:
            errors.append("camera_quality_diagnostics.cpp missing: " + needle)
    return errors


def test_docs():
    errors = []
    if not os.path.isfile(NATIVE_DOC):
        errors.append("missing native_gui_workbench.md")
    else:
        doc = read(NATIVE_DOC)
        for needle in (
            "M7a",
            "quality_summary.yaml",
            "view_quality.csv",
            "Quality diagnostics unavailable",
            "informational only",
        ):
            if needle not in doc:
                errors.append("native_gui_workbench.md missing: " + needle)

    if not os.path.isfile(M7A_DOC):
        errors.append("missing m7a_single_camera_quality_diagnostics.md")
    else:
        doc = read(M7A_DOC)
        for needle in (
            "M7a",
            "quality_summary.yaml",
            "view_quality.csv",
            "median_mad_z3",
            "system-deps",
        ):
            if needle not in doc:
                errors.append(
                    "m7a_single_camera_quality_diagnostics.md missing: " + needle)
    return errors


def main():
    errors = []
    errors.extend(test_model_structs())
    errors.extend(test_loader_parsing())
    errors.extend(test_panel_display())
    errors.extend(test_legacy_bundles_have_no_m7a_artifacts())
    errors.extend(test_core_diagnostics_sources())
    errors.extend(test_docs())

    if errors:
        for e in errors:
            print("[fail] " + e, file=sys.stderr)
        return 1

    print("[pass] e2e_native_gui_camera_quality_diagnostics")
    return 0


if __name__ == "__main__":
    sys.exit(main())
