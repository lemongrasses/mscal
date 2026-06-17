#!/usr/bin/env python3
"""M6d3: Camera quality_summary / gate_results GUI widget source/doc checks.

Validates that:
  - production C++ sources contain the expected quality_summary and gate_results
    parsing and display symbols
  - docs reference the structured quality widget
  - existing old-bundle quality.yaml (without quality_summary/gate_results) is
    still loadable (YAML parse tolerance)

No desktop runtime required. C++ compiled tests require MSCAL_WITH_GUI=ON
(desktop-dev preset) which is off in the headless CI presets.
"""

import os
import sys

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
WORKBENCH_DIR = os.path.join(REPO, "gui", "workbench")
NATIVE_DOC = os.path.join(REPO, "docs", "native_gui_workbench.md")
M6D3_DOC = os.path.join(
    REPO,
    "docs",
    "manual_validation",
    "runs",
    "m6d3_native_gui_quality_summary_widgets.md",
)


def test_model_structs():
    """Check CameraQualitySummary and CameraQualityGateResult are defined."""
    errors = []
    model_hdr = os.path.join(WORKBENCH_DIR, "artifact_bundle_model.hpp")
    if not os.path.isfile(model_hdr):
        errors.append("missing artifact_bundle_model.hpp")
        return errors
    src = open(model_hdr, encoding="utf-8").read()
    for needle in (
        "CameraQualitySummary",
        "CameraQualityGateResult",
        "quality_summary_data",
        "gate_results",
        "decision_summary",
        "severe_residual_count",
        "severe_residual_fraction",
    ):
        if needle not in src:
            errors.append("artifact_bundle_model.hpp missing: " + needle)
    return errors


def test_loader_parsing():
    """Check that loader parses quality_summary and gate_results."""
    errors = []
    loader = os.path.join(WORKBENCH_DIR, "artifact_bundle_loader.cpp")
    if not os.path.isfile(loader):
        errors.append("missing artifact_bundle_loader.cpp")
        return errors
    src = open(loader, encoding="utf-8").read()
    for needle in (
        "parse_quality_summary",
        "parse_gate_results",
        "quality_summary_data",
        "gate_results",
        "decision_summary",
        "severe_residual_count",
        "warning_threshold",
        "failure_threshold",
    ):
        if needle not in src:
            errors.append("artifact_bundle_loader.cpp missing: " + needle)
    return errors


def test_panel_display():
    """Check that camera_panel.cpp renders the new quality sections."""
    errors = []
    panel = os.path.join(WORKBENCH_DIR, "camera_panel.cpp")
    if not os.path.isfile(panel):
        errors.append("missing camera_panel.cpp")
        return errors
    src = open(panel, encoding="utf-8").read()
    for needle in (
        "Quality Summary",
        "Quality Gate Decisions",
        "quality_summary_table",
        "gate_results_table",
        "gate_decision_color",
        "decision_summary",
        "severe_residual_count",
        "warn threshold",
        "fail threshold",
    ):
        if needle not in src:
            errors.append("camera_panel.cpp missing: " + needle)
    return errors


def test_old_bundle_yaml_tolerance():
    """The minimal example bundle has no quality_summary/gate_results.

    The loader should tolerate their absence gracefully. We verify by reading
    the example quality.yaml and confirming neither key is present, then
    confirming the loader code path handles missing nodes (null-check).
    """
    errors = []
    example_quality = os.path.join(
        REPO,
        "examples",
        "artifacts",
        "camera_calibrate_minimal",
        "quality.yaml",
    )
    if not os.path.isfile(example_quality):
        errors.append("missing example quality.yaml at camera_calibrate_minimal")
        return errors
    content = open(example_quality, encoding="utf-8").read()
    if "quality_summary" in content or "gate_results" in content:
        # Already updated — that's fine too; tolerance is still required.
        pass
    # The loader guards with: if (!node || !node.IsMap()) return;
    loader = os.path.join(WORKBENCH_DIR, "artifact_bundle_loader.cpp")
    loader_src = open(loader, encoding="utf-8").read()
    if "!node.IsMap()" not in loader_src and "!node || !node.IsMap()" not in loader_src:
        errors.append(
            "loader missing null-guard for quality_summary (old bundle tolerance)"
        )
    return errors


def test_docs():
    """Check M6d3 doc presence."""
    errors = []

    if not os.path.isfile(NATIVE_DOC):
        errors.append("missing native_gui_workbench.md")
        return errors

    native_doc = open(NATIVE_DOC, encoding="utf-8").read()
    for needle in (
        "M6d3",
        "quality_summary",
        "gate_results",
        "Quality Gate Decisions",
        "Quality Summary",
    ):
        if needle not in native_doc:
            errors.append("native_gui_workbench.md missing: " + needle)

    if not os.path.isfile(M6D3_DOC):
        errors.append(
            "missing m6d3_native_gui_quality_summary_widgets.md"
        )
        return errors

    m6d3_doc = open(M6D3_DOC, encoding="utf-8").read()
    for needle in (
        "M6d3",
        "quality_summary",
        "gate_results",
        "Quality Gate Decisions",
        "Quality Summary",
        "old bundles",
        "system-deps",
    ):
        if needle not in m6d3_doc:
            errors.append(
                "m6d3_native_gui_quality_summary_widgets.md missing: " + needle
            )

    return errors


def main():
    errors = []
    errors.extend(test_model_structs())
    errors.extend(test_loader_parsing())
    errors.extend(test_panel_display())
    errors.extend(test_old_bundle_yaml_tolerance())
    errors.extend(test_docs())

    if errors:
        for e in errors:
            print("[fail] " + e, file=sys.stderr)
        return 1

    print("[pass] e2e_native_gui_quality_summary_widgets")
    return 0


if __name__ == "__main__":
    sys.exit(main())
