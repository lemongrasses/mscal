#!/usr/bin/env python3
"""Smoke test for M5f–M5n native GUI workbench (no display)."""

import os
import sys


REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))

GUI_APP_DIR = os.path.join(REPO, "apps", "mscal_gui")
WORKBENCH_DIR = os.path.join(REPO, "gui", "workbench")
NATIVE_DOC = os.path.join(REPO, "docs", "native_gui_workbench.md")
OVERLAY_DESIGN_DOC = os.path.join(
    REPO, "docs", "native_gui_camera_overlay_design.md"
)
SESSION_DESIGN_DOC = os.path.join(
    REPO, "docs", "native_gui_session_file_design.md"
)
SIGNOFF_DOC = os.path.join(
    REPO, "docs", "manual_validation", "camera_phase1_gui_signoff.md"
)
EXAMPLE_SESSION = os.path.join(
    REPO, "examples", "sessions", "camera_review_minimal.mscal-session.yaml"
)
RESIDUAL_DESIGN_DOC = os.path.join(
    REPO, "docs", "native_gui_residual_overlay_design.md"
)
VIEWER_DOC = os.path.join(REPO, "docs", "gui_artifact_viewer.md")
ROOT_CMAKE = os.path.join(REPO, "CMakeLists.txt")
GUI_CMAKE = os.path.join(REPO, "apps", "mscal_gui", "CMakeLists.txt")
WORKBENCH_CMAKE = os.path.join(WORKBENCH_DIR, "CMakeLists.txt")


def read(path):
    with open(path, encoding="utf-8") as f:
        return f.read()


def main():
    errors = []

    for path in (
        os.path.join(GUI_APP_DIR, "main.cpp"),
        os.path.join(GUI_APP_DIR, "CMakeLists.txt"),
        os.path.join(WORKBENCH_DIR, "workbench_shell.cpp"),
        os.path.join(WORKBENCH_DIR, "workbench_shell.hpp"),
        os.path.join(WORKBENCH_DIR, "artifact_bundle_model.hpp"),
        os.path.join(WORKBENCH_DIR, "artifact_bundle_loader.hpp"),
        os.path.join(WORKBENCH_DIR, "artifact_bundle_loader.cpp"),
        os.path.join(WORKBENCH_DIR, "camera_panel.hpp"),
        os.path.join(WORKBENCH_DIR, "camera_panel.cpp"),
        os.path.join(WORKBENCH_DIR, "camera_view_table.hpp"),
        os.path.join(WORKBENCH_DIR, "camera_view_table.cpp"),
        os.path.join(WORKBENCH_DIR, "imu_panel.hpp"),
        os.path.join(WORKBENCH_DIR, "imu_panel.cpp"),
        os.path.join(WORKBENCH_DIR, "allan_plot.hpp"),
        os.path.join(WORKBENCH_DIR, "allan_plot.cpp"),
        os.path.join(WORKBENCH_DIR, "ui_util.hpp"),
        os.path.join(WORKBENCH_DIR, "artifact_load_ux.hpp"),
        os.path.join(WORKBENCH_DIR, "artifact_load_ux.cpp"),
        os.path.join(WORKBENCH_DIR, "camera_overlay_model.hpp"),
        os.path.join(WORKBENCH_DIR, "camera_target_observations_loader.hpp"),
        os.path.join(WORKBENCH_DIR, "camera_target_observations_loader.cpp"),
        os.path.join(WORKBENCH_DIR, "camera_image_loader.hpp"),
        os.path.join(WORKBENCH_DIR, "camera_image_loader.cpp"),
        os.path.join(WORKBENCH_DIR, "camera_image_texture.hpp"),
        os.path.join(WORKBENCH_DIR, "camera_image_texture.cpp"),
        os.path.join(WORKBENCH_DIR, "camera_overlay_draw.hpp"),
        os.path.join(WORKBENCH_DIR, "camera_overlay_draw.cpp"),
        os.path.join(WORKBENCH_DIR, "camera_overlay_association.hpp"),
        os.path.join(WORKBENCH_DIR, "camera_overlay_association.cpp"),
        os.path.join(WORKBENCH_DIR, "camera_overlay_consistency.hpp"),
        os.path.join(WORKBENCH_DIR, "camera_overlay_consistency.cpp"),
        os.path.join(WORKBENCH_DIR, "camera_residual_overlay_model.hpp"),
        os.path.join(WORKBENCH_DIR, "camera_residual_artifact_loader.hpp"),
        os.path.join(WORKBENCH_DIR, "camera_residual_artifact_loader.cpp"),
        os.path.join(WORKBENCH_DIR, "camera_residual_association.hpp"),
        os.path.join(WORKBENCH_DIR, "camera_residual_association.cpp"),
        os.path.join(WORKBENCH_DIR, "artifact_residual_discovery.hpp"),
        os.path.join(WORKBENCH_DIR, "artifact_residual_discovery.cpp"),
        os.path.join(WORKBENCH_DIR, "camera_calibration_report_loader.hpp"),
        os.path.join(WORKBENCH_DIR, "camera_calibration_report_loader.cpp"),
        os.path.join(WORKBENCH_DIR, "camera_calibration_report_discovery.hpp"),
        os.path.join(WORKBENCH_DIR, "camera_calibration_report_discovery.cpp"),
        os.path.join(WORKBENCH_DIR, "camera_overlay_session_status.hpp"),
        os.path.join(WORKBENCH_DIR, "camera_overlay_session_status.cpp"),
        os.path.join(
            REPO,
            "examples/artifacts/camera_residuals_minimal",
            "reprojection_residuals.yaml",
        ),
        os.path.join(
            REPO,
            "examples/artifacts/camera_report_minimal",
            "calibration_report.md",
        ),
        os.path.join(WORKBENCH_DIR, "workbench_status.hpp"),
        RESIDUAL_DESIGN_DOC,
        os.path.join(
            REPO,
            "examples/artifacts/camera_target_observations_minimal",
            "target_observations.yaml",
        ),
        os.path.join(
            REPO,
            "examples/artifacts/camera_overlay_minimal/images",
            "frame_a.png",
        ),
        os.path.join(
            REPO,
            "examples/artifacts/camera_overlay_minimal/images",
            "frame_b_worst.png",
        ),
        os.path.join(
            REPO,
            "examples/artifacts/camera_overlay_minimal/images",
            "frame_c_elevated.png",
        ),
        os.path.join(WORKBENCH_DIR, "CMakeLists.txt"),
        NATIVE_DOC,
        OVERLAY_DESIGN_DOC,
        SESSION_DESIGN_DOC,
        EXAMPLE_SESSION,
        os.path.join(WORKBENCH_DIR, "session_file_model.hpp"),
        os.path.join(WORKBENCH_DIR, "session_file_loader.hpp"),
        os.path.join(WORKBENCH_DIR, "session_file_loader.cpp"),
        os.path.join(WORKBENCH_DIR, "session_file_writer.hpp"),
        os.path.join(WORKBENCH_DIR, "session_file_writer.cpp"),
    ):
        if not os.path.isfile(path):
            errors.append("missing: " + path)

    main_src = read(os.path.join(GUI_APP_DIR, "main.cpp"))
    shell_src = read(os.path.join(WORKBENCH_DIR, "workbench_shell.cpp"))
    load_ux_src = read(os.path.join(WORKBENCH_DIR, "artifact_load_ux.cpp"))
    loader_src = read(os.path.join(WORKBENCH_DIR, "artifact_bundle_loader.cpp"))
    model_src = read(os.path.join(WORKBENCH_DIR, "artifact_bundle_model.hpp"))
    camera_src = read(os.path.join(WORKBENCH_DIR, "camera_panel.cpp"))
    camera_table_src = read(os.path.join(WORKBENCH_DIR, "camera_view_table.cpp"))
    imu_src = read(os.path.join(WORKBENCH_DIR, "imu_panel.cpp"))
    allan_src = read(os.path.join(WORKBENCH_DIR, "allan_plot.cpp"))
    ui_src = read(os.path.join(WORKBENCH_DIR, "ui_util.cpp"))
    native_doc = read(NATIVE_DOC)
    viewer_doc = read(VIEWER_DOC)
    root_cmake = read(ROOT_CMAKE)
    gui_cmake = read(GUI_CMAKE)
    wb_cmake = read(WORKBENCH_CMAKE)

    for needle in (
        "mscal Workbench",
        "workbench::render_frame",
        "workbench::initialize",
    ):
        if needle not in main_src:
            errors.append("main.cpp missing: " + needle)

    # M6j7: the M5f "View" menu placeholders ("Sessions / Artifacts",
    # "Welcome / Artifact Summary") were removed with the menu itself.
    for needle in (
        "Artifact directory path",
        "load_artifact_bundle_summary",
        "draw_camera_artifact_panel",
        "draw_imu_artifact_panel",
        "Open Artifact Directory",
        "Load camera sample",
        "Load IMU sample",
        "Recent artifact directories",
        # M6j6: manual-only Browse placeholder replaced by the native path
        # picker row (draw_path_picker_row) and an artifacts.yaml dialog.
        "draw_path_picker_row",
        "Open artifacts.yaml",
        "kMaxSessionRecentPaths",
        "Resolved path:",
        "Load status: failed",
        "Expected bundle contents:",
    ):
        if needle not in shell_src and needle not in load_ux_src:
            errors.append("workbench load UX missing: " + needle)

    for needle in (
        "solver_name",
        "distortion_coefficients",
        "CameraReprojectionViewSummary",
        "top_views_by_max_error",
        "ImuAxisNoiseCoeffs",
        "adev_nan_count",
    ):
        if needle not in model_src:
            errors.append("artifact_bundle_model.hpp missing: " + needle)

    for needle in (
        "parse_reprojection_views",
        "reprojection_metrics",
        "summarize_allan_curve_csv",
        "adev_nan_count",
    ):
        if needle not in loader_src:
            errors.append("artifact_bundle_loader.cpp missing: " + needle)

    for needle in (
        "allan_curve.csv",
        "allan_noise_summary.csv",
    ):
        if needle not in loader_src:
            errors.append("loader missing CSV ref: " + needle)

    for needle in (
        "Camera calibration result",
        "Intrinsics",
        "Quality summary",
        "Reprojection metrics",
        "Top reprojection views",
        "Reprojection views",
        "Frame path contains",
        "max_error_px >=",
        "rmse_px >=",
        "pose_ok=false only",
        "Showing",
        "ImGuiTableFlags_Sortable",
        "visual-only",
        "Image overlay",
        "Target observations path",
        "Load target observations",
        "Observation frames",
        "Corner preview",
        "Association preview",
        "Image directory path",
        "Load selected image",
        "resolved image path",
        "Load sample overlay images",
        "Show detected corners",
        "Show corner IDs",
        "Marker radius",
        "drawn corner count",
        "draw_camera_corner_overlay",
        "GetWindowDrawList",
        "Use selected view for overlay",
        "Selected reprojection view",
        "Association status",
        "Select a view, then use it in Image overlay",
        "Use selected view and load image",
        "Overlay consistency",
        "selected reprojection frame_path",
        "selected observation frame_path",
        "loaded image path",
        "Cyan circles",
        "Residual overlay",
        "Residual artifact path",
        "Load residual artifact",
        "Load residual sample",
        "Residual corners",
        "residual_norm_px",
        "Residual artifact: auto-loaded",
        "Residual artifact: not found in bundle",
        "Residual artifact: load failed",
        "Residual artifact: manually loaded",
        "autoload_camera_residuals_for_bundle",
        "find_residual_artifact_path_for_bundle",
        "Calibration report",
        "Load calibration report",
        "report headings",
        "scrollable text preview",
        "calibration_report.md",
        "autoload_camera_calibration_report_for_bundle",
        "find_calibration_report_path_for_bundle",
        "load_camera_calibration_report",
        "Calibration report: auto-loaded",
        "Calibration report: not found in bundle",
        "Overlay session",
        "Load sample overlay session",
        "Current readiness",
        "compute_camera_overlay_session_status",
        "camera_overlay_session_next_action",
        "workbench_load_artifact_directory",
        "Select a reprojection view to inspect residual corners",
        "Show residual overlay",
        "Show projected points",
        "Show residual vectors",
        "Vector scale",
        "Warning threshold",
        "Severe threshold",
        "observed -> projected",
        "draw_camera_residual_overlay",
        "residual artifact loaded",
        "matched residual view",
        "match_reprojection_view_to_residual_view",
    ):
        if needle not in camera_src:
            errors.append("camera_panel.cpp missing: " + needle)

    overlay_draw_src = read(
        os.path.join(WORKBENCH_DIR, "camera_overlay_draw.cpp")
    )
    for needle in (
        "draw_camera_residual_overlay",
        "classify_residual_severity",
        "CameraResidualOverlayRenderOptions",
    ):
        if needle not in overlay_draw_src:
            errors.append("camera_overlay_draw.cpp missing: " + needle)

    residual_design = read(RESIDUAL_DESIGN_DOC)
    for needle in (
        "per-corner residual",
        "observed_x",
        "projected_x",
        "residual_norm_px",
        "mscal.camera_reprojection_residuals.v1",
        "Backward compatibility",
        "M5v",
        "M5w",
        "load",
        "draw",
        "observed → projected",  # design doc (Markdown) keeps the arrow
    ):
        if needle not in residual_design:
            errors.append("residual design doc missing: " + needle)

    residual_loader_src = read(
        os.path.join(WORKBENCH_DIR, "camera_residual_artifact_loader.cpp")
    )
    if "load_camera_reprojection_residuals" not in residual_loader_src:
        errors.append("residual loader missing function")
    if "mscal.camera_reprojection_residuals.v1" not in residual_loader_src:
        errors.append("residual loader missing schema check")

    residual_model = read(
        os.path.join(WORKBENCH_DIR, "camera_residual_overlay_model.hpp")
    )
    for needle in (
        "CameraCornerResidual",
        "CameraViewResiduals",
        "residual_norm_px",
    ):
        if needle not in residual_model:
            errors.append("camera_residual_overlay_model.hpp missing: " + needle)

    consistency_src = read(
        os.path.join(WORKBENCH_DIR, "camera_overlay_consistency.cpp")
    )
    if "compute_overlay_consistency" not in consistency_src:
        errors.append("camera_overlay_consistency.cpp missing compute function")
    if "reprojection view vs observation" not in consistency_src:
        errors.append("consistency mismatch text missing")

    assoc_src = read(
        os.path.join(WORKBENCH_DIR, "camera_overlay_association.cpp")
    )
    for needle in (
        "CameraOverlayAssociationKind",
        "FramePath",
        "FrameIndex",
        "timestamp_ns",
        "match_reprojection_view_to_observation",
        "basename",
    ):
        if needle not in assoc_src:
            errors.append("camera_overlay_association.cpp missing: " + needle)

    overlay_draw_src = read(
        os.path.join(WORKBENCH_DIR, "camera_overlay_draw.cpp")
    )
    for needle in (
        "map_image_pixel_to_display",
        "image_display_size",
        "skipped_out_of_bounds",
    ):
        if needle not in overlay_draw_src:
            errors.append("camera_overlay_draw.cpp missing: " + needle)

    image_loader_src = read(
        os.path.join(WORKBENCH_DIR, "camera_image_loader.cpp")
    )
    for needle in (
        "resolve_camera_image_path",
        "match_kind",
        "basename",
    ):
        if needle not in image_loader_src:
            errors.append("camera_image_loader.cpp missing: " + needle)

    target_obs_loader = read(
        os.path.join(WORKBENCH_DIR, "camera_target_observations_loader.cpp")
    )
    if "load_camera_target_observations" not in target_obs_loader:
        errors.append("target observations loader missing function")

    overlay_model_src = read(
        os.path.join(WORKBENCH_DIR, "camera_overlay_model.hpp")
    )
    overlay_design = read(OVERLAY_DESIGN_DOC)
    for needle in (
        "CameraCornerObservation",
        "CameraObservationFrame",
        "CameraTargetObservations",
    ):
        if needle not in overlay_model_src:
            errors.append("camera_overlay_model.hpp missing: " + needle)
    for needle in (
        "target_observations.yaml",
        "image directory",
        "frame_path",
        "corner overlay",
        "Implementation phases",
        "M5n",
        "M5o",
        "M5p",
        "M5q",
        "M5r",
        "OpenCV",
        "detected",
        "reprojection",
        "one-click",
    ):
        if needle not in overlay_design:
            errors.append("overlay design doc missing: " + needle)

    for needle in (
        "filtered_view_indices",
        "sort_view_indices",
        "reprojection_view_row_highlight",
    ):
        if needle not in camera_table_src:
            errors.append("camera_view_table.cpp missing: " + needle)

    for needle in (
        "IMU calibration result",
        "Noise coefficients",
        "IMU quality summary",
        "Dataset diagnostics",
        "Allan noise summary",
        "Allan curve preview",
        "Allan deviation plot",
        "ADEV column",
        "log-log plot",
        "ImPlot",
    ):
        if needle not in imu_src:
            errors.append("imu_panel.cpp missing: " + needle)

    for needle in (
        "list_allan_adev_columns",
        "find_allan_tau_column_index",
        "make_allan_plot_series",
        "tau_s",
        "cell_is_finite_positive_double",
    ):
        if needle not in allan_src:
            errors.append("allan_plot.cpp missing: " + needle)

    if "implot" not in wb_cmake.lower():
        errors.append("workbench CMake missing implot link")

    if "status_text_color" not in ui_src:
        errors.append("ui_util.cpp missing status_text_color")

    for needle in (
        "CameraCalibrate",
        "ImuCalibrate",
        "load_artifact_bundle_summary",
    ):
        if needle not in loader_src and needle not in model_src:
            errors.append("loader/model missing: " + needle)

    for name in (
        "reprojection_report.yaml",
        "reprojection_residuals.yaml",
        "calibration_report.md",
        "allan_curve.csv",
        "allan_noise_summary.csv",
        "diagnostics.yaml",
    ):
        if name not in loader_src:
            errors.append("loader missing file ref: " + name)

    if "kCameraOptionalFiles" not in loader_src:
        errors.append("loader missing optional camera files list")

    if "yaml-cpp" not in wb_cmake:
        errors.append("workbench CMake missing yaml-cpp")
    if "camera_panel.cpp" not in wb_cmake:
        errors.append("workbench CMake missing camera_panel.cpp")
    if "camera_image_loader.cpp" not in wb_cmake:
        errors.append("workbench CMake missing camera_image_loader.cpp")
    if "opencv" not in wb_cmake.lower():
        errors.append("workbench CMake missing OpenCV link for image loader")
    if "imu_panel.cpp" not in wb_cmake:
        errors.append("workbench CMake missing imu_panel.cpp")

    if "camera_calibrate_minimal" not in native_doc:
        errors.append("native doc missing camera sample path")
    if "imu_calibrate_minimal" not in native_doc:
        errors.append("native doc missing imu sample path")
    if "read-only" not in native_doc.lower():
        errors.append("native doc missing read-only note")
    if "camera artifact result panel" not in native_doc.lower():
        errors.append("native doc missing camera result panel")
    if "reprojection view table" not in native_doc.lower():
        errors.append("native doc missing reprojection view table")
    if "recent" not in native_doc.lower() and "sample" not in native_doc.lower():
        errors.append("native doc missing load UX (recent/sample)")
    if "overlay" not in native_doc.lower():
        errors.append("native doc missing camera overlay note")
    if "target_observations" not in native_doc.lower():
        errors.append("native doc missing target_observations loader note")
    if "m5o" not in native_doc.lower() and "image preview" not in native_doc.lower():
        errors.append("native doc missing M5o image preview note")
    if "camera_overlay_minimal" not in native_doc:
        errors.append("native doc missing camera_overlay_minimal sample path")
    if "m5p" not in native_doc.lower() and "detected corner" not in native_doc.lower():
        errors.append("native doc missing M5p corner overlay note")
    if "m5q" not in native_doc.lower() and "reprojection view" not in native_doc.lower():
        errors.append("native doc missing M5q reprojection sync note")
    if "m5r" not in native_doc.lower() and "one-click" not in native_doc.lower():
        errors.append("native doc missing M5r overlay polish note")
    if "m5s" not in native_doc.lower() and "residual overlay" not in native_doc.lower():
        errors.append("native doc missing M5s residual overlay design note")
    if "m5v" not in native_doc.lower() and "reprojection_residuals" not in native_doc.lower():
        errors.append("native doc missing M5v residual artifact loader note")
    if "m5w" not in native_doc.lower() and "residual vector" not in native_doc.lower():
        errors.append("native doc missing M5w residual vector overlay note")
    if "auto-load" not in native_doc.lower():
        errors.append("native doc missing residual auto-load note")
    if "overlay session" not in native_doc.lower():
        errors.append("native doc missing overlay session UX note")
    if "camera_residuals_minimal" not in native_doc:
        errors.append("native doc missing camera_residuals_minimal sample path")
    if "camera_overlay_draw.cpp" not in wb_cmake:
        errors.append("workbench CMake missing camera_overlay_draw.cpp")
    if "camera_overlay_association.cpp" not in wb_cmake:
        errors.append("workbench CMake missing camera_overlay_association.cpp")
    if "camera_overlay_consistency.cpp" not in wb_cmake:
        errors.append("workbench CMake missing camera_overlay_consistency.cpp")
    if "camera_residual_artifact_loader.cpp" not in wb_cmake:
        errors.append("workbench CMake missing camera_residual_artifact_loader.cpp")
    if "camera_residual_association.cpp" not in wb_cmake:
        errors.append("workbench CMake missing camera_residual_association.cpp")
    if "artifact_residual_discovery.cpp" not in wb_cmake:
        errors.append("workbench CMake missing artifact_residual_discovery.cpp")
    if "camera_overlay_session_status.cpp" not in wb_cmake:
        errors.append("workbench CMake missing camera_overlay_session_status.cpp")

    discovery_src = read(
        os.path.join(WORKBENCH_DIR, "artifact_residual_discovery.cpp")
    )
    for needle in (
        "find_residual_artifact_path_for_bundle",
        "ArtifactIndex",
        "DirectoryFallback",
        "reprojection_residuals",
    ):
        if needle not in discovery_src:
            errors.append("artifact_residual_discovery.cpp missing: " + needle)

    shell_src = read(os.path.join(WORKBENCH_DIR, "workbench_shell.cpp"))
    if "autoload_camera_residuals_for_bundle" not in shell_src:
        errors.append("workbench_shell missing autoload_camera_residuals_for_bundle")
    if "autoload_camera_calibration_report_for_bundle" not in shell_src:
        errors.append(
            "workbench_shell missing autoload_camera_calibration_report_for_bundle"
        )

    report_discovery_src = read(
        os.path.join(WORKBENCH_DIR, "camera_calibration_report_discovery.cpp")
    )
    for needle in (
        "find_calibration_report_path_for_bundle",
        "ArtifactIndex",
        "DirectoryFallback",
        "calibration_report",
    ):
        if needle not in report_discovery_src:
            errors.append(
                "camera_calibration_report_discovery.cpp missing: " + needle
            )

    report_loader_src = read(
        os.path.join(WORKBENCH_DIR, "camera_calibration_report_loader.cpp")
    )
    if "load_camera_calibration_report" not in report_loader_src:
        errors.append("report loader missing function")

    if "camera_calibration_report_discovery.cpp" not in wb_cmake:
        errors.append("workbench CMake missing camera_calibration_report_discovery.cpp")
    if "camera_calibration_report_loader.cpp" not in wb_cmake:
        errors.append("workbench CMake missing camera_calibration_report_loader.cpp")

    if "calibration_report.md" not in native_doc:
        errors.append("native doc missing calibration_report.md note")
    if "m5ad" not in native_doc.lower() and "calibration report" not in native_doc.lower():
        errors.append("native doc missing M5ad calibration report panel note")
    if "camera_report_minimal" not in native_doc:
        errors.append("native doc missing camera_report_minimal sample path")
    if "plain-text" not in native_doc.lower() and "plain text" not in native_doc.lower():
        errors.append("native doc missing plain-text preview note")

    session_src = read(
        os.path.join(WORKBENCH_DIR, "camera_overlay_session_status.cpp")
    )
    for needle in (
        "ready for detected-corner overlay",
        "ready for residual overlay",
        "camera_overlay_session_next_action",
    ):
        if needle not in session_src:
            errors.append("camera_overlay_session_status.cpp missing: " + needle)
    session_design = read(SESSION_DESIGN_DOC)
    for needle in (
        "mscal.gui_session.v1",
        "camera_calibration_review",
        "artifact_bundle_dir",
        "target_observations",
        "image_dir",
        "residual_artifact",
        "calibration_report",
        "overlay",
        "automatic command execution",
    ):
        if needle not in session_design:
            errors.append("session design doc missing: " + needle)

    example_session = read(EXAMPLE_SESSION)
    if "schema: mscal.gui_session.v1" not in example_session:
        errors.append("example session missing schema")
    if "camera:" not in example_session:
        errors.append("example session missing camera block")

    session_model = read(os.path.join(WORKBENCH_DIR, "session_file_model.hpp"))
    if "GuiSessionDocument" not in session_model:
        errors.append("session_file_model.hpp missing GuiSessionDocument")

    if "Open Session" not in shell_src:
        errors.append("workbench_shell missing Open Session placeholder")
    writer_src = read(os.path.join(WORKBENCH_DIR, "session_file_writer.cpp"))
    for needle in (
        "mscal.gui_session.v1",
        "kGuiSessionTypeCameraCalibrationReview",
        "save_gui_session_file",
        "serialize_session_path",
        "build_camera_gui_session_document",
    ):
        if needle not in writer_src:
            errors.append("session_file_writer.cpp missing: " + needle)

    for needle in (
        "Save session path",
        "Save session",
        "Prefer relative paths",
        "save_gui_session_from_inputs",
    ):
        if needle not in shell_src:
            errors.append("workbench_shell missing save UI: " + needle)

    if "Save Session..." not in shell_src or "save_gui_session_from_inputs" not in shell_src:
        errors.append("workbench_shell Save Session action missing")

    if "m5ag" not in native_doc.lower() and "save session" not in native_doc.lower():
        errors.append("native doc missing M5ag session save note")

    session_loader_src = read(os.path.join(WORKBENCH_DIR, "session_file_loader.cpp"))
    for needle in (
        "mscal.gui_session.v1",
        "camera_calibration_review",
        "load_gui_session_file",
        "resolve_session_path",
    ):
        if needle not in session_loader_src:
            errors.append("session_file_loader.cpp missing: " + needle)

    for needle in (
        "Session file",
        "Load session",
        "Load sample session",
        "apply_camera_calibration_review_session",
        "apply_overlay_preferences",
    ):
        if needle not in shell_src and needle not in camera_src:
            errors.append("session load UI/apply missing: " + needle)

    if "m5af" not in native_doc.lower() and "load session" not in native_doc.lower():
        errors.append("native doc missing M5af session loader note")
    if "m5ae" not in native_doc.lower() and "session file" not in native_doc.lower():
        errors.append("native doc missing M5ae session file design note")
    if "native_gui_session_file_design" not in native_doc:
        errors.append("native doc missing link to session file design")

    if not os.path.isfile(SIGNOFF_DOC):
        errors.append("missing camera_phase1_gui_signoff.md")
    else:
        signoff_doc = read(SIGNOFF_DOC)
        for needle in (
            "six files",
            "six-file",
            "calibration_report.md",
            "reprojection_residuals.yaml",
            "residual vector overlay",
            "session load",
            "session save",
            "Known limitations",
            "no native file dialog",
            "camera_checkerboard_smoke_002",
        ):
            if needle.lower() not in signoff_doc.lower():
                errors.append("signoff doc missing: " + needle)
        if "camera_phase1_gui_signoff" not in signoff_doc:
            errors.append("signoff doc missing self-reference path")

    if "imu" not in native_doc.lower() or "allan" not in native_doc.lower():
        errors.append("native doc missing IMU Allan panel mention")
    if "allan deviation plot" not in native_doc.lower():
        errors.append("native doc missing Allan deviation plot")

    if "apps/mscal_viewer" not in native_doc:
        errors.append("native_gui_workbench.md should mention JS viewer")
    if "MSCAL_WITH_GUI" not in native_doc:
        errors.append("native doc missing MSCAL_WITH_GUI")

    if "long-term" not in viewer_doc.lower() and "native" not in viewer_doc.lower():
        errors.append("viewer doc should reference native GUI")

    if "MSCAL_WITH_GUI" not in root_cmake:
        errors.append("root CMake missing MSCAL_WITH_GUI gate")
    if "mscal::gui::workbench" not in gui_cmake:
        errors.append("mscal_gui CMake should link workbench")

    if errors:
        for e in errors:
            print("[fail] " + e, file=sys.stderr)
        return 1

    print("[pass] e2e_native_gui_skeleton")
    return 0


if __name__ == "__main__":
    sys.exit(main())
