// Unit test for GUI calibration_report.md loader and discovery (M5ad).

#include <filesystem>
#include <fstream>
#include <iostream>
#include <string>

#include "workbench/artifact_bundle_loader.hpp"
#include "workbench/camera_calibration_report_discovery.hpp"
#include "workbench/camera_calibration_report_loader.hpp"

namespace {

int fail(const std::string& msg) {
  std::cerr << "[fail] " << msg << '\n';
  return 1;
}

void write_minimal_camera_bundle_files(const std::filesystem::path& dir,
                                       bool include_report_file,
                                       bool index_report,
                                       const char* indexed_rel) {
  std::error_code ec;
  std::filesystem::create_directories(dir, ec);

  {
    std::ofstream out(dir / "artifacts.yaml");
    out << "named:\n"
           "  result: result.yaml\n"
           "  quality: quality.yaml\n"
           "  reprojection_report: reprojection_report.yaml\n";
    if (index_report && indexed_rel != nullptr) {
      out << "  calibration_report: " << indexed_rel << "\n";
    }
  }
  std::ofstream(dir / "result.yaml")
      << "schema: mscal.camera_intrinsics.v1\n"
         "sensor_id: camera:cam0\n"
         "solver_name: opencv_pinhole\n"
         "camera_model: pinhole\n"
         "image_size: {width: 64, height: 48}\n"
         "intrinsics: {fx: 500, fy: 505, cx: 32, cy: 24}\n"
         "distortion: {type: radtan, coefficients: [0,0,0,0,0]}\n"
         "success: true\n"
         "view_count: 1\n"
         "observation_count: 1\n";
  std::ofstream(dir / "quality.yaml")
      << "schema: mscal.quality_report.v1\n"
         "status: passed\n"
         "calibration_type: camera_intrinsics\n";
  std::ofstream(dir / "reprojection_report.yaml")
      << "schema: mscal.camera_reprojection_report.v1\n"
         "view_count: 1\n"
         "total_point_count: 1\n"
         "rmse_px: 0.5\n"
         "mean_error_px: 0.4\n"
         "median_error_px: 0.3\n"
         "max_error_px: 0.6\n"
         "views:\n"
         "  - view_index: 0\n"
         "    frame_path: f.png\n"
         "    pose_ok: true\n"
         "    point_count: 1\n"
         "    rmse_px: 0.5\n"
         "    max_error_px: 0.6\n";

  if (include_report_file) {
    std::ofstream out(dir / "calibration_report.md");
    out << "# Camera Calibration Report\n\n"
           "## Summary\n\n"
           "- sensor_id: camera:cam0\n\n"
           "## Intrinsics\n\n"
           "## Quality\n\n"
           "## Reprojection Metrics\n\n"
           "## Residual Metrics\n\n"
           "## Top Views\n";
  }
}

}  // namespace

int main(int argc, char** argv) {
  if (argc < 2) {
    std::cerr << "usage: unit_camera_calibration_report_loader <repo_root>\n";
    return 2;
  }

  using mscal::gui::workbench::ArtifactBundleType;
  using mscal::gui::workbench::CalibrationReportDiscoverySource;
  using mscal::gui::workbench::bundle_load_ok;
  using mscal::gui::workbench::camera_calibration_report_load_ok;
  using mscal::gui::workbench::find_calibration_report_path_for_bundle;
  using mscal::gui::workbench::load_artifact_bundle_summary;
  using mscal::gui::workbench::load_camera_calibration_report;

  const std::filesystem::path root = argv[1];
  const auto sample =
      root / "examples/artifacts/camera_report_minimal/calibration_report.md";

  const auto doc = load_camera_calibration_report(sample);
  if (!camera_calibration_report_load_ok(doc)) {
    return fail("sample report should load");
  }
  if (doc.byte_count == 0) {
    return fail("byte_count should be > 0");
  }
  if (doc.line_count == 0) {
    return fail("line_count should be > 0");
  }
  if (doc.headings.empty()) {
    return fail("headings should be extracted");
  }
  bool has_title = false;
  for (const auto& h : doc.headings) {
    if (h.find("Camera Calibration Report") != std::string::npos) {
      has_title = true;
    }
  }
  if (!has_title) {
    return fail("title heading missing");
  }

  const auto missing = load_camera_calibration_report(root / "missing.md");
  if (camera_calibration_report_load_ok(missing)) {
    return fail("missing file should fail");
  }
  if (missing.errors.empty()) {
    return fail("missing file should set errors");
  }

  const auto empty_path =
      std::filesystem::temp_directory_path() / "mscal_unit_empty_report.md";
  {
    std::ofstream out(empty_path);
  }
  const auto empty_doc = load_camera_calibration_report(empty_path);
  std::filesystem::remove(empty_path);
  if (camera_calibration_report_load_ok(empty_doc)) {
    return fail("empty file should fail");
  }

  const auto tmp_base =
      std::filesystem::temp_directory_path() / "mscal_unit_report_discovery";
  std::error_code ec;
  std::filesystem::remove_all(tmp_base, ec);
  std::filesystem::create_directories(tmp_base, ec);

  const auto indexed_dir = tmp_base / "indexed";
  write_minimal_camera_bundle_files(indexed_dir, true, true,
                                    "calibration_report.md");
  {
    const auto bundle = load_artifact_bundle_summary(indexed_dir);
    if (!bundle_load_ok(bundle)) {
      return fail("indexed bundle should load");
    }
    const auto discovery = find_calibration_report_path_for_bundle(bundle);
    if (discovery.source != CalibrationReportDiscoverySource::ArtifactIndex) {
      return fail("expected ArtifactIndex discovery");
    }
    if (discovery.path.filename() != "calibration_report.md") {
      return fail("indexed path filename");
    }
  }

  const auto fallback_dir = tmp_base / "fallback";
  write_minimal_camera_bundle_files(fallback_dir, true, false, nullptr);
  {
    const auto bundle = load_artifact_bundle_summary(fallback_dir);
    if (!bundle_load_ok(bundle)) {
      return fail("fallback bundle should load");
    }
    const auto discovery = find_calibration_report_path_for_bundle(bundle);
    if (discovery.source != CalibrationReportDiscoverySource::DirectoryFallback) {
      return fail("expected DirectoryFallback discovery");
    }
  }

  const auto example_dir =
      root / "examples/artifacts/camera_calibrate_minimal";
  {
    const auto bundle = load_artifact_bundle_summary(example_dir);
    if (!bundle_load_ok(bundle)) {
      return fail("six-file example bundle should load");
    }
    if (bundle.type != ArtifactBundleType::CameraCalibrate) {
      return fail("example bundle should be camera-calibrate");
    }
    bool saw_optional_report = false;
    for (const auto& file : bundle.files) {
      if (!file.optional && !file.exists) {
        return fail("example required file should exist: " + file.name);
      }
      if (file.name == "calibration_report.md") {
        saw_optional_report = file.optional && file.exists;
      }
    }
    if (!saw_optional_report) {
      return fail("example report should be present and optional");
    }
    const auto discovery = find_calibration_report_path_for_bundle(bundle);
    if (discovery.source != CalibrationReportDiscoverySource::ArtifactIndex) {
      return fail("example report should use ArtifactIndex discovery");
    }
    if (discovery.path.filename() != "calibration_report.md") {
      return fail("example report path filename");
    }
    const auto report = load_camera_calibration_report(discovery.path);
    if (!camera_calibration_report_load_ok(report)) {
      return fail("example calibration report should load");
    }
    bool has_summary_heading = false;
    bool has_quality_heading = false;
    for (const auto& heading : report.headings) {
      has_summary_heading = has_summary_heading || heading == "## Summary";
      has_quality_heading =
          has_quality_heading || heading == "## Quality Gates";
    }
    if (!has_summary_heading || !has_quality_heading ||
        report.text.find("camera:cam0") == std::string::npos) {
      return fail("example calibration report content");
    }
  }

  const auto missing_index_dir = tmp_base / "missing_index";
  write_minimal_camera_bundle_files(missing_index_dir, false, true,
                                    "calibration_report.md");
  {
    const auto bundle = load_artifact_bundle_summary(missing_index_dir);
    if (!bundle_load_ok(bundle)) {
      return fail("bundle with missing indexed report should still load");
    }
    bool warned = false;
    for (const auto& w : bundle.warnings) {
      if (w.find("calibration_report") != std::string::npos) {
        warned = true;
      }
    }
    if (!warned) {
      return fail("expected warning for indexed missing report");
    }
    const auto discovery = find_calibration_report_path_for_bundle(bundle);
    if (discovery.source != CalibrationReportDiscoverySource::NotFound) {
      return fail("indexed missing file should not discover fallback");
    }
  }

  std::filesystem::remove_all(tmp_base, ec);
  std::cout << "[pass] unit_camera_calibration_report_loader\n";
  return 0;
}
