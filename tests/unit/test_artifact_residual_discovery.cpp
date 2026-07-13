// Unit test for GUI residual artifact path discovery (M5aa).

#include <filesystem>
#include <fstream>
#include <iostream>
#include <string>

#include "workbench/artifact_bundle_loader.hpp"
#include "workbench/artifact_residual_discovery.hpp"

namespace {

int fail(const std::string& msg) {
  std::cerr << "[fail] " << msg << '\n';
  return 1;
}

void write_minimal_camera_bundle_files(const std::filesystem::path& dir,
                                       bool include_residuals_file,
                                       bool index_residuals,
                                       const char* indexed_rel) {
  std::error_code ec;
  std::filesystem::create_directories(dir, ec);

  {
    std::ofstream out(dir / "artifacts.yaml");
    out << "named:\n"
           "  result: result.yaml\n"
           "  quality: quality.yaml\n"
           "  reprojection_report: reprojection_report.yaml\n";
    if (index_residuals && indexed_rel != nullptr) {
      out << "  reprojection_residuals: " << indexed_rel << "\n";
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

  if (include_residuals_file) {
    std::ofstream out(dir / "reprojection_residuals.yaml");
    out << "schema: mscal.camera_reprojection_residuals.v1\n"
           "sensor_id: camera:cam0\n"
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
           "    corners:\n"
           "      - observed_x: 1\n"
           "        observed_y: 1\n"
           "        projected_x: 1.1\n"
           "        projected_y: 1.1\n"
           "        residual_x: 0.1\n"
           "        residual_y: 0.1\n"
           "        residual_norm_px: 0.14\n";
  }
}

}  // namespace

int main(int argc, char** argv) {
  if (argc < 2) {
    std::cerr << "usage: unit_artifact_residual_discovery <repo_root>\n";
    return 2;
  }

  using mscal::gui::workbench::ArtifactBundleType;
  using mscal::gui::workbench::ResidualArtifactDiscoverySource;
  using mscal::gui::workbench::bundle_load_ok;
  using mscal::gui::workbench::find_residual_artifact_path_for_bundle;
  using mscal::gui::workbench::load_artifact_bundle_summary;
  using mscal::gui::workbench::residual_artifact_discovery_source_name;

  const std::filesystem::path root = argv[1];
  const auto tmp_base =
      std::filesystem::temp_directory_path() / "mscal_unit_residual_discovery";

  std::error_code ec;
  std::filesystem::remove_all(tmp_base, ec);
  std::filesystem::create_directories(tmp_base, ec);

  const auto indexed_dir = tmp_base / "indexed";
  write_minimal_camera_bundle_files(indexed_dir, true, true,
                                    "reprojection_residuals.yaml");
  {
    const auto bundle = load_artifact_bundle_summary(indexed_dir);
    if (!bundle_load_ok(bundle)) {
      return fail("indexed bundle should load");
    }
    const auto discovery = find_residual_artifact_path_for_bundle(bundle);
    if (discovery.source != ResidualArtifactDiscoverySource::ArtifactIndex) {
      return fail("expected ArtifactIndex discovery");
    }
    if (discovery.path.filename() != "reprojection_residuals.yaml") {
      return fail("indexed path filename");
    }
    if (std::string(residual_artifact_discovery_source_name(discovery.source)) !=
        "ArtifactIndex") {
      return fail("source name ArtifactIndex");
    }
  }

  const auto fallback_dir = tmp_base / "fallback";
  write_minimal_camera_bundle_files(fallback_dir, true, false, nullptr);
  {
    const auto bundle = load_artifact_bundle_summary(fallback_dir);
    if (!bundle_load_ok(bundle)) {
      return fail("fallback bundle should load");
    }
    const auto discovery = find_residual_artifact_path_for_bundle(bundle);
    if (discovery.source != ResidualArtifactDiscoverySource::DirectoryFallback) {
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
    std::size_t required_count = 0;
    std::size_t optional_count = 0;
    for (const auto& file : bundle.files) {
      // M7a/M7b diagnostics files are optional and absent from the legacy
      // example bundle; every other tracked file must exist.
      const bool m7a_optional =
          file.name == "view_quality.csv" ||
          file.name == "quality_summary.yaml" ||
          file.name == "dataset_view_quality.csv" ||
          file.name == "dataset_quality_summary.yaml";
      if (m7a_optional) {
        if (file.exists) {
          return fail("legacy example bundle should not contain " + file.name);
        }
        if (!file.optional) {
          return fail("M7a diagnostics file must be optional: " + file.name);
        }
      } else if (!file.exists) {
        return fail("example bundle file should exist: " + file.name);
      }
      if (file.optional) {
        ++optional_count;
      } else {
        ++required_count;
      }
    }
    if (required_count != 4 || optional_count != 6) {
      return fail(
          "example bundle should expose four required and six optional files");
    }
    const auto discovery = find_residual_artifact_path_for_bundle(bundle);
    if (discovery.source != ResidualArtifactDiscoverySource::ArtifactIndex) {
      return fail("example residuals should use ArtifactIndex discovery");
    }
    if (discovery.path.filename() != "reprojection_residuals.yaml") {
      return fail("example residual path filename");
    }
  }

  const auto missing_index_dir = tmp_base / "missing_index";
  write_minimal_camera_bundle_files(missing_index_dir, false, true,
                                    "reprojection_residuals.yaml");
  {
    const auto bundle = load_artifact_bundle_summary(missing_index_dir);
    if (!bundle_load_ok(bundle)) {
      return fail("bundle with missing indexed residual should still load");
    }
    bool warned = false;
    for (const auto& w : bundle.warnings) {
      if (w.find("reprojection_residuals") != std::string::npos) {
        warned = true;
      }
    }
    if (!warned) {
      return fail("expected warning for indexed missing residual");
    }
    const auto discovery = find_residual_artifact_path_for_bundle(bundle);
    if (discovery.source != ResidualArtifactDiscoverySource::NotFound) {
      return fail("indexed missing file should not discover fallback");
    }
  }

  std::filesystem::remove_all(tmp_base, ec);
  std::cout << "[pass] unit_artifact_residual_discovery\n";
  return 0;
}
