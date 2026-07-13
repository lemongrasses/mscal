// unit test for GUI artifact bundle loader (MSCAL_WITH_GUI builds only).

#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <string>

#include "workbench/artifact_bundle_loader.hpp"
#include "workbench/artifact_bundle_model.hpp"
#include "workbench/camera_view_table.hpp"

namespace {

int fail(const std::string& msg) {
  std::cerr << "[fail] " << msg << '\n';
  return 1;
}

int check_bundle(const std::filesystem::path& dir,
                 mscal::gui::workbench::ArtifactBundleType expected) {
  using mscal::gui::workbench::artifact_bundle_type_name;
  using mscal::gui::workbench::bundle_load_ok;
  using mscal::gui::workbench::load_artifact_bundle_summary;

  const auto bundle = load_artifact_bundle_summary(dir);
  if (!bundle_load_ok(bundle)) {
    return fail("load failed for " + dir.string());
  }
  if (bundle.type != expected) {
    return fail(std::string("wrong type for ") + dir.string() + ": got " +
                artifact_bundle_type_name(bundle.type));
  }
  return 0;
}

int check_camera_sample(const std::filesystem::path& camera_dir) {
  using mscal::gui::workbench::bundle_load_ok;
  using mscal::gui::workbench::load_artifact_bundle_summary;
  using mscal::gui::workbench::top_views_by_max_error;

  const auto bundle = load_artifact_bundle_summary(camera_dir);
  if (!bundle_load_ok(bundle) || !bundle.camera) {
    return fail("camera bundle load failed");
  }
  const auto& c = *bundle.camera;

  if (c.sensor_id != "camera:cam0") {
    return fail("unexpected sensor_id: " + c.sensor_id);
  }
  if (!c.has_fx || !c.has_fy || std::abs(c.fx - 578.15) > 0.01 ||
      std::abs(c.fy - 580.01) > 0.01) {
    return fail("fx/fy not parsed from result.yaml");
  }
  if (c.status != "passed") {
    return fail("quality status not passed");
  }
  if (!c.has_reproj_rmse || std::abs(c.reprojection_rmse_px - 0.535) > 0.01) {
    return fail("reprojection_rmse_px missing or wrong");
  }
  if (!c.has_reproj_max || std::abs(c.reprojection_max_error_px - 3.648) > 0.01) {
    return fail("quality reprojection_max_error_px missing or wrong");
  }
  if (c.views.size() < 6) {
    return fail("expected at least 6 reprojection views in sample");
  }
  const auto top = top_views_by_max_error(c.views, 1);
  if (top.empty() || !top[0].has_max_error_px ||
      std::abs(top[0].max_error_px - 5.2) > 0.01) {
    return fail("top view by max_error_px should be frame_b_worst (5.2)");
  }
  if (top[0].frame_path.find("frame_b_worst") == std::string::npos) {
    return fail("top view frame_path unexpected: " + top[0].frame_path);
  }

  mscal::gui::workbench::CameraViewTableFilters filters;
  filters.frame_path_contains = "frame_b_worst";
  const auto filtered =
      mscal::gui::workbench::filtered_view_indices(c.views, filters);
  if (filtered.size() != 1) {
    return fail("frame path filter should match one view");
  }

  auto sorted = filtered;
  mscal::gui::workbench::sort_view_indices(
      c.views, &sorted, mscal::gui::workbench::CameraViewSortColumn::MaxErrorPx,
      false);
  if (sorted.empty() ||
      c.views[sorted.front()].frame_path.find("frame_b_worst") ==
          std::string::npos) {
    return fail("max_error sort should keep worst view first among filtered");
  }

  const auto severe =
      mscal::gui::workbench::reprojection_view_row_highlight(top[0]);
  if (severe != mscal::gui::workbench::ViewRowHighlight::Severe) {
    return fail("worst view should be severe highlight (>5.0 px)");
  }

  // Legacy bundle predating M7a: must still load, with quality diagnostics
  // reported unavailable rather than erroring.
  if (c.quality_diagnostics.available) {
    return fail("legacy bundle must not report quality diagnostics available");
  }
  // Legacy bundle predating M7b: dataset preflight unavailable, not an error.
  if (c.dataset_preflight.available) {
    return fail("legacy bundle must not report dataset preflight available");
  }
  return 0;
}

// M7b: a bundle containing dataset_quality_summary.yaml exposes the parsed
// advisory preflight; a malformed file degrades to a warning.
int check_camera_dataset_preflight() {
  using mscal::gui::workbench::bundle_load_ok;
  using mscal::gui::workbench::load_artifact_bundle_summary;

  const auto dir = std::filesystem::temp_directory_path() /
                   "mscal_unit_camera_dataset_preflight";
  std::error_code ec;
  std::filesystem::remove_all(dir, ec);
  std::filesystem::create_directories(dir);

  {
    std::ofstream out(dir / "artifacts.yaml");
    out << "named:\n"
           "  result: result.yaml\n"
           "  quality: quality.yaml\n"
           "  reprojection_report: reprojection_report.yaml\n"
           "  dataset_view_quality: dataset_view_quality.csv\n"
           "  dataset_quality_summary: dataset_quality_summary.yaml\n";
  }
  std::ofstream(dir / "result.yaml") << "sensor_id: camera:cam0\n";
  std::ofstream(dir / "quality.yaml") << "status: passed\n";
  std::ofstream(dir / "reprojection_report.yaml")
      << "rmse_px: 0.5\nviews:\n  - view_index: 0\n    rmse_px: 0.5\n";
  std::ofstream(dir / "dataset_view_quality.csv")
      << "view_index,frame_path,detected\n0,/data/f.png,true\n";
  {
    std::ofstream out(dir / "dataset_quality_summary.yaml");
    out << "schema: mscal.camera_dataset_preflight.v1\n"
           "advisory_only: true\n"
           "total_input_frame_count: 12\n"
           "detected_view_count: 9\n"
           "detection_ratio: 0.75\n"
           "total_observation_count: 630\n"
           "geometry_available: true\n"
           "coverage:\n"
           "  covered_cell_count: 8\n"
           "  center_covered: true\n"
           "  corner_covered_count: 3\n"
           "scale_distribution:\n"
           "  occupied_log2_bins: 3\n"
           "orientation_diversity:\n"
           "  occupied_30deg_bins: 2\n"
           "redundancy:\n"
           "  candidate_count: 1\n"
           "findings:\n"
           "  - image coverage is incomplete (8/9 grid cells)\n"
           "readiness:\n"
           "  classification: caution\n";
  }

  const auto bundle = load_artifact_bundle_summary(dir);
  if (!bundle_load_ok(bundle) || !bundle.camera) {
    std::filesystem::remove_all(dir, ec);
    return fail("dataset preflight bundle load failed");
  }
  const auto& p = bundle.camera->dataset_preflight;
  if (!p.available) {
    std::filesystem::remove_all(dir, ec);
    return fail("dataset preflight should be available");
  }
  if (!p.total_input_frame_count || *p.total_input_frame_count != 12 ||
      !p.detected_view_count || *p.detected_view_count != 9 ||
      !p.detection_ratio || std::abs(*p.detection_ratio - 0.75) > 1e-9) {
    std::filesystem::remove_all(dir, ec);
    return fail("dataset preflight counts not parsed");
  }
  if (!p.covered_cell_count || *p.covered_cell_count != 8 ||
      !p.center_covered || !*p.center_covered ||
      !p.corner_covered_count || *p.corner_covered_count != 3) {
    std::filesystem::remove_all(dir, ec);
    return fail("dataset preflight coverage not parsed");
  }
  if (!p.scale_bin_count || *p.scale_bin_count != 3 ||
      !p.orientation_bin_count || *p.orientation_bin_count != 2 ||
      !p.redundancy_candidate_count || *p.redundancy_candidate_count != 1) {
    std::filesystem::remove_all(dir, ec);
    return fail("dataset preflight diversity/redundancy not parsed");
  }
  if (p.readiness != "caution" || p.findings.size() != 1) {
    std::filesystem::remove_all(dir, ec);
    return fail("dataset preflight readiness/findings not parsed");
  }

  // Malformed file: bundle still loads, warning recorded, unavailable state.
  std::ofstream(dir / "dataset_quality_summary.yaml")
      << "findings: [unterminated\n";
  const auto degraded = load_artifact_bundle_summary(dir);
  std::filesystem::remove_all(dir, ec);
  if (!bundle_load_ok(degraded) || !degraded.camera) {
    return fail("malformed dataset_quality_summary.yaml must not break load");
  }
  if (degraded.camera->dataset_preflight.available) {
    return fail("malformed dataset_quality_summary.yaml should stay "
                "unavailable");
  }
  if (degraded.warnings.empty()) {
    return fail("malformed dataset_quality_summary.yaml should warn");
  }
  return 0;
}

// M7a: a bundle containing quality_summary.yaml exposes parsed diagnostics;
// a malformed quality_summary.yaml degrades to a warning, not a load error.
int check_camera_quality_diagnostics() {
  using mscal::gui::workbench::bundle_load_ok;
  using mscal::gui::workbench::load_artifact_bundle_summary;

  const auto dir = std::filesystem::temp_directory_path() /
                   "mscal_unit_camera_quality_diagnostics";
  std::error_code ec;
  std::filesystem::remove_all(dir, ec);
  std::filesystem::create_directories(dir);

  {
    std::ofstream out(dir / "artifacts.yaml");
    out << "named:\n"
           "  result: result.yaml\n"
           "  quality: quality.yaml\n"
           "  reprojection_report: reprojection_report.yaml\n"
           "  view_quality: view_quality.csv\n"
           "  quality_summary: quality_summary.yaml\n";
  }
  std::ofstream(dir / "result.yaml") << "sensor_id: camera:cam0\n";
  std::ofstream(dir / "quality.yaml") << "status: passed\n";
  std::ofstream(dir / "reprojection_report.yaml")
      << "rmse_px: 0.5\nviews:\n  - view_index: 0\n    rmse_px: 0.5\n";
  std::ofstream(dir / "view_quality.csv")
      << "worst_rank,view_index,frame_path\n1,0,/data/f.bmp\n";
  {
    std::ofstream out(dir / "quality_summary.yaml");
    out << "schema: mscal.camera_quality_summary.v1\n"
           "informational_only: true\n"
           "view_count: 2\n"
           "total_observation_count: 140\n"
           "overall_rmse_px: 0.5\n"
           "median_view_rmse_px: 0.45\n"
           "p95_view_rmse_px: 0.9\n"
           "max_view_rmse_px: 0.9\n"
           "outlier_candidates:\n"
           "  method: median_mad_z3\n"
           "  threshold_px: 0.8\n"
           "  candidate_count: 1\n"
           "worst_views:\n"
           "  - worst_rank: 1\n"
           "    view_index: 1\n"
           "    frame_path: /data/frame_worst.bmp\n"
           "    point_count: 70\n"
           "    rmse_px: 0.9\n"
           "    mean_error_px: 0.7\n"
           "    max_error_px: 1.4\n"
           "    outlier_candidate: true\n";
  }

  const auto bundle = load_artifact_bundle_summary(dir);
  if (!bundle_load_ok(bundle) || !bundle.camera) {
    std::filesystem::remove_all(dir, ec);
    return fail("diagnostics bundle load failed");
  }
  const auto& d = bundle.camera->quality_diagnostics;
  if (!d.available) {
    std::filesystem::remove_all(dir, ec);
    return fail("quality diagnostics should be available");
  }
  if (!d.view_count || *d.view_count != 2 ||
      !d.total_observation_count || *d.total_observation_count != 140) {
    std::filesystem::remove_all(dir, ec);
    return fail("diagnostics counts not parsed");
  }
  if (!d.median_view_rmse_px || std::abs(*d.median_view_rmse_px - 0.45) > 1e-9 ||
      !d.p95_view_rmse_px || std::abs(*d.p95_view_rmse_px - 0.9) > 1e-9 ||
      !d.max_view_rmse_px || std::abs(*d.max_view_rmse_px - 0.9) > 1e-9) {
    std::filesystem::remove_all(dir, ec);
    return fail("diagnostics rms aggregates not parsed");
  }
  if (d.outlier_method != "median_mad_z3" || !d.outlier_candidate_count ||
      *d.outlier_candidate_count != 1) {
    std::filesystem::remove_all(dir, ec);
    return fail("diagnostics outlier block not parsed");
  }
  if (d.worst_views.size() != 1 ||
      d.worst_views[0].frame_path != "/data/frame_worst.bmp" ||
      !d.worst_views[0].outlier_candidate ||
      !*d.worst_views[0].outlier_candidate) {
    std::filesystem::remove_all(dir, ec);
    return fail("diagnostics worst view not parsed");
  }

  // Malformed diagnostics file: bundle still loads; warning recorded.
  std::ofstream(dir / "quality_summary.yaml") << "worst_views: [unterminated\n";
  const auto degraded = load_artifact_bundle_summary(dir);
  std::filesystem::remove_all(dir, ec);
  if (!bundle_load_ok(degraded) || !degraded.camera) {
    return fail("malformed quality_summary.yaml must not break bundle load");
  }
  if (degraded.camera->quality_diagnostics.available) {
    return fail("malformed quality_summary.yaml should leave diagnostics "
                "unavailable");
  }
  if (degraded.warnings.empty()) {
    return fail("malformed quality_summary.yaml should record a warning");
  }
  return 0;
}

int check_imu_sample(const std::filesystem::path& imu_dir) {
  using mscal::gui::workbench::bundle_load_ok;
  using mscal::gui::workbench::load_artifact_bundle_summary;

  const auto bundle = load_artifact_bundle_summary(imu_dir);
  if (!bundle_load_ok(bundle) || !bundle.imu) {
    return fail("imu bundle load failed");
  }
  const auto& imu = *bundle.imu;

  if (imu.sensor_id != "imu:imu0") {
    return fail("unexpected sensor_id: " + imu.sensor_id);
  }
  if (imu.status != "passed") {
    return fail("quality status not passed");
  }
  if (!imu.has_sample_count || imu.sample_count != 1200) {
    return fail("sample_count not parsed");
  }
  if (!imu.diagnostics.has_sample_count ||
      imu.diagnostics.sample_count != 1200) {
    return fail("diagnostics sample_count not parsed");
  }
  if (imu.allan_noise_summary.rows.size() != 6) {
    return fail("allan_noise_summary expected 6 rows");
  }
  if (imu.allan_noise_summary.columns.empty() ||
      imu.allan_noise_summary.columns[0] != "sensor_type") {
    return fail("allan_noise_summary header missing sensor_type");
  }
  if (imu.allan_curve.row_count != 24) {
    return fail("allan_curve expected 24 data rows");
  }
  if (imu.allan_curve.preview_rows.rows.size() != 10) {
    return fail("allan_curve preview expected 10 rows");
  }
  if (imu.allan_curve.adev_nan_count < 6) {
    return fail("expected at least 6 NaN ADEV cells");
  }
  if (imu.allan_curve.adev_finite_count == 0) {
    return fail("expected finite ADEV cells");
  }
  if (imu.axis_noise.size() != 6) {
    return fail("expected 6 axis noise coefficient entries");
  }
  return 0;
}

int check_missing_imu_csv() {
  using mscal::gui::workbench::bundle_load_ok;
  using mscal::gui::workbench::load_artifact_bundle_summary;

  const auto dir =
      std::filesystem::temp_directory_path() / "mscal_unit_imu_missing_csv";
  std::error_code ec;
  std::filesystem::remove_all(dir, ec);
  std::filesystem::create_directories(dir);

  {
    std::ofstream out(dir / "artifacts.yaml");
    out << "named:\n"
           "  allan_curve: allan_curve.csv\n"
           "  allan_noise_summary: allan_noise_summary.csv\n";
  }
  std::ofstream(dir / "result.yaml") << "sensor_id: imu:test\n";
  std::ofstream(dir / "quality.yaml") << "status: passed\n";
  std::ofstream(dir / "diagnostics.yaml") << "imu:\n  sample_count: 1\n";

  const auto bundle = load_artifact_bundle_summary(dir);
  std::filesystem::remove_all(dir, ec);
  if (bundle_load_ok(bundle)) {
    return fail("imu bundle with missing CSV should not load");
  }
  if (bundle.errors.empty()) {
    return fail("expected errors for missing IMU CSV files");
  }
  return 0;
}

}  // namespace

int main(int argc, char** argv) {
  if (argc < 2) {
    std::cerr << "usage: unit_artifact_bundle_loader <repo_root>\n";
    return 2;
  }

  const std::filesystem::path root = argv[1];
  const auto camera =
      root / "examples/artifacts/camera_calibrate_minimal";
  const auto imu = root / "examples/artifacts/imu_calibrate_minimal";

  if (check_bundle(camera, mscal::gui::workbench::ArtifactBundleType::
                                CameraCalibrate) != 0) {
    return 1;
  }
  if (check_camera_sample(camera) != 0) {
    return 1;
  }
  if (check_bundle(imu, mscal::gui::workbench::ArtifactBundleType::
                            ImuCalibrate) != 0) {
    return 1;
  }
  if (check_imu_sample(imu) != 0) {
    return 1;
  }
  if (check_missing_imu_csv() != 0) {
    return 1;
  }
  if (check_camera_quality_diagnostics() != 0) {
    return 1;
  }
  if (check_camera_dataset_preflight() != 0) {
    return 1;
  }

  const auto bad =
      mscal::gui::workbench::load_artifact_bundle_summary(root / "missing_dir");
  if (mscal::gui::workbench::bundle_load_ok(bad)) {
    return fail("missing dir should not load");
  }

  std::cout << "[pass] unit_artifact_bundle_loader\n";
  return 0;
}
