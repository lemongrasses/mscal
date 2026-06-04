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

  const auto bad =
      mscal::gui::workbench::load_artifact_bundle_summary(root / "missing_dir");
  if (mscal::gui::workbench::bundle_load_ok(bad)) {
    return fail("missing dir should not load");
  }

  std::cout << "[pass] unit_artifact_bundle_loader\n";
  return 0;
}
