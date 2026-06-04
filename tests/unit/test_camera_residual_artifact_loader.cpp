// unit test for GUI reprojection_residuals loader (MSCAL_WITH_GUI builds only).

#include <cmath>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <string>

#include "workbench/artifact_bundle_loader.hpp"
#include "workbench/camera_residual_artifact_loader.hpp"
#include "workbench/camera_residual_association.hpp"

namespace {

int fail(const std::string& msg) {
  std::cerr << "[fail] " << msg << '\n';
  return 1;
}

}  // namespace

int main(int argc, char** argv) {
  if (argc < 2) {
    std::cerr << "usage: unit_camera_residual_artifact_loader <repo_root>\n";
    return 2;
  }

  using mscal::gui::workbench::ArtifactBundleType;
using mscal::gui::workbench::CameraReprojectionViewSummary;
using mscal::gui::workbench::camera_residuals_load_ok;
using mscal::gui::workbench::load_artifact_bundle_summary;
using mscal::gui::workbench::load_camera_reprojection_residuals;
using mscal::gui::workbench::match_reprojection_view_to_residual_view;
using mscal::gui::workbench::bundle_load_ok;

  const std::filesystem::path root = argv[1];
  const auto sample =
      root / "examples/artifacts/camera_residuals_minimal" /
      "reprojection_residuals.yaml";

  const auto doc = load_camera_reprojection_residuals(sample);
  if (!camera_residuals_load_ok(doc)) {
    return fail("sample residuals should load");
  }
  if (doc.schema != "mscal.camera_reprojection_residuals.v1") {
    return fail("schema mismatch");
  }
  if (doc.sensor_id != "camera:cam0") {
    return fail("sensor_id mismatch");
  }
  if (!doc.has_rmse_px || doc.rmse_px <= 0.0) {
    return fail("global rmse_px");
  }
  if (doc.views.size() != 3) {
    return fail("expected 3 views");
  }
  if (doc.convention.residual_x != "projected_x_minus_observed_x") {
    return fail("residual convention x");
  }
  if (doc.total_point_count != 10) {
    return fail("total_point_count");
  }

  for (const auto& view : doc.views) {
    for (const auto& c : view.corners) {
      if (c.residual_norm_px < 0.0 || !std::isfinite(c.residual_norm_px)) {
        return fail("invalid residual_norm_px");
      }
    }
  }

  const auto missing = load_camera_reprojection_residuals(root / "missing.yaml");
  if (camera_residuals_load_ok(missing)) {
    return fail("missing file should fail");
  }

  const auto bad_schema_path =
      std::filesystem::temp_directory_path() / "mscal_unit_bad_residual_schema.yaml";
  {
    std::ofstream out(bad_schema_path);
    out << "schema: wrong.schema.v0\nviews: []\n";
  }
  const auto bad_schema = load_camera_reprojection_residuals(bad_schema_path);
  std::filesystem::remove(bad_schema_path);
  if (camera_residuals_load_ok(bad_schema)) {
    return fail("wrong schema should fail");
  }

  const auto bad_norm_path =
      std::filesystem::temp_directory_path() / "mscal_unit_bad_residual_norm.yaml";
  {
    std::ofstream out(bad_norm_path);
    out << "schema: mscal.camera_reprojection_residuals.v1\n"
           "views:\n"
           "  - view_index: 0\n"
           "    frame_path: f.png\n"
           "    pose_ok: true\n"
           "    point_count: 1\n"
           "    corners:\n"
           "      - observed_x: 1\n"
           "        observed_y: 1\n"
           "        projected_x: 1\n"
           "        projected_y: 1\n"
           "        residual_x: 0\n"
           "        residual_y: 0\n"
           "        residual_norm_px: -0.1\n";
  }
  const auto bad_norm = load_camera_reprojection_residuals(bad_norm_path);
  std::filesystem::remove(bad_norm_path);
  if (camera_residuals_load_ok(bad_norm)) {
    return fail("negative residual_norm_px should fail corner parse");
  }

  CameraReprojectionViewSummary reproj_view;
  reproj_view.view_index = 1;
  reproj_view.frame_path   = "/data/sample/frame_b_worst.png";
  reproj_view.timestamp_ns = 2000000000LL;
  const auto assoc = match_reprojection_view_to_residual_view(reproj_view, doc);
  if (!assoc.residual_view_index || *assoc.residual_view_index != 1) {
    return fail("basename/view association expected index 1");
  }
  if (doc.views[*assoc.residual_view_index].corners.size() != 4) {
    return fail("worst view should have 4 corners");
  }

  const auto camera_bundle = load_artifact_bundle_summary(
      root / "examples/artifacts/camera_calibrate_minimal");
  if (!bundle_load_ok(camera_bundle)) {
    return fail("camera_calibrate_minimal should still load without residuals");
  }
  if (camera_bundle.type != ArtifactBundleType::CameraCalibrate) {
    return fail("bundle type");
  }
  bool saw_optional_residuals = false;
  for (const auto& f : camera_bundle.files) {
    if (f.name == "reprojection_residuals.yaml") {
      saw_optional_residuals = true;
      if (!f.optional) {
        return fail("residuals file should be optional");
      }
    }
  }
  if (!saw_optional_residuals) {
    return fail("bundle file list should include optional residuals");
  }

  std::cout << "[pass] unit_camera_residual_artifact_loader\n";
  return 0;
}
