// unit test for reprojection view ↔ observation association (MSCAL_WITH_GUI).

#include <filesystem>
#include <fstream>
#include <iostream>
#include <string>

#include "workbench/artifact_bundle_loader.hpp"
#include "workbench/camera_overlay_association.hpp"
#include "workbench/camera_target_observations_loader.hpp"

namespace {

int fail(const std::string& msg) {
  std::cerr << "[fail] " << msg << '\n';
  return 1;
}

mscal::gui::workbench::CameraTargetObservations load_temp_observations(
    const std::string& yaml_body) {
  const auto path = std::filesystem::temp_directory_path() /
                    "mscal_unit_overlay_assoc_obs.yaml";
  std::ofstream out(path);
  out << yaml_body;
  out.close();
  auto doc = mscal::gui::workbench::load_camera_target_observations(path);
  std::error_code ec;
  std::filesystem::remove(path, ec);
  return doc;
}

}  // namespace

int main(int argc, char** argv) {
  if (argc < 2) {
    std::cerr << "usage: unit_camera_overlay_association <repo_root>\n";
    return 2;
  }

  using mscal::gui::workbench::CameraOverlayAssociationKind;
  using mscal::gui::workbench::CameraReprojectionViewSummary;
  using mscal::gui::workbench::load_artifact_bundle_summary;
  using mscal::gui::workbench::load_camera_target_observations;
  using mscal::gui::workbench::match_reprojection_view_to_observation;
  using mscal::gui::workbench::target_observations_load_ok;

  const std::filesystem::path root = argv[1];
  const auto sample_obs =
      load_camera_target_observations(
          root / "examples/artifacts/camera_target_observations_minimal" /
          "target_observations.yaml");
  if (!target_observations_load_ok(sample_obs)) {
    return fail("sample observations should load");
  }

  CameraReprojectionViewSummary view;
  view.frame_path   = "/data/sample/frame_b_worst.png";
  view.view_index   = 99;
  view.timestamp_ns = 999;

  const auto basename_match =
      match_reprojection_view_to_observation(view, sample_obs);
  if (basename_match.kind != CameraOverlayAssociationKind::FramePath) {
    return fail("basename frame_path match expected");
  }
  if (!basename_match.observation_index ||
      *basename_match.observation_index != 1) {
    return fail("frame_b_worst should match observation index 1");
  }

  const auto exact_doc = load_temp_observations(
      "schema: mscal.target_observations.v1\n"
      "observations:\n"
      "  - frame_index: 0\n"
      "    frame_path: subdir/frame_a.png\n"
      "    success: true\n"
      "    corners:\n"
      "      - {id: 0, row: 0, col: 0, image_x: 1, image_y: 2, object_x: 0, "
      "object_y: 0, object_z: 0}\n"
      "  - frame_index: 1\n"
      "    frame_path: other/frame_a.png\n"
      "    success: true\n"
      "    corners:\n"
      "      - {id: 0, row: 0, col: 0, image_x: 3, image_y: 4, object_x: 0, "
      "object_y: 0, object_z: 0}\n");
  if (!target_observations_load_ok(exact_doc)) {
    return fail("exact-path test observations should load");
  }
  CameraReprojectionViewSummary exact_view;
  exact_view.frame_path = "subdir/frame_a.png";
  const auto exact_match =
      match_reprojection_view_to_observation(exact_view, exact_doc);
  if (exact_match.kind != CameraOverlayAssociationKind::FramePath ||
      !exact_match.observation_index || *exact_match.observation_index != 0) {
    return fail("exact normalized path should prefer first observation");
  }

  const auto dup_doc = load_temp_observations(
      "schema: mscal.target_observations.v1\n"
      "observations:\n"
      "  - frame_index: 0\n"
      "    frame_path: dir_a/frame_a.png\n"
      "    success: true\n"
      "    corners:\n"
      "      - {id: 0, row: 0, col: 0, image_x: 1, image_y: 2, object_x: 0, "
      "object_y: 0, object_z: 0}\n"
      "  - frame_index: 1\n"
      "    frame_path: dir_b/frame_a.png\n"
      "    success: true\n"
      "    corners:\n"
      "      - {id: 0, row: 0, col: 0, image_x: 3, image_y: 4, object_x: 0, "
      "object_y: 0, object_z: 0}\n");
  CameraReprojectionViewSummary dup_view;
  dup_view.frame_path = "elsewhere/frame_a.png";
  const auto dup_match =
      match_reprojection_view_to_observation(dup_view, dup_doc);
  if (dup_match.kind != CameraOverlayAssociationKind::None ||
      dup_match.observation_index) {
    return fail("duplicate basename without exact path should not match");
  }
  if (dup_match.warnings.empty()) {
    return fail("duplicate basename should produce warning");
  }

  const auto index_doc = load_temp_observations(
      "schema: mscal.target_observations.v1\n"
      "observations:\n"
      "  - frame_index: 7\n"
      "    frame_path: unique_only_by_index.png\n"
      "    success: true\n"
      "    corners:\n"
      "      - {id: 0, row: 0, col: 0, image_x: 1, image_y: 2, object_x: 0, "
      "object_y: 0, object_z: 0}\n");
  CameraReprojectionViewSummary index_view;
  index_view.view_index   = 7;
  index_view.frame_path   = "no/path/match.png";
  const auto index_match =
      match_reprojection_view_to_observation(index_view, index_doc);
  if (index_match.kind != CameraOverlayAssociationKind::FrameIndex) {
    return fail("frame_index fallback expected");
  }

  const auto ts_doc = load_temp_observations(
      "schema: mscal.target_observations.v1\n"
      "observations:\n"
      "  - frame_index: 0\n"
      "    frame_path: ts_only.png\n"
      "    timestamp_ns: 424242\n"
      "    success: true\n"
      "    corners:\n"
      "      - {id: 0, row: 0, col: 0, image_x: 1, image_y: 2, object_x: 0, "
      "object_y: 0, object_z: 0}\n");
  CameraReprojectionViewSummary ts_view;
  ts_view.frame_path    = "unrelated.png";
  ts_view.view_index    = 999;
  ts_view.timestamp_ns  = 424242;
  const auto ts_match = match_reprojection_view_to_observation(ts_view, ts_doc);
  if (ts_match.kind != CameraOverlayAssociationKind::Timestamp) {
    return fail("timestamp_ns fallback expected");
  }

  CameraReprojectionViewSummary missing_view;
  missing_view.frame_path = "definitely_missing.png";
  missing_view.view_index = 8888;
  const auto none_match =
      match_reprojection_view_to_observation(missing_view, sample_obs);
  if (none_match.kind != CameraOverlayAssociationKind::None ||
      none_match.observation_index) {
    return fail("no match should return None");
  }

  const auto camera_bundle = load_artifact_bundle_summary(
      root / "examples/artifacts/camera_calibrate_minimal");
  if (!camera_bundle.camera) {
    return fail("camera sample bundle required");
  }
  std::size_t matched = 0;
  for (const auto& reproj_view : camera_bundle.camera->views) {
    const auto m =
        match_reprojection_view_to_observation(reproj_view, sample_obs);
    if (m.observation_index) {
      ++matched;
    }
  }
  if (matched < 3) {
    return fail("expected at least 3 sample reproj/observation matches");
  }

  std::cout << "[pass] unit_camera_overlay_association\n";
  return 0;
}
