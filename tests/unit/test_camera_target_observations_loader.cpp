// unit test for GUI target_observations loader (MSCAL_WITH_GUI builds only).

#include <filesystem>
#include <fstream>
#include <iostream>
#include <string>

#include "workbench/artifact_bundle_loader.hpp"
#include "workbench/camera_target_observations_loader.hpp"

namespace {

int fail(const std::string& msg) {
  std::cerr << "[fail] " << msg << '\n';
  return 1;
}

}  // namespace

int main(int argc, char** argv) {
  if (argc < 2) {
    std::cerr << "usage: unit_camera_target_observations_loader <repo_root>\n";
    return 2;
  }

  using mscal::gui::workbench::load_camera_target_observations;
  using mscal::gui::workbench::load_artifact_bundle_summary;
  using mscal::gui::workbench::target_observations_load_ok;
  using mscal::gui::workbench::total_corner_count;
  using mscal::gui::workbench::summarize_observations_vs_reprojection;

  const std::filesystem::path root = argv[1];
  const auto sample =
      root / "examples/artifacts/camera_target_observations_minimal" /
      "target_observations.yaml";

  const auto doc = load_camera_target_observations(sample);
  if (!target_observations_load_ok(doc)) {
    return fail("sample target_observations should load");
  }
  if (doc.schema != "mscal.target_observations.v1") {
    return fail("schema mismatch");
  }
  if (doc.sensor_id != "camera:cam0") {
    return fail("sensor_id mismatch");
  }
  if (doc.detector_name != "opencv_checkerboard") {
    return fail("detector_name mismatch");
  }
  if (doc.frames.size() != 3) {
    return fail("expected 3 frames");
  }
  if (total_corner_count(doc) != 9) {
    return fail("expected 9 total corners");
  }

  const auto missing = load_camera_target_observations(root / "missing.yaml");
  if (target_observations_load_ok(missing)) {
    return fail("missing file should fail");
  }

  const auto bad_schema_dir =
      std::filesystem::temp_directory_path() / "mscal_unit_bad_schema.yaml";
  {
    std::ofstream out(bad_schema_dir);
    out << "schema: wrong.schema.v0\nobservations: []\n";
  }
  const auto bad_schema = load_camera_target_observations(bad_schema_dir);
  std::filesystem::remove(bad_schema_dir);
  if (target_observations_load_ok(bad_schema)) {
    return fail("wrong schema should fail");
  }

  const auto dup_dir =
      std::filesystem::temp_directory_path() / "mscal_unit_dup_corner.yaml";
  {
    std::ofstream out(dup_dir);
    out << "schema: mscal.target_observations.v1\n"
           "observations:\n"
           "  - frame_index: 0\n"
           "    frame_path: a.png\n"
           "    success: true\n"
           "    corners:\n"
           "      - {id: 0, row: 0, col: 0, image_x: 1, image_y: 2, object_x: 0, "
           "object_y: 0, object_z: 0}\n"
           "      - {id: 0, row: 0, col: 1, image_x: 3, image_y: 4, object_x: 0, "
           "object_y: 0, object_z: 0}\n";
  }
  const auto dup = load_camera_target_observations(dup_dir);
  std::filesystem::remove(dup_dir);
  if (target_observations_load_ok(dup)) {
    return fail("duplicate corner id should fail load");
  }
  if (dup.errors.empty()) {
    return fail("duplicate corner id should produce error");
  }

  const auto camera_bundle = load_artifact_bundle_summary(
      root / "examples/artifacts/camera_calibrate_minimal");
  if (camera_bundle.camera) {
    const auto assoc = summarize_observations_vs_reprojection(
        doc, camera_bundle.camera->views);
    if (assoc.matched_by_frame_path < 3) {
      return fail("expected basename matches for sample vs camera reproj");
    }
  }

  std::cout << "[pass] unit_camera_target_observations_loader\n";
  return 0;
}
