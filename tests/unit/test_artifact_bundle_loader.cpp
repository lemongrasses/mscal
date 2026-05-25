// unit test for GUI artifact bundle loader (MSCAL_WITH_GUI builds only).

#include <cstdlib>
#include <filesystem>
#include <iostream>
#include <string>

#include "workbench/artifact_bundle_loader.hpp"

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
  if (check_bundle(imu, mscal::gui::workbench::ArtifactBundleType::
                            ImuCalibrate) != 0) {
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
