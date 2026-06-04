// unit test for GUI camera image path resolution (MSCAL_WITH_GUI only).

#include <filesystem>
#include <fstream>
#include <iostream>
#include <string>

#include "workbench/camera_image_loader.hpp"

namespace {

int fail(const std::string& msg) {
  std::cerr << "[fail] " << msg << '\n';
  return 1;
}

}  // namespace

int main(int argc, char** argv) {
  if (argc < 2) {
    std::cerr << "usage: unit_camera_image_loader <repo_root>\n";
    return 2;
  }

  using mscal::gui::workbench::resolve_camera_image_path;

  const std::filesystem::path root = argv[1];
  const auto image_dir =
      root / "examples/artifacts/camera_overlay_minimal/images";

  {
    const auto r =
        resolve_camera_image_path(image_dir, "frame_a.png");
    if (!r.ok) {
      return fail("relative frame_path should resolve: " + r.error);
    }
    if (r.match_kind != "relative") {
      return fail("expected relative match for frame_a.png");
    }
    if (r.path.filename() != "frame_a.png") {
      return fail("resolved path basename mismatch (relative)");
    }
  }

  {
    const auto r = resolve_camera_image_path(
        image_dir, "/data/sample/frame_b_worst.png");
    if (!r.ok) {
      return fail("basename fallback should resolve: " + r.error);
    }
    if (r.match_kind != "basename") {
      return fail("expected basename match for absolute frame_path");
    }
    if (r.path.filename() != "frame_b_worst.png") {
      return fail("basename resolved wrong file");
    }
  }

  {
    const auto r =
        resolve_camera_image_path(image_dir, "missing_frame_xyz.png");
    if (r.ok) {
      return fail("missing image should not resolve");
    }
    if (r.error.empty()) {
      return fail("missing image should set error message");
    }
    if (r.attempted.empty()) {
      return fail("missing image should record attempted paths");
    }
  }

  const auto tmp = std::filesystem::temp_directory_path() /
                   "mscal_unit_camera_image_loader_abs.png";
  {
    std::ofstream out(tmp, std::ios::binary);
    out << "not a real png";
  }
  {
    const auto r =
        resolve_camera_image_path(image_dir, tmp.string());
    if (!r.ok) {
      return fail("existing absolute path should resolve: " + r.error);
    }
    if (r.match_kind != "absolute") {
      return fail("expected absolute match policy");
    }
  }
  std::error_code ec;
  std::filesystem::remove(tmp, ec);

  std::cout << "[pass] unit_camera_image_loader\n";
  return 0;
}
