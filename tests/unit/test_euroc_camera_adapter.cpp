// Unit tests for adapters/euroc_camera (M5ak).

#include "check_macros.hpp"

#include <filesystem>
#include <fstream>
#include <string>

#include "mscal/adapters/common/camera_adapter_registry.hpp"
#include "mscal/adapters/common/camera_data_source_config.hpp"
#include "mscal/adapters/common/camera_diagnostics_builder.hpp"
#include "mscal/adapters/common/camera_dataset_reader.hpp"
#include "mscal/adapters/camera_image_folder/camera_image_folder_reader.hpp"
#include "mscal/adapters/euroc_camera/euroc_camera_reader.hpp"
#include "mscal/core/error_codes.hpp"

using mscal::ErrorCode;
using mscal::adapters::camera_image_folder::register_camera_image_folder_adapter;
using mscal::adapters::camera_image_folder::sniff_camera_image_folder;
using mscal::adapters::common::CameraAdapterRegistry;
using mscal::adapters::common::CameraDataSourceConfig;
using mscal::adapters::common::build_camera_diagnostics;
using mscal::adapters::common::load_camera_dataset;
using mscal::adapters::euroc_camera::EurocCameraReader;
using mscal::adapters::euroc_camera::register_euroc_camera_adapter;
using mscal::adapters::euroc_camera::sniff_euroc_camera;

namespace fs = std::filesystem;

namespace {

constexpr const char* kFixtureCam0 =
    "tests/fixtures/euroc/euroc_camera_minimal/mav0/cam0";

fs::path repo_root() {
  const fs::path here = fs::path{__FILE__}.parent_path();
  return fs::absolute(here / ".." / "..");
}

fs::path fixture_cam0() { return repo_root() / kFixtureCam0; }

fs::path make_temp_dir(const char* suffix) {
  const auto base = fs::temp_directory_path() /
                    (std::string{"mscal_euroc_cam_"} + suffix);
  std::error_code ec;
  fs::create_directories(base, ec);
  return base;
}

void write_text(const fs::path& p, const std::string& body) {
  std::ofstream f{p};
  f << body;
}

void touch(const fs::path& p) {
  std::ofstream f{p, std::ios::binary};
  f.put('x');
}

CameraDataSourceConfig cfg_for(const fs::path& dir, const char* fmt = "auto") {
  CameraDataSourceConfig cfg;
  cfg.input_path       = dir;
  cfg.sensor_id        = "cam0";
  cfg.requested_format = fmt;
  return cfg;
}

bool warning_contains(const std::vector<std::string>& w, const char* sub) {
  for (const auto& s : w) {
    if (s.find(sub) != std::string::npos) return true;
  }
  return false;
}

void setup_minimal_euroc_dir(const fs::path& cam_dir) {
  const fs::path data_dir = cam_dir / "data";
  fs::create_directories(data_dir);
  write_text(cam_dir / "data.csv",
             "#timestamp [ns],filename\n"
             "1000,a.png\n"
             "2000,b.png\n"
             "3000,c.png\n");
  touch(data_dir / "a.png");
  touch(data_dir / "b.png");
  touch(data_dir / "c.png");
}

}  // namespace

int main() {
  const fs::path fixture = fixture_cam0();
  EurocCameraReader reader;

  // 1. format_name
  MSCAL_CHECK_EQ(reader.format_name(), "euroc_camera");

  // 2. sniff positive on committed fixture
  MSCAL_CHECK(sniff_euroc_camera(fixture));
  MSCAL_CHECK(reader.sniff(fixture));

  // 3. sniff negative on plain image folder
  {
    const auto dir = make_temp_dir("plain_folder");
    touch(dir / "frame.png");
    MSCAL_CHECK(!sniff_euroc_camera(dir));
    MSCAL_CHECK(!reader.sniff(dir));
    MSCAL_CHECK(sniff_camera_image_folder(dir));
    fs::remove_all(dir);
  }

  // 4–6. valid fixture loads 3 frames, timestamps, paths
  {
    auto loaded = reader.read(cfg_for(fixture, "euroc_camera"));
    MSCAL_CHECK(loaded.ok());
    const auto& ds = loaded.value();
    MSCAL_CHECK_EQ(ds.frames.size(), std::size_t{3});
    MSCAL_CHECK_EQ(ds.frames[0].t.nanoseconds(), 1403708994187836928LL);
    MSCAL_CHECK_EQ(ds.frames[1].t.nanoseconds(), 1403708994237837056LL);
    MSCAL_CHECK_EQ(ds.frames[2].t.nanoseconds(), 1403708994287836928LL);
    MSCAL_CHECK(ds.frames[0].image.path.find("/data/1403708994187836928.png") !=
                std::string::npos);
    MSCAL_CHECK_EQ(ds.metadata.adapter_name, "euroc_camera");
    MSCAL_CHECK_EQ(ds.metadata.detected_format, "euroc_camera");
    MSCAL_CHECK(ds.metadata.timestamp_source.has_value());
    MSCAL_CHECK_EQ(*ds.metadata.timestamp_source, "euroc_data_csv");
    MSCAL_CHECK(!warning_contains(ds.metadata.warnings, "timestamps_not_provided"));

    const auto diag = build_camera_diagnostics(ds, ds.metadata);
    MSCAL_CHECK(diag.timestamps_provided);
    MSCAL_CHECK(!diag.timestamps_placeholder);
    MSCAL_CHECK(diag.median_dt_s > 0.0);
    MSCAL_CHECK(diag.sample_rate_hz > 0.0);
  }

  // 7. duplicate timestamp rejects
  {
    const auto dir = make_temp_dir("dup_ts");
    setup_minimal_euroc_dir(dir);
    write_text(dir / "data.csv",
               "#timestamp [ns],filename\n"
               "1000,a.png\n"
               "1000,b.png\n");
    auto r = reader.read(cfg_for(dir));
    MSCAL_CHECK(!r.ok());
    MSCAL_CHECK_EQ(r.code(), ErrorCode::DatasetError);
    fs::remove_all(dir);
  }

  // 8. non-monotonic timestamp rejects
  {
    const auto dir = make_temp_dir("non_mono");
    setup_minimal_euroc_dir(dir);
    write_text(dir / "data.csv",
               "#timestamp [ns],filename\n"
               "3000,a.png\n"
               "2000,b.png\n");
    auto r = reader.read(cfg_for(dir));
    MSCAL_CHECK(!r.ok());
    fs::remove_all(dir);
  }

  // 9. missing image rejects
  {
    const auto dir = make_temp_dir("missing_img");
    const fs::path data_dir = dir / "data";
    fs::create_directories(data_dir);
    write_text(dir / "data.csv",
               "#timestamp [ns],filename\n"
               "1000,missing.png\n");
    auto r = reader.read(cfg_for(dir));
    MSCAL_CHECK(!r.ok());
    MSCAL_CHECK(r.error().message().find("missing image") != std::string::npos);
    fs::remove_all(dir);
  }

  // 10. missing filename column rejects
  {
    const auto dir = make_temp_dir("no_filename_col");
    const fs::path data_dir = dir / "data";
    fs::create_directories(data_dir);
    write_text(dir / "data.csv", "#timestamp [ns],not_filename\n1000,a.png\n");
    touch(data_dir / "a.png");
    auto r = reader.read(cfg_for(dir));
    MSCAL_CHECK(!r.ok());
    MSCAL_CHECK(r.error().message().find("filename") != std::string::npos);
    fs::remove_all(dir);
  }

  // 11. orphan image warns
  {
    const auto dir = make_temp_dir("orphan");
    setup_minimal_euroc_dir(dir);
    touch(dir / "data" / "orphan_only.png");
    auto loaded = reader.read(cfg_for(dir));
    MSCAL_CHECK(loaded.ok());
    MSCAL_CHECK(warning_contains(loaded.value().metadata.warnings,
                                 "orphan_image_files"));
    fs::remove_all(dir);
  }

  // 12. auto registry chooses euroc_camera before image_folder
  {
    CameraAdapterRegistry reg;
    register_euroc_camera_adapter(reg);
    register_camera_image_folder_adapter(reg);
    auto loaded = load_camera_dataset(reg, cfg_for(fixture, "auto"));
    MSCAL_CHECK(loaded.ok());
    MSCAL_CHECK_EQ(loaded.value().metadata.detected_format, "euroc_camera");
    MSCAL_CHECK_EQ(loaded.value().frames.size(), std::size_t{3});
  }

  return 0;
}
