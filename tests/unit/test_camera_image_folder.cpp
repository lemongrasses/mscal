// Unit tests for adapters/camera_image_folder (M3b).

#include "check_macros.hpp"

#include <algorithm>
#include <filesystem>
#include <fstream>
#include <string>
#include <vector>

#include "mscal/adapters/camera_image_folder/camera_image_folder_reader.hpp"
#include "mscal/adapters/common/camera_adapter_registry.hpp"
#include "mscal/adapters/common/camera_data_source_config.hpp"
#include "mscal/adapters/common/camera_dataset_reader.hpp"
#include "mscal/core/error_codes.hpp"
#include "mscal/sensors/sensor_id.hpp"

using mscal::ErrorCode;
using mscal::SensorKind;
using mscal::adapters::camera_image_folder::CameraImageFolderReader;
using mscal::adapters::camera_image_folder::register_camera_image_folder_adapter;
using mscal::adapters::camera_image_folder::sniff_camera_image_folder;
using mscal::adapters::common::CameraAdapterRegistry;
using mscal::adapters::common::CameraDataSourceConfig;
using mscal::adapters::common::load_camera_dataset;

namespace fs = std::filesystem;

namespace {

fs::path make_temp_dir(const char* suffix) {
  const auto base = fs::temp_directory_path() /
                    (std::string{"mscal_cam_img_folder_"} + suffix);
  std::error_code ec;
  fs::create_directories(base, ec);
  return base;
}

void touch(const fs::path& p, const char* bytes = "x") {
  std::ofstream f{p, std::ios::binary};
  f.write(bytes, 1);
}

bool contains_warning(const std::vector<std::string>& w, const char* needle) {
  return std::find(w.begin(), w.end(), needle) != w.end();
}

bool warning_contains(const std::vector<std::string>& w, const char* sub) {
  return std::find_if(w.begin(), w.end(), [&](const std::string& s) {
           return s.find(sub) != std::string::npos;
         }) != w.end();
}

void write_sidecar(const fs::path& p, const std::string& body) {
  std::ofstream f{p};
  f << body;
}

CameraDataSourceConfig cfg_for(const fs::path& dir, const char* sensor = "cam0") {
  CameraDataSourceConfig cfg;
  cfg.input_path = dir;
  cfg.sensor_id  = sensor;
  return cfg;
}

}  // namespace

int main() {
  CameraImageFolderReader reader;

  // 1. sniff true for directory with supported images.
  {
    const auto dir = make_temp_dir("sniff_ok");
    touch(dir / "a.png");
    MSCAL_CHECK(sniff_camera_image_folder(dir));
    MSCAL_CHECK(reader.sniff(dir));
    fs::remove_all(dir);
  }

  // 2. sniff false for missing path.
  MSCAL_CHECK(!sniff_camera_image_folder("/nonexistent/mscal_cam_dir_xyz"));

  // 3. sniff false for regular file.
  {
    const auto f = fs::temp_directory_path() / "mscal_cam_img_folder_file.png";
    touch(f);
    MSCAL_CHECK(!sniff_camera_image_folder(f));
    fs::remove(f);
  }

  // 4. sniff false for empty directory.
  {
    const auto dir = make_temp_dir("empty");
    MSCAL_CHECK(!sniff_camera_image_folder(dir));
    fs::remove_all(dir);
  }

  // 5. read rejects missing path.
  {
    CameraDataSourceConfig cfg;
    cfg.input_path = "/nonexistent/mscal_cam_missing_dir";
    cfg.sensor_id  = "cam0";
    auto r = reader.read(cfg);
    MSCAL_CHECK(!r.ok());
    MSCAL_CHECK_EQ(r.code(), ErrorCode::DatasetError);
    MSCAL_CHECK(r.error().message().find("not found") != std::string::npos);
  }

  // 6. read rejects non-directory.
  {
    const auto f = fs::temp_directory_path() / "mscal_cam_img_not_dir.png";
    touch(f);
    CameraDataSourceConfig cfg;
    cfg.input_path = f;
    cfg.sensor_id  = "cam0";
    auto r = reader.read(cfg);
    MSCAL_CHECK(!r.ok());
    MSCAL_CHECK_EQ(r.code(), ErrorCode::DatasetError);
    MSCAL_CHECK(r.error().message().find("not a directory") != std::string::npos);
    fs::remove(f);
  }

  // 7. read rejects directory with no supported images.
  {
    const auto dir = make_temp_dir("no_images");
    touch(dir / "notes.txt", "text");
    CameraDataSourceConfig cfg;
    cfg.input_path = dir;
    cfg.sensor_id  = "cam0";
    auto r = reader.read(cfg);
    MSCAL_CHECK(!r.ok());
    MSCAL_CHECK_EQ(r.code(), ErrorCode::DatasetError);
    MSCAL_CHECK(r.error().message().find("no supported") != std::string::npos);
    fs::remove_all(dir);
  }

  // 8–10. ignored files warning, case-insensitive extensions, sorted order.
  {
    const auto dir = make_temp_dir("mixed");
    touch(dir / "z.PNG");
    touch(dir / "a.JpG");
    touch(dir / "m.bmp");
    touch(dir / "readme.txt", "nope");
    CameraDataSourceConfig cfg;
    cfg.input_path = dir;
    cfg.sensor_id  = "cam42";
    auto r = reader.read(cfg);
    MSCAL_CHECK(r.ok());
    MSCAL_CHECK_EQ(r.value().frames.size(), static_cast<std::size_t>(3));
    MSCAL_CHECK_EQ(*r.value().metadata.frame_count, static_cast<long long>(3));
    MSCAL_CHECK(contains_warning(r.value().metadata.warnings,
                                 "timestamps_not_provided"));
    MSCAL_CHECK(warning_contains(r.value().metadata.warnings, "ignored"));
    MSCAL_CHECK(r.value().frames[0].image.path.find("a.JpG") != std::string::npos ||
                r.value().frames[0].image.path.find("a.jpg") != std::string::npos ||
                r.value().frames[0].image.path.find("a.JpG") != std::string::npos);
    // Sorted by filename: a.JpG, m.bmp, z.PNG
    MSCAL_CHECK(r.value().frames[0].image.path.find("a.") != std::string::npos);
    MSCAL_CHECK(r.value().frames[1].image.path.find("m.bmp") != std::string::npos);
    MSCAL_CHECK(r.value().frames[2].image.path.find("z.") != std::string::npos);
    MSCAL_CHECK(r.value().sensor_id.id() == std::string{"cam42"});
    MSCAL_CHECK(r.value().sensor_id.kind() == SensorKind::Camera);
    MSCAL_CHECK(r.value().metadata.adapter_name ==
                std::string{"camera_image_folder"});
    MSCAL_CHECK(r.value().metadata.detected_format ==
                std::string{"image_folder"});
    fs::remove_all(dir);
  }

  // 11–14. registry explicit + auto resolution.
  {
    CameraAdapterRegistry reg;
    register_camera_image_folder_adapter(reg);
    MSCAL_CHECK(reg.has_adapter("image_folder"));

    const auto dir = make_temp_dir("registry");
    touch(dir / "frame_001.tiff");
    touch(dir / "frame_002.tif");

    CameraDataSourceConfig cfg;
    cfg.input_path       = dir;
    cfg.sensor_id        = "cam0";
    cfg.requested_format = "image_folder";

    auto reader_exp = reg.create_reader(cfg);
    MSCAL_CHECK(reader_exp.ok());
    MSCAL_CHECK(reader_exp.value()->format_name() == std::string{"image_folder"});

    auto loaded = load_camera_dataset(reg, cfg);
    MSCAL_CHECK(loaded.ok());
    MSCAL_CHECK_EQ(loaded.value().frames.size(), static_cast<std::size_t>(2));
    MSCAL_CHECK(loaded.value().frames[0].image.path.find("frame_001") !=
                std::string::npos);
    MSCAL_CHECK(loaded.value().frames[1].image.path.find("frame_002") !=
                std::string::npos);
    MSCAL_CHECK(!loaded.value().frames[0].image.path.empty());

    cfg.requested_format = "auto";
    auto auto_reader = reg.create_reader(cfg);
    MSCAL_CHECK(auto_reader.ok());

    fs::remove_all(dir);
  }

  // ---- M3c timestamp sidecar ------------------------------------------------

  // 2. Canonical filename,t sidecar.
  {
    const auto dir = make_temp_dir("ts_ok");
    touch(dir / "image_0001.png");
    touch(dir / "image_0002.png");
    write_sidecar(dir / "times.csv",
                  "filename,t\n"
                  "image_0001.png,0.0\n"
                  "image_0002.png,0.01\n");
    auto cfg = cfg_for(dir);
    cfg.timestamp_source = std::string{"sidecar_csv"};
    cfg.timestamp_file   = dir / "times.csv";
    auto r = reader.read(cfg);
    MSCAL_CHECK(r.ok());
    MSCAL_CHECK(!contains_warning(r.value().metadata.warnings,
                                 "timestamps_not_provided"));
    MSCAL_CHECK(r.value().metadata.timestamp_source ==
                std::string{"sidecar_csv"});
    MSCAL_CHECK_NEAR(r.value().frames[0].t.seconds(), 0.0, 1e-12);
    MSCAL_CHECK_NEAR(r.value().frames[1].t.seconds(), 0.01, 1e-12);
    fs::remove_all(dir);
  }

  // 3. Header aliases image_path,time_s.
  {
    const auto dir = make_temp_dir("ts_alias");
    touch(dir / "a.png");
    write_sidecar(dir / "t.csv", "image_path,time_s\na.png,1.5\n");
    auto cfg = cfg_for(dir);
    cfg.timestamp_source = "sidecar_csv";
    cfg.timestamp_file   = dir / "t.csv";
    auto r = reader.read(cfg);
    MSCAL_CHECK(r.ok());
    MSCAL_CHECK_NEAR(r.value().frames[0].t.seconds(), 1.5, 1e-12);
    fs::remove_all(dir);
  }

  // 4. timestamp_ns header.
  {
    const auto dir = make_temp_dir("ts_ns");
    touch(dir / "f.png");
    write_sidecar(dir / "t.csv", "filename,timestamp_ns\nf.png,42\n");
    auto cfg = cfg_for(dir);
    cfg.timestamp_source = "sidecar_csv";
    cfg.timestamp_file   = dir / "t.csv";
    auto r = reader.read(cfg);
    MSCAL_CHECK(r.ok());
    MSCAL_CHECK_EQ(r.value().frames[0].t.nanoseconds(), static_cast<long long>(42));
    fs::remove_all(dir);
  }

  // 5–6. Trim whitespace; orphan sidecar row warning.
  {
    const auto dir = make_temp_dir("ts_trim");
    touch(dir / "a.png");
    write_sidecar(dir / "t.csv",
                  " filename , t \n"
                  " a.png , 0.5 \n"
                  " orphan.png , 9.9 \n");
    auto cfg = cfg_for(dir);
    cfg.timestamp_source = "sidecar_csv";
    cfg.timestamp_file   = dir / "t.csv";
    auto r = reader.read(cfg);
    MSCAL_CHECK(r.ok());
    MSCAL_CHECK_NEAR(r.value().frames[0].t.seconds(), 0.5, 1e-12);
    MSCAL_CHECK(warning_contains(r.value().metadata.warnings, "sidecar row"));
    fs::remove_all(dir);
  }

  // 7–8. Basename and relative-style path keys in sidecar.
  {
    const auto dir = make_temp_dir("ts_rel");
    touch(dir / "image_0001.png");
    write_sidecar(dir / "t.csv",
                  "filename,t\n"
                  "image_0001.png,1.0\n"
                  "./image_0001.png,1.0\n");
    auto cfg = cfg_for(dir);
    cfg.timestamp_source = std::string{"sidecar_csv"};
    cfg.timestamp_file   = dir / "t.csv";
    // Duplicate filename in sidecar should fail before read completes.
    MSCAL_CHECK(!reader.read(cfg).ok());

    write_sidecar(dir / "t.csv", "filename,t\nimage_0001.png,2.0\n");
    auto r = reader.read(cfg);
    MSCAL_CHECK(r.ok());
    MSCAL_CHECK_NEAR(r.value().frames[0].t.seconds(), 2.0, 1e-12);
    fs::remove_all(dir);
  }

  // 9. sidecar_csv without timestamp_file.
  {
    const auto dir = make_temp_dir("ts_nofile");
    touch(dir / "a.png");
    auto cfg = cfg_for(dir);
    cfg.timestamp_source = std::string{"sidecar_csv"};
    auto r = reader.read(cfg);
    MSCAL_CHECK(!r.ok());
    MSCAL_CHECK_EQ(r.code(), ErrorCode::InvalidArgument);
    fs::remove_all(dir);
  }

  // 10. Missing sidecar file.
  {
    const auto dir = make_temp_dir("ts_missing");
    touch(dir / "a.png");
    auto cfg = cfg_for(dir);
    cfg.timestamp_source = "sidecar_csv";
    cfg.timestamp_file   = dir / "no_such.csv";
    auto r = reader.read(cfg);
    MSCAL_CHECK(!r.ok());
    MSCAL_CHECK_EQ(r.code(), ErrorCode::DatasetError);
    fs::remove_all(dir);
  }

  // 11–13. Bad header / columns.
  {
    const auto dir = make_temp_dir("ts_badhdr");
    touch(dir / "a.png");
    write_sidecar(dir / "t.csv", "only_one_col\nx\n");
    auto cfg = cfg_for(dir);
    cfg.timestamp_source = "sidecar_csv";
    cfg.timestamp_file   = dir / "t.csv";
    MSCAL_CHECK(!reader.read(cfg).ok());

    write_sidecar(dir / "t.csv", "filename\na.png\n");
    MSCAL_CHECK(!reader.read(cfg).ok());

    write_sidecar(dir / "t.csv", "filename,t\na.png,not_a_number\n");
    auto r = reader.read(cfg);
    MSCAL_CHECK(!r.ok());
    MSCAL_CHECK(r.error().message().find("non-numeric") != std::string::npos);
    fs::remove_all(dir);
  }

  // 15–16. Duplicate filename / timestamp.
  {
    const auto dir = make_temp_dir("ts_dup");
    touch(dir / "a.png");
    touch(dir / "b.png");
    write_sidecar(dir / "t.csv",
                  "filename,t\na.png,0\na.png,1\n");
    auto cfg = cfg_for(dir);
    cfg.timestamp_source = "sidecar_csv";
    cfg.timestamp_file   = dir / "t.csv";
    MSCAL_CHECK(!reader.read(cfg).ok());

    write_sidecar(dir / "t.csv",
                  "filename,t\na.png,0\nb.png,0\n");
    MSCAL_CHECK(!reader.read(cfg).ok());
    fs::remove_all(dir);
  }

  // 17. Non-monotonic in sorted frame order.
  {
    const auto dir = make_temp_dir("ts_nonmono");
    touch(dir / "a.png");
    touch(dir / "b.png");
    write_sidecar(dir / "t.csv",
                  "filename,t\na.png,0.02\nb.png,0.01\n");
    auto cfg = cfg_for(dir);
    cfg.timestamp_source = "sidecar_csv";
    cfg.timestamp_file   = dir / "t.csv";
    auto r = reader.read(cfg);
    MSCAL_CHECK(!r.ok());
    MSCAL_CHECK(r.error().message().find("non-monotonic") != std::string::npos);
    fs::remove_all(dir);
  }

  // 18. Missing timestamp for accepted image.
  {
    const auto dir = make_temp_dir("ts_missimg");
    touch(dir / "a.png");
    touch(dir / "b.png");
    write_sidecar(dir / "t.csv", "filename,t\na.png,0\n");
    auto cfg = cfg_for(dir);
    cfg.timestamp_source = "sidecar_csv";
    cfg.timestamp_file   = dir / "t.csv";
    auto r = reader.read(cfg);
    MSCAL_CHECK(!r.ok());
    MSCAL_CHECK(r.error().message().find("missing timestamp") != std::string::npos);
    fs::remove_all(dir);
  }

  // 19. Unsupported timestamp_source.
  {
    const auto dir = make_temp_dir("ts_badsrc");
    touch(dir / "a.png");
    auto cfg = cfg_for(dir);
    cfg.timestamp_source = "from_filename";
    auto r = reader.read(cfg);
    MSCAL_CHECK(!r.ok());
    MSCAL_CHECK_EQ(r.code(), ErrorCode::InvalidArgument);
    fs::remove_all(dir);
  }

  // 20–21. Registry with sidecar still works.
  {
    CameraAdapterRegistry reg;
    register_camera_image_folder_adapter(reg);
    const auto dir = make_temp_dir("ts_reg");
    touch(dir / "f.png");
    write_sidecar(dir / "t.csv", "filename,t\nf.png,3.0\n");
    CameraDataSourceConfig cfg;
    cfg.input_path       = dir;
    cfg.sensor_id        = "cam0";
    cfg.requested_format = "image_folder";
    cfg.timestamp_source = "sidecar_csv";
    cfg.timestamp_file   = dir / "t.csv";
    auto loaded = load_camera_dataset(reg, cfg);
    MSCAL_CHECK(loaded.ok());
    MSCAL_CHECK_NEAR(loaded.value().frames[0].t.seconds(), 3.0, 1e-12);
    cfg.requested_format = "auto";
    MSCAL_CHECK(reg.create_reader(cfg).ok());
    fs::remove_all(dir);
  }

  MSCAL_TEST_REPORT("camera_image_folder");
}
