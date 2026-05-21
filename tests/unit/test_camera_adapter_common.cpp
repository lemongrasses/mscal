// Unit tests for the M3a camera dataset adapter abstraction.
// The fake_camera adapter exists only in this translation unit.

#include "check_macros.hpp"

#include <algorithm>
#include <filesystem>
#include <fstream>
#include <memory>
#include <string>
#include <vector>

#include "mscal/adapters/common/camera_adapter_metadata.hpp"
#include "mscal/adapters/common/camera_adapter_registry.hpp"
#include "mscal/adapters/common/camera_data_source_config.hpp"
#include "mscal/adapters/common/camera_dataset.hpp"
#include "mscal/adapters/common/camera_dataset_reader.hpp"
#include "mscal/core/error_codes.hpp"
#include "mscal/sensors/sensor_id.hpp"
#include "mscal/time/timestamp.hpp"

using mscal::CameraFrame;
using mscal::ErrorCode;
using mscal::ImageRef;
using mscal::SensorId;
using mscal::SensorKind;
using mscal::Timestamp;
using mscal::adapters::common::CameraAdapterRegistry;
using mscal::adapters::common::CameraDataSourceConfig;
using mscal::adapters::common::CameraDataset;
using mscal::adapters::common::ICameraDatasetReader;
using mscal::adapters::common::load_camera_dataset;

namespace {

bool contains(const std::vector<std::string>& v, const std::string& s) {
  return std::find(v.begin(), v.end(), s) != v.end();
}

std::string write_temp_marker(const char* name) {
  const auto path = std::filesystem::temp_directory_path() /
                    (std::string{"mscal_cam_adapter_"} + name);
  std::ofstream f{path};
  f << "FAKE_CAMERA\n";
  f.close();
  return path.string();
}

class FakeCameraReader : public ICameraDatasetReader {
 public:
  ::mscal::Expected<CameraDataset> read(
      const CameraDataSourceConfig& config) override {
    CameraDataset ds;
    ds.sensor_id = SensorId{SensorKind::Camera, config.sensor_id};
    ds.metadata.adapter_name     = "fake_camera";
    ds.metadata.detected_format  = "fake_camera";
    ds.metadata.input_path       = config.input_path.string();
    ds.metadata.frame_count      = 3;
    ds.metadata.warnings         = {"fake adapter: no images loaded"};
    ds.metadata.rejection_reasons = {"frame_3: synthetic skip example"};

    for (int i = 0; i < 3; ++i) {
      CameraFrame frame;
      frame.camera_id = ds.sensor_id;
      frame.t         = Timestamp::from_seconds(static_cast<double>(i) * 0.1);
      frame.image.path =
          (config.input_path / ("frame_" + std::to_string(i) + ".png"))
              .string();
      ds.frames.push_back(frame);
    }
    return ds;
  }

  bool sniff(const std::filesystem::path& input_path) const override {
    if (input_path.extension() == ".fake_camera") return true;
    std::ifstream in{input_path};
    if (!in) return false;
    std::string line;
    return static_cast<bool>(std::getline(in, line)) &&
           line.find("FAKE_CAMERA") != std::string::npos;
  }

  std::string format_name() const override { return "fake_camera"; }
};

void register_fake_camera_adapter(CameraAdapterRegistry& registry) {
  registry.register_adapter(CameraAdapterRegistry::Entry{
      "fake_camera",
      []() { return std::make_unique<FakeCameraReader>(); },
      [](const std::filesystem::path& p) {
        FakeCameraReader r;
        return r.sniff(p);
      },
      "test-only fake camera adapter (not linked in production CLI)"});
}

}  // namespace

int main() {
  // Empty registry: only "auto", no concrete adapters.
  {
    CameraAdapterRegistry reg;
    const auto fmts = reg.supported_formats();
    MSCAL_CHECK_EQ(fmts.size(), static_cast<std::size_t>(1));
    MSCAL_CHECK(fmts[0] == std::string{"auto"});
    MSCAL_CHECK(!reg.has_adapter("fake_camera"));

    CameraDataSourceConfig cfg;
    cfg.input_path       = "/tmp/unused";
    cfg.requested_format = "image_folder";
    auto r = reg.create_reader(cfg);
    MSCAL_CHECK(!r.ok());
    MSCAL_CHECK_EQ(r.code(), ErrorCode::InvalidArgument);
    MSCAL_CHECK(r.error().message().find("image_folder") != std::string::npos);
    MSCAL_CHECK(r.error().message().find("auto") != std::string::npos);
  }

  // Explicit fake_camera after registration.
  {
    CameraAdapterRegistry reg;
    register_fake_camera_adapter(reg);
    const auto fmts = reg.supported_formats();
    MSCAL_CHECK(contains(fmts, std::string{"auto"}));
    MSCAL_CHECK(contains(fmts, std::string{"fake_camera"}));
    MSCAL_CHECK(reg.has_adapter("fake_camera"));

    const std::string path = write_temp_marker("dataset.fake_camera");
    CameraDataSourceConfig cfg;
    cfg.input_path       = path;
    cfg.sensor_id        = "cam0";
    cfg.requested_format = "fake_camera";

    auto reader = reg.create_reader(cfg);
    MSCAL_CHECK(reader.ok());
    MSCAL_CHECK(reader.value()->format_name() == std::string{"fake_camera"});

    auto loaded = load_camera_dataset(reg, cfg);
    MSCAL_CHECK(loaded.ok());
    MSCAL_CHECK_EQ(loaded.value().frames.size(), static_cast<std::size_t>(3));
    MSCAL_CHECK(loaded.value().sensor_id.id() == std::string{"cam0"});
    MSCAL_CHECK(loaded.value().sensor_id.kind() == SensorKind::Camera);
    MSCAL_CHECK(loaded.value().metadata.adapter_name ==
                std::string{"fake_camera"});
    MSCAL_CHECK(loaded.value().metadata.frame_count.has_value());
    MSCAL_CHECK_EQ(*loaded.value().metadata.frame_count,
                   static_cast<long long>(3));
    MSCAL_CHECK(!loaded.value().metadata.warnings.empty());
    MSCAL_CHECK(!loaded.value().metadata.rejection_reasons.empty());
    MSCAL_CHECK(loaded.value().frames[0].image.path.find("frame_0.png") !=
                std::string::npos);

    std::filesystem::remove(path);
  }

  // Auto mode uses sniffer.
  {
    CameraAdapterRegistry reg;
    register_fake_camera_adapter(reg);
    const std::string path = write_temp_marker("auto.fake_camera");
    CameraDataSourceConfig cfg;
    cfg.input_path       = path;
    cfg.sensor_id        = "cam0";
    cfg.requested_format = "auto";
    auto reader = reg.create_reader(cfg);
    MSCAL_CHECK(reader.ok());
    std::filesystem::remove(path);
  }

  // Auto mode fails cleanly when nothing sniffs.
  {
    CameraAdapterRegistry reg;
    register_fake_camera_adapter(reg);
    const auto path =
        (std::filesystem::temp_directory_path() / "mscal_cam_no_sniff.bin")
            .string();
    {
      std::ofstream out{path};
      out << "not a camera dataset\n";
    }
    CameraDataSourceConfig cfg;
    cfg.input_path       = path;
    cfg.requested_format = "auto";
    auto r = reg.create_reader(cfg);
    MSCAL_CHECK(!r.ok());
    MSCAL_CHECK_EQ(r.code(), ErrorCode::InvalidArgument);
    MSCAL_CHECK(r.error().message().find("could not auto-detect") !=
                std::string::npos);
    std::filesystem::remove(path);
  }

  // Missing input → DatasetError.
  {
    CameraAdapterRegistry reg;
    register_fake_camera_adapter(reg);
    CameraDataSourceConfig cfg;
    cfg.input_path       = "/nonexistent/mscal_camera_dataset.fake_camera";
    cfg.requested_format = "fake_camera";
    auto r = load_camera_dataset(reg, cfg);
    MSCAL_CHECK(!r.ok());
    MSCAL_CHECK_EQ(r.code(), ErrorCode::DatasetError);
  }

  // Empty registry + auto.
  {
    CameraAdapterRegistry reg;
    CameraDataSourceConfig cfg;
    cfg.input_path       = write_temp_marker("empty.fake_camera");
    cfg.requested_format = "auto";
    auto r = reg.create_reader(cfg);
    MSCAL_CHECK(!r.ok());
    MSCAL_CHECK(r.error().message().find("no camera adapters registered") !=
                std::string::npos);
    std::filesystem::remove(cfg.input_path);
  }

  MSCAL_TEST_REPORT("camera_adapter_common");
}
