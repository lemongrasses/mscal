// The oldest two formats that the program says it reads (KI-44), each from a file that the old program wrote:
// tests/fixtures/old_formats/README.md. Simulated content.

#include <gtest/gtest.h>

#include <fstream>

#include "mscal/core/ids.hpp"
#include "mscal/data/dataset_reader.hpp"
#include "mscal/devices/recording_check.hpp"
#include "mscal/engine/engine.hpp"
#include "tree_path.hpp"

namespace mscal {
namespace {

namespace fs = std::filesystem;
using model::Json;

const fs::path kOld = fs::path(mscal::testing::tree_path(MSCAL_FIXTURES_DIR)) / "old_formats";

Json parsed(const fs::path& p) {
  std::ifstream in(p);
  return Json::parse(in);
}

class OldFormats : public ::testing::Test {
 protected:
  void SetUp() override {
    base_ = fs::temp_directory_path() / ("mscal_old_formats_" + new_id("t"));
    fs::create_directories(base_);
    engine_ = engine::Engine::create_workspace(base_ / "ws", "old", model::WorkspaceKind::Project).value();
    cam_ = engine_->add_sensor("cam0", model::SensorRole::Camera).value().id;
    imu_ = engine_->add_sensor("imu0", model::SensorRole::Imu).value().id;
  }
  void TearDown() override {
    engine_.reset();
    fs::remove_all(base_);
  }
  fs::path base_;
  std::unique_ptr<engine::Engine> engine_;
  std::string cam_, imu_;
};

TEST_F(OldFormats, ACalibrationExportOfVersion1IsImported) {
  const fs::path file = kOld / "calibration_export_v1.json";
  const Json doc = parsed(file);
  ASSERT_EQ(doc["schema"], "mscal.calibration_export.v1");
  for (const char* format : {"auto", "mscal_json"}) {
    SCOPED_TRACE(format);
    engine::ParameterImport pi;
    pi.kind = "camera_intrinsics";
    pi.sensors = {cam_};
    pi.file = file;
    pi.format = format;
    pi.source_type = "prior_system";
    const auto p = engine_->import_parameters(pi);
    ASSERT_TRUE(p.ok()) << p.error().to_string();
    EXPECT_EQ(p.value().source.format, "mscal_json");
    const Json& v = p.value().values;
    EXPECT_EQ(v["intrinsics"], doc["result"]["intrinsics"]);
    EXPECT_EQ(v["distortion"], doc["result"]["distortion"]);
    EXPECT_EQ(v["width"], 640);
    EXPECT_EQ(v["height"], 480);
    // The camera the pictures were drawn with: fx = fy = 500, cx = 320, cy = 240.
    EXPECT_NEAR(v["intrinsics"]["fx"].get<double>(), 500.0, 5.0);
    EXPECT_NEAR(v["intrinsics"]["cy"].get<double>(), 240.0, 5.0);
    const std::string origin = p.value().frames["origin"];
    EXPECT_NE(origin.find(doc["provenance"]["run_id"].get<std::string>()), std::string::npos) << origin;
    EXPECT_NE(origin.find("Adopted"), std::string::npos) << origin;
  }
}

TEST_F(OldFormats, ARecordingWithACaptureManifestOfVersion1IsReadCheckedAndImported) {
  const fs::path rec = base_ / "capture_v1";  // a copy: the check takes the folder's lock for a moment
  fs::copy(kOld / "capture_v1", rec, fs::copy_options::recursive);
  const Json manifest = parsed(rec / "capture.json");
  ASSERT_EQ(manifest["schema"], "mscal.capture/1");
  ASSERT_FALSE(manifest.contains("state"));  // that came with version 2: a version 1 was written at the end, so it counts as complete
  EXPECT_EQ(devices::capture_state(rec), "complete");
  EXPECT_FALSE(devices::needs_recovery(rec));
  const auto check = devices::check_recording(rec);
  ASSERT_TRUE(check.ok()) << check.error().to_string();
  EXPECT_TRUE(check.value().ok()) << (check.value().problems.empty() ? "" : check.value().problems.front());
  EXPECT_EQ(check.value().schema, "mscal.capture/1");
  EXPECT_EQ(check.value().state, "complete");

  const auto reader = data::open_reader("auto", rec);
  ASSERT_TRUE(reader.ok()) << reader.error().to_string();
  engine::DatasetImport imp;
  imp.path = rec;
  imp.bindings = {{"cam0", cam_}, {"imu0", imu_}};
  const auto d = engine_->import_dataset(imp);
  ASSERT_TRUE(d.ok()) << d.error().to_string();
  const auto preview = engine::inspect_dataset(rec);
  ASSERT_TRUE(preview.ok()) << preview.error().to_string();
  std::map<std::string, std::size_t> counts;
  for (const auto& s : preview.value().streams) counts[s.name] = s.count;
  for (const auto& s : manifest["streams"]) {
    const std::string name = s["name"];
    EXPECT_EQ(counts[name], s["written"].get<std::size_t>()) << name;
    EXPECT_EQ(check.value().streams.at(name).rows, s["written"].get<std::size_t>()) << name;
  }
  EXPECT_EQ(counts["cam0"], 4u);
  EXPECT_EQ(counts["imu0"], 40u);
}

}  // namespace
}  // namespace mscal
