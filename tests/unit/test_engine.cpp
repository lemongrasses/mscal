// Engine workflow tests on a rendered synthetic dataset (known intrinsics, no distortion).

#include <gtest/gtest.h>

#include <cmath>
#include <cstdio>
#include <limits>
#include <fstream>
#include <functional>
#include <optional>

#include <opencv2/imgcodecs.hpp>

#include "mscal/core/fs.hpp"
#include "mscal/core/ids.hpp"
#include "mscal/engine/camera_imu_capture.hpp"
#include "mscal/engine/engine.hpp"
#include "mscal/engine/timing.hpp"
#include "synthetic.hpp"

namespace mscal::engine {
namespace {

using model::Outcome;
using model::RunStatus;
using model::ValidationMode;

constexpr double kFx = 500, kFy = 500, kCx = 320, kCy = 240;

class EngineTest : public ::testing::Test {
 protected:
  static void SetUpTestSuite() {
    data_dir_ = new fs::path(fs::temp_directory_path() / ("mscal_engine_data_" + new_id("t")));
    fs::create_directories(*data_dir_);
    const cv::Matx33d K(kFx, 0, kCx, 0, kFy, kCy, 0, 0, 1);
    auto poses = testing::random_poses(36, 8 * 0.03, 5 * 0.03, 21);
    testing::push_to_edges(poses, 8 * 0.03, 5 * 0.03, K, {640, 480});  // corners reach the image edges (radial_coverage)
    for (std::size_t i = 0; i < poses.size(); ++i) {
      char name[32];
      std::snprintf(name, sizeof(name), "%019zu.png", 1000000000 + i * 50000000);
      cv::imwrite((*data_dir_ / name).string(), testing::render_checkerboard(K, poses[i], 6, 9, 0.03, {640, 480}));
    }
  }
  static void TearDownTestSuite() {
    fs::remove_all(*data_dir_);
    delete data_dir_;
  }

  void SetUp() override {
    root_ = fs::temp_directory_path() / ("mscal_engine_ws_" + new_id("t"));
    auto e = Engine::create_workspace(root_, "test", model::WorkspaceKind::Project);
    ASSERT_TRUE(e.ok()) << e.error().to_string();
    engine_ = std::move(e).value();
    auto s = engine_->add_sensor("cam0", model::SensorRole::Camera);
    ASSERT_TRUE(s.ok());
    DatasetImport imp;
    imp.path = *data_dir_;
    imp.reader = "image_folder";
    imp.bindings["images"] = "cam0";
    auto d = engine_->import_dataset(imp);
    ASSERT_TRUE(d.ok()) << d.error().to_string();
    dataset_id_ = d.value().id;
  }
  void TearDown() override {
    engine_.reset();
    fs::remove_all(root_);
  }

  model::Task make_task() {
    TaskSpec spec;
    spec.kind = "camera_intrinsics";
    spec.sensors = {"cam0"};
    spec.dataset_ids = {dataset_id_};
    spec.settings["target"] = {{"type", "checkerboard"}, {"rows", 6}, {"cols", 9}, {"square_size_m", 0.03}};
    spec.settings["max_detect_frames"] = 0;
    auto t = engine_->create_task(spec);
    EXPECT_TRUE(t.ok()) << (t.ok() ? "" : t.error().to_string());
    return t.value();
  }

  model::Run run_task(const std::string& task_id) {
    auto h = engine_->start_run(task_id);
    EXPECT_TRUE(h.ok()) << (h.ok() ? "" : h.error().to_string());
    auto r = h.value()->wait();
    EXPECT_TRUE(r.ok());
    return r.value();
  }

  static fs::path* data_dir_;
  fs::path root_;
  std::unique_ptr<Engine> engine_;
  std::string dataset_id_;
};
fs::path* EngineTest::data_dir_ = nullptr;

TEST_F(EngineTest, FullWorkflowImportRunValidateAdoptExport) {
  const auto task = make_task();
  const auto run = run_task(task.id);
  ASSERT_EQ(run.status, RunStatus::Succeeded) << run.message;
  EXPECT_FALSE(run.content_sha256.empty());
  // Known-answer check (synthetic evidence): distortion-free renderer with fx=fy=500.
  // Each parameter must lie within 3 of the solver's own standard deviations (and 5 px).
  const auto& in = run.result["intrinsics"];
  const auto& sd = run.diagnostics["std_devs"];
  for (const auto& [key, truth] : {std::pair<const char*, double>{"fx", kFx}, {"fy", kFy}, {"cx", kCx}, {"cy", kCy}}) {
    const double err = std::abs(in[key].get<double>() - truth);
    EXPECT_LT(err, std::max(0.5, 3.0 * sd[key].get<double>())) << key << " std " << sd[key];
    EXPECT_LT(err, 5.0) << key;
  }
  EXPECT_FALSE(run.selection["holdout_frames"].empty());

  auto v = engine_->validate(run.id, ValidationMode::Acceptance);
  ASSERT_TRUE(v.ok()) << v.error().to_string();
  EXPECT_EQ(v.value().outcome, Outcome::Passed);

  auto preview = engine_->preview_adopt(v.value().id);
  ASSERT_TRUE(preview.ok());
  EXPECT_TRUE(preview.value().allowed);
  EXPECT_TRUE(preview.value().current.is_null());
  ASSERT_TRUE(engine_->adopt(v.value().id, "tester").ok());

  auto slots = engine_->active_slots(true);
  ASSERT_EQ(slots.size(), 1u);
  EXPECT_EQ(slots[0].active.run_id, run.id);
  EXPECT_TRUE(slots[0].reasons.empty());

  ExportOptions opts;
  opts.out_dir = root_ / "out";
  auto ex = engine_->export_slot(slots[0].slot_key, opts);
  ASSERT_TRUE(ex.ok()) << ex.error().to_string();
  EXPECT_TRUE(ex.value().formal);
  for (const char* f : {"calibration.json", "camchain.yaml", "opencv_camera.yaml", "report.html"}) {
    EXPECT_TRUE(fs::exists(opts.out_dir / f)) << f;
  }
  const auto doc = model::Json::parse(read_file(opts.out_dir / "calibration.json").value());
  EXPECT_EQ(doc["status"], "formal");
  EXPECT_EQ(doc["provenance"]["run_id"], run.id);
  EXPECT_FALSE(doc.contains("caution"));  // camera intrinsics declares none
}

// With another count than the board has the run does not only say that it found nothing (KI-51).
TEST_F(EngineTest, ARunNamesTheBoardThatIsInThePictures) {
  TaskSpec other;
  other.kind = "camera_intrinsics", other.sensors = {"cam0"}, other.dataset_ids = {dataset_id_}, other.settings = make_task().settings;
  other.settings["target"]["cols"] = 10;
  const auto task = engine_->create_task(other);
  ASSERT_TRUE(task.ok()) << task.error().to_string();
  const auto run = run_task(task.value().id);
  EXPECT_EQ(run.status, RunStatus::Failed);
  EXPECT_NE(run.message.find("they show a checkerboard with 6 x 9 inner corners"), std::string::npos) << run.message;
}

TEST_F(EngineTest, ExploratoryValidationCannotBeAdopted) {
  const auto run = run_task(make_task().id);
  auto v = engine_->validate(run.id, ValidationMode::Exploratory);
  ASSERT_TRUE(v.ok());
  auto a = engine_->adopt(v.value().id, "tester");
  ASSERT_FALSE(a.ok());
  EXPECT_EQ(a.error().code, "adopt.blocked");
}

TEST_F(EngineTest, StricterAcceptanceInvalidatesActiveButKeepsPointer) {
  const auto task = make_task();
  const auto run = run_task(task.id);
  auto v = engine_->validate(run.id, ValidationMode::Acceptance).value();
  ASSERT_TRUE(engine_->adopt(v.id, "tester").ok());

  // Impossible RMS threshold, formally applied.
  auto t = engine_->apply_acceptance(task.id, {{"rms_px", 1e-6}}, task.acceptance.enabled_optional_checks);
  ASSERT_TRUE(t.ok()) << t.error().to_string();
  EXPECT_EQ(t.value().acceptance.revision, 2);
  auto slots = engine_->active_slots();
  ASSERT_EQ(slots.size(), 1u);
  EXPECT_EQ(slots[0].active.run_id, run.id);  // pointer kept
  ASSERT_FALSE(slots[0].reasons.empty());
  EXPECT_NE(slots[0].reasons[0].find("invalid"), std::string::npos);

  // The old acceptance validation (revision 1) can no longer be used to adopt.
  auto again = engine_->preview_adopt(v.id);
  ASSERT_TRUE(again.ok());
  EXPECT_FALSE(again.value().allowed);
}

// Intrinsics validator 1.2 (KI-7, synthetic): boards kept near the image centre leave the outer band of
// the image without data; the result fails radial_coverage for the whole (lit) image and is validated
// only for an area of use the task declares, which the validation records.
TEST_F(EngineTest, CentralDataFailsRadialCoverageUnlessTheAreaOfUseIsDeclared) {
  const fs::path central = root_ / "central";
  fs::create_directories(central);
  const cv::Matx33d K(kFx, 0, kCx, 0, kFy, kCy, 0, 0, 1);
  const auto poses = testing::random_poses(36, 8 * 0.03, 5 * 0.03, 21);  // not pushed to the edges
  for (std::size_t i = 0; i < poses.size(); ++i) {
    char name[32];
    std::snprintf(name, sizeof(name), "%019zu.png", 1000000000 + i * 50000000);
    cv::imwrite((central / name).string(), testing::render_checkerboard(K, poses[i], 6, 9, 0.03, {640, 480}));
  }
  DatasetImport imp;
  imp.path = central;
  imp.reader = "image_folder";
  imp.bindings["images"] = "cam0";
  auto d = engine_->import_dataset(imp);
  ASSERT_TRUE(d.ok()) << d.error().to_string();
  TaskSpec spec;
  spec.kind = "camera_intrinsics";
  spec.sensors = {"cam0"};
  spec.dataset_ids = {d.value().id};
  spec.settings["target"] = {{"type", "checkerboard"}, {"rows", 6}, {"cols", 9}, {"square_size_m", 0.03}};
  spec.settings["max_detect_frames"] = 0;
  const auto task = engine_->create_task(spec).value();
  const auto run = run_task(task.id);
  ASSERT_EQ(run.status, RunStatus::Succeeded) << run.message;

  auto check_of = [](const model::Validation& v, const std::string& id) {
    for (const auto& c : v.checks) {
      if (c.id == id) return c;
    }
    return model::CheckResult{};
  };
  auto v = engine_->validate(run.id, ValidationMode::Acceptance).value();
  const auto rc = check_of(v, "radial_coverage");
  EXPECT_EQ(rc.status, model::CheckStatus::Failed) << rc.reason;
  EXPECT_EQ(v.outcome, Outcome::Failed);
  const Json& area = v.data["area_of_use"];
  EXPECT_EQ(area["source"], "valid image radius");
  EXPECT_NEAR(area["valid_image_radius_px"].get<double>(), 400.0, 4.0);  // lit to the corners (grey background)
  EXPECT_LT(area["supported_radius_px"].get<double>() + 80.0, 400.0);
  EXPECT_DOUBLE_EQ(rc.threshold.get<double>(), area["radius_px"].get<double>());

  // Declared area of use within what the data supports: validated there, recorded as declared.
  const double declared = std::floor(rc.value.get<double>());
  ASSERT_TRUE(engine_->apply_acceptance(task.id, {{"radial_coverage", declared}}, {}).ok());
  v = engine_->validate(run.id, ValidationMode::Acceptance).value();
  EXPECT_EQ(check_of(v, "radial_coverage").status, model::CheckStatus::Passed) << check_of(v, "radial_coverage").reason;
  EXPECT_EQ(v.outcome, Outcome::Passed);
  EXPECT_DOUBLE_EQ(v.data["area_of_use"]["radius_px"].get<double>(), declared);
  EXPECT_EQ(v.data["area_of_use"]["source"].get<std::string>().rfind("declared by the task", 0), 0u);
}

// A validator update (e.g. intrinsics 1.0 -> 1.1, KI-5) never invalidates an adopted result on its own;
// the slot carries a notice to validate again.
TEST_F(EngineTest, OlderValidatorVersionIsANoticeNotAnInvalidation) {
  const auto task = make_task();
  const auto run = run_task(task.id);
  auto v = engine_->validate(run.id, ValidationMode::Acceptance).value();
  ASSERT_TRUE(engine_->adopt(v.id, "tester").ok());
  ASSERT_TRUE(engine_->active_slots().at(0).notices.empty());
  // The record as an older validator wrote it: sealed by that validator, so its content hash is the
  // hash of what it says (test workspace only; a record changed after sealing is KI-8, not this).
  const fs::path file = root_ / "validations" / (v.id + ".json");
  ASSERT_TRUE(fs::exists(file));
  Json j = Json::parse(std::ifstream(file));
  j["validator_version"] = "1.0.0";
  j["content_sha256"] = store::WorkspaceStore::content_hash(j);
  std::ofstream(file) << j.dump(2);
  ASSERT_TRUE(store::WorkspaceStore::verify_seal(file).ok());
  const auto slots = engine_->active_slots();
  ASSERT_EQ(slots.size(), 1u);
  EXPECT_TRUE(slots[0].reasons.empty());  // still formally valid
  ASSERT_EQ(slots[0].notices.size(), 1u);
  EXPECT_NE(slots[0].notices[0].find("validate again"), std::string::npos) << slots[0].notices[0];
}

// Validator 1.3 (KI-15, synthetic): the only pictures far out are two of one hold. Validator 1.2 passed such a result; it stays in
// use with its record as it is, the slot says that the checks have changed, and a new validation fails.
TEST_F(EngineTest, AResultThatRestsOnOneHoldPassedBeforeAndIsNotTakenAway) {
  const fs::path dir = root_ / "one_hold";
  fs::create_directories(dir);
  auto poses = testing::random_poses(35, 8 * 0.03, 5 * 0.03, 21);  // near the middle, then twice the same corner
  for (const double from_the_edge : {1.0, 2.0}) {
    std::vector<testing::Pose> p(1);
    p[0].rvec = {0.45, -0.35, 0.1}, p[0].tvec = {-0.12, -0.07, 0.6};
    testing::push_to_edges(p, 8 * 0.03, 5 * 0.03, cv::Matx33d(kFx, 0, kCx, 0, kFy, kCy, 0, 0, 1), {640, 480}, 1, 0.045, from_the_edge);
    poses.push_back(p[0]);
  }
  for (std::size_t i = 0; i < poses.size(); ++i) {
    char name[32];
    std::snprintf(name, sizeof(name), "%019zu.png", 1000000000 + i * 500000000);
    cv::imwrite((dir / name).string(), testing::render_checkerboard(cv::Matx33d(kFx, 0, kCx, 0, kFy, kCy, 0, 0, 1), poses[i], 6, 9, 0.03, {640, 480}));
  }
  DatasetImport imp;
  imp.path = dir, imp.reader = "image_folder", imp.bindings["images"] = "cam0";
  TaskSpec spec;
  spec.kind = "camera_intrinsics", spec.sensors = {"cam0"}, spec.dataset_ids = {engine_->import_dataset(imp).value().id};
  spec.settings["target"] = {{"type", "checkerboard"}, {"rows", 6}, {"cols", 9}, {"square_size_m", 0.03}};
  spec.settings["max_detect_frames"] = 0;
  spec.thresholds = {{"radial_coverage", 380}};  // 300 px and a cell; the two reach 306 px, the others 233
  const auto run = run_task(engine_->create_task(spec).value().id);
  ASSERT_EQ(run.status, RunStatus::Succeeded) << run.message;
  const auto v = engine_->validate(run.id, ValidationMode::Acceptance).value();
  EXPECT_EQ(v.validator_version, "1.6.0");
  EXPECT_EQ(v.outcome, Outcome::Failed);
  const Json& area = v.data["area_of_use"];
  const double needed = area["radius_px"].get<double>() - 80;
  EXPECT_LT(area["supported_radius_px"].get<double>(), needed);
  EXPECT_GE(area["supported_radius_any_two_px"].get<double>(), needed);  // validator 1.2 passed
  for (const auto& c : v.checks) {
    if (c.id == "radial_coverage") EXPECT_NE(c.reason.find("they are one hold"), std::string::npos) << c.reason;
    else if (c.check_class != model::CheckClass::Advisory) EXPECT_NE(c.status, model::CheckStatus::Failed) << c.id << ": " << c.reason;
  }
  // The record as validator 1.2 wrote it, sealed by it (test workspace only).
  const fs::path file = root_ / "validations" / (v.id + ".json");
  Json j = Json::parse(std::ifstream(file));
  j["validator_version"] = "1.2.0", j["outcome"] = "passed";
  for (auto& c : j["checks"]) if (c["id"] == "radial_coverage") c["status"] = "passed";
  j["data"]["area_of_use"].erase("supported_radius_any_two_px");
  j["content_sha256"] = store::WorkspaceStore::content_hash(j);
  std::ofstream(file) << j.dump(2);
  const std::string before = read_file(file).value();
  const auto adopted = engine_->adopt(v.id, "tester");
  ASSERT_TRUE(adopted.ok()) << adopted.error().to_string();
  const auto again = engine_->validate(run.id, ValidationMode::Acceptance).value();
  EXPECT_NE(again.id, v.id);
  EXPECT_EQ(again.outcome, Outcome::Failed);
  const auto slots = engine_->active_slots();
  ASSERT_EQ(slots.size(), 1u);
  EXPECT_EQ(slots[0].validation.id, v.id);
  EXPECT_TRUE(slots[0].reasons.empty());
  ASSERT_EQ(slots[0].notices.size(), 1u);
  EXPECT_EQ(read_file(file).value(), before);
}

TEST_F(EngineTest, MandatoryChecksCannotBeDisabledAndUnknownChecksRejected) {
  const auto task = make_task();
  EXPECT_FALSE(engine_->apply_acceptance(task.id, {}, {"min_views"}).ok());
  EXPECT_FALSE(engine_->apply_acceptance(task.id, {{"no_such_check", 1}}, {}).ok());
}

TEST_F(EngineTest, OneSolverAtATimeAndCancel) {
  const auto task = make_task();
  auto h1 = engine_->start_run(task.id);
  ASSERT_TRUE(h1.ok());
  h1.value()->cancel();
  auto h2 = engine_->start_run(task.id);
  if (!h1.value()->finished()) {
    ASSERT_FALSE(h2.ok());
    EXPECT_EQ(h2.error().code, "engine.busy");
  }
  auto r = h1.value()->wait();
  ASSERT_TRUE(r.ok());
  EXPECT_EQ(r.value().status, RunStatus::Cancelled);
  EXPECT_TRUE(r.value().result.empty());
}

TEST_F(EngineTest, ChangedDatasetBlocksRun) {
  const auto task = make_task();
  // Modify one image after import.
  fs::path first;
  for (const auto& e : fs::directory_iterator(*data_dir_)) {
    first = e.path();
    break;
  }
  const auto backup = read_file(first).value();
  ASSERT_TRUE(write_file_atomic(first, backup + "x").ok());
  auto h = engine_->start_run(task.id);
  ASSERT_TRUE(write_file_atomic(first, backup).ok());  // restore for other tests
  ASSERT_FALSE(h.ok());
  EXPECT_EQ(h.error().code, "run.preflight");
}

TEST_F(EngineTest, ValidationAfterDataChangeCannotBeAdopted) {
  const auto run = run_task(make_task().id);
  ASSERT_EQ(run.status, RunStatus::Succeeded);
  fs::path first;
  for (const auto& e : fs::directory_iterator(*data_dir_)) {
    first = e.path();
    break;
  }
  const auto backup = read_file(first).value();
  const auto mtime = fs::last_write_time(first);
  ASSERT_TRUE(write_file_atomic(first, backup + "x").ok());
  auto v = engine_->validate(run.id, ValidationMode::Acceptance);
  // Restore content AND modification time (the fingerprint includes mtime by design).
  ASSERT_TRUE(write_file_atomic(first, backup).ok());
  fs::last_write_time(first, mtime);
  ASSERT_TRUE(v.ok()) << v.error().to_string();
  EXPECT_NE(v.value().compatibility, "compatible");
  EXPECT_EQ(v.value().data["source_datasets"][0]["state"], "CHANGED");
  auto p = engine_->preview_adopt(v.value().id);
  ASSERT_TRUE(p.ok());
  EXPECT_FALSE(p.value().allowed);
  // With the data restored, a new validation is compatible again.
  auto v2 = engine_->validate(run.id, ValidationMode::Acceptance);
  ASSERT_TRUE(v2.ok());
  EXPECT_EQ(v2.value().compatibility, "compatible");
}

// A test-only downstream algorithm that consumes the Active camera intrinsics.
class ConsumerAlgorithm final : public algorithms::Algorithm {
 public:
  ConsumerAlgorithm() {
    info_.id = "test.consumer";
    info_.version = "1.0.0";
    info_.kind = "test_consumer";
    info_.sensors = {{model::SensorRole::Camera, "camera"}};
    info_.inputs = {{"intrinsics", "camera_intrinsics", 0, true, "camera intrinsics"}};
    info_.validator_id = "test.consumer_checks";
  }
  const algorithms::AlgorithmInfo& info() const override { return info_; }
  Status check_settings(const model::Json&) const override { return ok_status(); }
  algorithms::RunOutput run(const algorithms::RunContext& ctx) override {
    algorithms::RunOutput out;
    out.status = RunStatus::Succeeded;
    out.result = {{"fx_seen", ctx.run.inputs.at(0).values["intrinsics"]["fx"]}};
    return out;
  }

 private:
  algorithms::AlgorithmInfo info_;
};

class ConsumerValidator final : public algorithms::Validator {
 public:
  std::string id() const override { return "test.consumer_checks"; }
  std::string version() const override { return "1.0.0"; }
  bool compatible_with(const std::string&, const std::string&, std::string*) const override { return true; }
  algorithms::ValidationOutput validate(const algorithms::ValidationContext&) override {
    algorithms::ValidationOutput out;
    model::CheckResult c;
    c.id = "ok";
    c.check_class = model::CheckClass::Required;
    c.status = model::CheckStatus::Passed;
    out.checks.push_back(c);
    return out;
  }
};

void register_consumer() {
  static bool registered = [] {
    algorithms::Registry::builtin().add(std::make_shared<ConsumerAlgorithm>());
    algorithms::Registry::builtin().add(std::make_shared<ConsumerValidator>());
    return true;
  }();
  (void)registered;
}

TEST_F(EngineTest, InputsAreBoundAndStaleIsDetected) {
  register_consumer();
  TaskSpec cs;
  cs.kind = "test_consumer";
  cs.sensors = {"cam0"};
  cs.dataset_ids = {dataset_id_};
  const auto consumer = engine_->create_task(cs).value();

  // No Active intrinsics yet: the required input is missing.
  auto missing = engine_->start_run(consumer.id);
  ASSERT_FALSE(missing.ok());
  EXPECT_EQ(missing.error().code, "run.missing_input");

  const auto intr_task = make_task();
  const auto a1 = run_task(intr_task.id);
  const auto v1 = engine_->validate(a1.id, ValidationMode::Acceptance).value();
  ASSERT_TRUE(engine_->adopt(v1.id, "t").ok());

  const auto c1 = run_task(consumer.id);
  ASSERT_EQ(c1.status, RunStatus::Succeeded) << c1.message;
  ASSERT_EQ(c1.inputs.size(), 1u);
  EXPECT_EQ(c1.inputs[0].run_id, a1.id);
  EXPECT_EQ(c1.inputs[0].validation_id, v1.id);
  EXPECT_EQ(c1.inputs[0].values_sha256.size(), 64u);
  EXPECT_EQ(c1.result["fx_seen"], a1.result["intrinsics"]["fx"]);
  ASSERT_TRUE(engine_->adopt(engine_->validate(c1.id, ValidationMode::Acceptance).value().id, "t").ok());

  auto consumer_reasons = [&] {
    for (const auto& s : engine_->active_slots()) {
      if (s.slot_key.rfind("test_consumer:", 0) == 0) return s.reasons;
    }
    return std::vector<std::string>{"missing"};
  };
  EXPECT_TRUE(consumer_reasons().empty());

  // Re-validating the same upstream run does not make the consumer stale.
  ASSERT_TRUE(engine_->validate(a1.id, ValidationMode::Acceptance).ok());
  EXPECT_TRUE(consumer_reasons().empty());

  // The binding carries where the input was validated for use (run schema v2), with the validator.
  ASSERT_TRUE(c1.inputs[0].area_of_use.is_object());
  EXPECT_EQ(c1.inputs[0].area_of_use["radius_px"].get<double>(), v1.data["area_of_use"]["radius_px"].get<double>());
  EXPECT_EQ(c1.inputs[0].area_of_use["validator"].get<std::string>().rfind("camera_intrinsics.reprojection 1.", 0), 0u);

  // Adopting a different upstream run does.
  const auto a2 = run_task(intr_task.id);
  ASSERT_TRUE(engine_->adopt(engine_->validate(a2.id, ValidationMode::Acceptance).value().id, "t").ok());
  const auto r = consumer_reasons();
  ASSERT_EQ(r.size(), 1u);
  EXPECT_NE(r[0].find("stale"), std::string::npos);

  // Re-adopting the original run through another validation with the same area of use clears it ...
  ASSERT_TRUE(engine_->adopt(engine_->validate(a1.id, ValidationMode::Acceptance).value().id, "t").ok());
  EXPECT_TRUE(consumer_reasons().empty());
  // ... but not when that validation is within a smaller (declared, then validated) area: the consumer used
  // corners the upstream is no longer validated for.
  ASSERT_TRUE(engine_->adopt(engine_->validate(a2.id, ValidationMode::Acceptance).value().id, "t").ok());
  const double smaller = std::floor(v1.data["area_of_use"]["supported_radius_px"].get<double>() - 20.0);
  ASSERT_TRUE(engine_->apply_acceptance(intr_task.id, {{"radial_coverage", smaller}}, {}).ok());
  const auto narrowed = engine_->validate(a1.id, ValidationMode::Acceptance).value();
  ASSERT_EQ(narrowed.outcome, model::Outcome::Passed);
  EXPECT_EQ(narrowed.data["area_of_use"]["radius_px"].get<double>(), smaller);
  ASSERT_TRUE(engine_->adopt(narrowed.id, "t").ok());
  const auto n = consumer_reasons();
  ASSERT_EQ(n.size(), 1u);
  EXPECT_NE(n[0].find("area of use changed"), std::string::npos) << n[0];
}

TEST_F(EngineTest, SensorRolesMustMatchAlgorithmSlots) {
  ASSERT_TRUE(engine_->add_sensor("imu0", model::SensorRole::Imu).ok());
  TaskSpec spec;
  spec.kind = "camera_intrinsics";
  spec.sensors = {"imu0"};
  spec.dataset_ids = {dataset_id_};
  spec.settings["target"] = {{"type", "checkerboard"}, {"rows", 6}, {"cols", 9}, {"square_size_m", 0.03}};
  auto t = engine_->create_task(spec);
  ASSERT_FALSE(t.ok());
  EXPECT_EQ(t.error().code, "task.sensors");
}

// Generic dependency rules, with hand-built records (no second algorithm needed yet).
TEST_F(EngineTest, StaleAndBlockedByUpstream) {
  auto& st = engine_->store();
  auto seal = [&](const std::string& kind, const std::vector<model::InputBinding>& inputs) {
    model::Run r;
    r.id = new_id("run");
    r.kind = kind;
    r.sensors = {"snr_x"};
    r.status = RunStatus::Succeeded;
    r.inputs = inputs;
    EXPECT_TRUE(st.begin_run(r).ok());
    return st.seal_run(r).value();
  };
  auto accept = [&](const model::Run& r) {
    model::Validation v;
    v.run_id = r.id;
    v.mode = ValidationMode::Acceptance;
    v.outcome = Outcome::Passed;
    return st.add_validation(v).value();
  };
  auto adopt = [&](const model::Run& r, const model::Validation& v) {
    model::AdoptionEvent e;
    e.type = "adopt";
    e.slot_key = model::slot_key(r.kind, r.sensors);
    e.run_id = r.id;
    e.validation_id = v.id;
    ASSERT_TRUE(st.append_event(e).ok());
  };
  const auto up1 = seal("upstream", {});
  adopt(up1, accept(up1));
  model::InputBinding in;
  in.name = "upstream";
  in.source = "active";
  in.slot_key = model::slot_key("upstream", {"snr_x"});
  in.run_id = up1.id;
  const auto down = seal("downstream", {in});
  adopt(down, accept(down));

  auto reasons_of = [&](const std::string& kind) {
    for (const auto& s : engine_->active_slots()) {
      if (s.slot_key == model::slot_key(kind, {"snr_x"})) return s.reasons;
    }
    return std::vector<std::string>{"missing"};
  };
  EXPECT_TRUE(reasons_of("downstream").empty());

  // Re-validating the same upstream run does not make the downstream stale.
  accept(up1);
  EXPECT_TRUE(reasons_of("downstream").empty());

  // Adopting a different upstream run does.
  const auto up2 = seal("upstream", {});
  adopt(up2, accept(up2));
  const auto r = reasons_of("downstream");
  ASSERT_EQ(r.size(), 1u);
  EXPECT_NE(r[0].find("stale"), std::string::npos);

  // Re-adopting the original upstream run clears it again.
  adopt(up1, accept(up1));
  EXPECT_TRUE(reasons_of("downstream").empty());
}

// Which Active intrinsics a run and the camera + IMU capture session take, for every reason an Active result can have. The column
// `taken` is what both decided before they asked usable_as_input(): it is a record, not to be changed with the code.
TEST_F(EngineTest, TheSameResultsAreTakenAsInputAsBefore) {
  register_consumer();
  auto& st = engine_->store();
  const std::string cam = st.workspace().sensors.at(0).id;
  const Json board = {{"type", "checkerboard"}, {"rows", 6}, {"cols", 9}, {"square_size_m", 0.03}};
  TaskSpec cs;
  cs.kind = "test_consumer", cs.sensors = {"cam0"}, cs.dataset_ids = {dataset_id_};
  const auto consumer = engine_->create_task(cs).value();
  const auto slot = [&](bool verify) {
    for (const auto& s : engine_->active_slots(verify)) if (s.slot_key == model::slot_key("camera_intrinsics", {cam})) return s;
    return SlotStatus{};
  };
  struct Made {
    model::Run run;
    model::Validation validation;
  };
  const auto in_use = [&](const std::string& kind, const std::string& sensor, const std::function<void(model::Run&)>& change_run = {},
                          const std::function<void(model::Validation&)>& change_validation = {}) {
    Made m;
    m.run.id = new_id("run"), m.run.kind = kind, m.run.sensors = {sensor}, m.run.status = RunStatus::Succeeded;
    m.run.result = {{"intrinsics", {{"fx", 500.0}, {"fy", 500.0}, {"cx", 320.0}, {"cy", 240.0}, {"width", 640}, {"height", 480}}}};
    if (change_run) change_run(m.run);
    EXPECT_TRUE(st.begin_run(m.run).ok());
    m.run = st.seal_run(m.run).value();
    m.validation.run_id = m.run.id, m.validation.task_id = m.run.task_id, m.validation.mode = ValidationMode::Acceptance, m.validation.outcome = Outcome::Passed;
    if (change_validation) change_validation(m.validation);
    m.validation = st.add_validation(m.validation).value();
    model::AdoptionEvent e;
    e.type = "adopt", e.slot_key = model::slot_key(kind, m.run.sensors), e.run_id = m.run.id, e.validation_id = m.validation.id;
    EXPECT_TRUE(st.append_event(e).ok());
    return m;
  };
  const auto rests_on = [](const std::string& run_id) {
    model::InputBinding in;
    in.name = "upstream", in.source = "active", in.slot_key = model::slot_key("upstream", {"snr_x"}), in.run_id = run_id;
    return in;
  };
  // Intrinsics of a task whose limits were applied anew afterwards; judged under them with `outcome`, or not at all.
  const auto limits_applied = [&](std::optional<Outcome> outcome) {
    auto task = make_task();
    const auto m = in_use("camera_intrinsics", cam, [&](auto& r) { r.task_id = task.id; }, [&](auto& v) { v.acceptance_revision = task.acceptance.revision; });
    ++task.acceptance.revision;
    if (outcome) {
      model::Validation v;
      v.run_id = m.run.id, v.task_id = task.id, v.mode = ValidationMode::Acceptance, v.outcome = *outcome, v.acceptance_revision = task.acceptance.revision;
      ASSERT_TRUE(st.add_validation(v).ok());
    }
    ASSERT_TRUE(st.save_task(task).ok());
  };
  struct Case {
    const char* name;
    std::optional<SlotIssue> issue;
    bool taken;
    std::function<void()> make;
  };
  const std::vector<Case> cases{
      {"nothing against it", {}, true, [&] { in_use("camera_intrinsics", cam); }},
      {"a notice only", {}, true, [&] {
         in_use("camera_intrinsics", cam, {}, [](auto& v) { v.validator_id = "camera_intrinsics.reprojection", v.validator_version = "0.0.1"; });
         EXPECT_FALSE(slot(false).notices.empty());
       }},
      {"judged again and passed", {}, true, [&] { limits_applied(Outcome::Passed); }},
      {"unreadable", SlotIssue::Unreadable, false, [&] { fs::remove(root_ / "validations" / (in_use("camera_intrinsics", cam).validation.id + ".json")); }},
      {"changed", SlotIssue::Changed, false, [&] {
         const fs::path file = st.run_dir(in_use("camera_intrinsics", cam).run.id) / "run.json";
         Json j = Json::parse(std::ifstream(file));
         j["result"]["intrinsics"]["fx"] = 501.0;
         std::ofstream(file) << j.dump(2);
       }},
      {"not judged again", SlotIssue::NotReevaluated, false, [&] { limits_applied({}); }},
      {"judged again and failed", SlotIssue::FailedReevaluation, false, [&] { limits_applied(Outcome::Failed); }},
      {"judged again, inconclusive", SlotIssue::FailedReevaluation, false, [&] { limits_applied(Outcome::Inconclusive); }},
      {"rests on a replaced result", SlotIssue::StaleUpstream, false, [&] {
         const auto old = in_use("upstream", "snr_x");
         in_use("camera_intrinsics", cam, [&](auto& r) { r.inputs = {rests_on(old.run.id)}; });
         in_use("upstream", "snr_x");
       }},
      {"rests on one that is not valid", SlotIssue::BlockedByUpstream, false, [&] {
         const auto up = in_use("upstream", "snr_x");
         in_use("camera_intrinsics", cam, [&](auto& r) { r.inputs = {rests_on(up.run.id)}; });
         const fs::path file = st.run_dir(up.run.id) / "run.json";
         Json j = Json::parse(std::ifstream(file));
         j["result"]["intrinsics"]["fx"] = 501.0;
         std::ofstream(file) << j.dump(2);
       }},
      // Recordings are read again only when asked for; neither of the two asks, so these were taken.
      {"its recording is missing", SlotIssue::DatasetMissing, true, [&] { in_use("camera_intrinsics", cam, [](auto& r) { r.datasets.push_back({"dat_gone", "0"}); }); }},
      {"its recording was changed", SlotIssue::DatasetChanged, true, [&] { in_use("camera_intrinsics", cam, [&](auto& r) { r.datasets.push_back({dataset_id_, "0"}); }); }},
  };
  for (const auto& c : cases) {
    SCOPED_TRACE(c.name);
    c.make();
    const auto seen = slot(true);
    ASSERT_EQ(seen.issues.size(), c.issue ? 1u : 0u);
    if (c.issue) EXPECT_EQ(seen.issues[0], *c.issue);
    ASSERT_EQ(seen.upstream.size(), seen.issues.size());
    ASSERT_EQ(seen.reasons.size(), seen.issues.size());
    if (c.issue) {
      const bool of_another = *c.issue == SlotIssue::StaleUpstream || *c.issue == SlotIssue::BlockedByUpstream;
      EXPECT_EQ(seen.upstream[0], of_another ? "upstream:snr_x" : "");
    }
    EXPECT_EQ(usable_as_input(slot(false)), c.taken);

    auto run = engine_->start_run(consumer.id);
    EXPECT_EQ(run.ok(), c.taken);
    if (run.ok()) EXPECT_EQ(run.value()->wait().value().status, RunStatus::Succeeded);
    else EXPECT_EQ(run.error().code, "run.missing_input") << run.error().to_string();

    auto session = CameraImuCaptureSession::live(*engine_, cam, board);
    ASSERT_TRUE(session.ok()) << session.error().to_string();
    EXPECT_TRUE(session.value()->status().intrinsics_adopted);
    EXPECT_EQ(!session.value()->status().intrinsics_stale, c.taken);
  }
}

// Kalibr camchain import: intrinsics and camera-IMU extrinsic as external parameter sets.
TEST_F(EngineTest, KalibrCamchainImport) {
  ASSERT_TRUE(engine_->add_sensor("imu0", model::SensorRole::Imu).ok());
  const fs::path yaml = root_ / "camchain-imucam.yaml";
  std::ofstream(yaml) << "cam0:\n  T_cam_imu:\n  - [0.0, -1.0, 0.0, 0.05]\n  - [0.0, 0.0, -1.0, -0.02]\n"
                         "  - [1.0, 0.0, 0.0, 0.01]\n  - [0.0, 0.0, 0.0, 1.0]\n  camera_model: pinhole\n"
                         "  distortion_coeffs: [0.01, -0.02, 0.003, -0.001]\n  distortion_model: equidistant\n"
                         "  intrinsics: [380.8, 380.9, 510.3, 514.3]\n  resolution: [1024, 1024]\n"
                         "  timeshift_cam_imu: 0.0042\n";
  ParameterImport pi;
  pi.kind = "camera_intrinsics";
  pi.sensors = {"cam0"};
  pi.file = yaml;
  pi.format = "kalibr_camchain";
  pi.source_type = "prior_system";
  auto intr = engine_->import_parameters(pi);
  ASSERT_TRUE(intr.ok()) << intr.error().to_string();
  EXPECT_EQ(intr.value().values["model"], "pinhole-equi");
  EXPECT_EQ(intr.value().values["width"], 1024);
  EXPECT_EQ(intr.value().source.selector, "cam0");
  pi.kind = "camera_imu";
  pi.sensors = {"cam0", "imu0"};
  auto ci = engine_->import_parameters(pi);
  ASSERT_TRUE(ci.ok()) << ci.error().to_string();
  EXPECT_DOUBLE_EQ(ci.value().values["T_cam_imu"]["translation"][0].get<double>(), 0.05);
  EXPECT_DOUBLE_EQ(ci.value().values["timeshift_cam_imu_s"].get<double>(), 0.0042);
  // Wrong sensor roles and unknown source types are refused.
  pi.sensors = {"imu0", "cam0"};
  EXPECT_FALSE(engine_->import_parameters(pi).ok());
  pi.sensors = {"cam0", "imu0"};
  pi.source_type = "guess";
  EXPECT_FALSE(engine_->import_parameters(pi).ok());
  EXPECT_EQ(engine_->parameter_sets().size(), 2u);
}

// A static multi-board scene (KITTI-style single shot): one view per board, repeated frames
// counted once, intrinsics recovered (synthetic evidence).
TEST(EngineBoardSet, OneViewPerBoardAndDuplicateFramesSkipped) {
  const fs::path data = fs::temp_directory_path() / ("mscal_boardset_data_" + new_id("t"));
  const fs::path ws = fs::temp_directory_path() / ("mscal_boardset_ws_" + new_id("t"));
  fs::create_directories(data);
  const cv::Matx33d K(600, 0, 640, 0, 600, 360, 0, 0, 1);
  std::vector<testing::PlacedBoard> boards;
  for (int i = 0; i < 12; ++i) {  // 4 x 3 layout, ~25-35 px squares, tilted up to ~30 deg
    const double x = -1.2 + 0.8 * (i % 4), y = -0.6 + 0.6 * (i / 4);
    const double a = 0.5 * ((i % 3) - 1), b = 0.4 * (((i / 3) % 3) - 1);
    boards.push_back({3 + i % 2, 4 + i % 2, {b, a, 0.1 * (i % 2)}, {x, y, 2.0 + 0.2 * (i % 3)}});
  }
  const cv::Mat img = testing::render_board_set(K, boards, 0.08, {1280, 720});
  for (int f = 0; f < 3; ++f) cv::imwrite((data / ("00000000000" + std::to_string(f) + ".png")).string(), img);

  auto e = Engine::create_workspace(ws, "boardset", model::WorkspaceKind::Project);
  ASSERT_TRUE(e.ok()) << e.error().to_string();
  auto engine = std::move(e).value();
  ASSERT_TRUE(engine->add_sensor("cam0", model::SensorRole::Camera).ok());
  DatasetImport imp;
  imp.path = data;
  imp.reader = "image_folder";
  imp.bindings["images"] = "cam0";
  auto d = engine->import_dataset(imp);
  ASSERT_TRUE(d.ok()) << d.error().to_string();
  TaskSpec spec;
  spec.kind = "camera_intrinsics";
  spec.sensors = {"cam0"};
  spec.dataset_ids = {d.value().id};
  spec.settings["target"] = {{"type", "checkerboard_set"}, {"square_size_m", 0.08}};
  spec.settings["max_detect_frames"] = 0;
  auto t = engine->create_task(spec);
  ASSERT_TRUE(t.ok()) << t.error().to_string();
  auto h = engine->start_run(t.value().id);
  ASSERT_TRUE(h.ok()) << h.error().to_string();
  const auto run = h.value()->wait().value();
  ASSERT_EQ(run.status, RunStatus::Succeeded) << run.message;
  // 11 or 12: the smallest board (3x4, farthest, seen obliquely at ~45 deg in-plane) is missed.
  EXPECT_GE(run.diagnostics["views_detected"].get<int>(), 11);
  EXPECT_EQ(run.diagnostics["frames_duplicate"].get<int>(), 2);
  EXPECT_EQ(run.diagnostics["frames_with_target"].get<int>(), 1);
  const auto& in = run.result["intrinsics"];
  EXPECT_NEAR(in["fx"].get<double>(), 600, 600 * 0.01);
  EXPECT_NEAR(in["fy"].get<double>(), 600, 600 * 0.01);
  EXPECT_NEAR(in["cx"].get<double>(), 640, 10);
  EXPECT_NEAR(in["cy"].get<double>(), 360, 10);
  engine.reset();
  fs::remove_all(ws);
  fs::remove_all(data);
}

// Time quality (synthetic ASL recording): stamps as recorded; a gap and a stepped-back IMU clock are found,
// the unknown clock domain is stated, nothing is assumed synchronised.
TEST_F(EngineTest, DatasetTimingFindsGapsAndSteppedClocks) {
  const fs::path rec = root_ / "rec";
  fs::create_directories(rec / "mav0" / "cam0" / "data");
  fs::create_directories(rec / "mav0" / "imu0");
  {
    std::ofstream cams(rec / "mav0" / "cam0" / "data.csv");
    cams << "#timestamp [ns],filename\n";
    for (int i = 0; i < 20; ++i) {
      const long long t = 1'000'000'000LL + i * 50'000'000LL;
      cv::imwrite((rec / "mav0" / "cam0" / "data" / (std::to_string(t) + ".png")).string(), cv::Mat(48, 64, CV_8U, cv::Scalar(100)));
      cams << t << "," << t << ".png\n";
    }
    std::ofstream imu(rec / "mav0" / "imu0" / "data.csv");
    imu << "#timestamp [ns],w_RS_S_x [rad s^-1],w_RS_S_y [rad s^-1],w_RS_S_z [rad s^-1],a_RS_S_x [m s^-2],a_RS_S_y [m s^-2],"
           "a_RS_S_z [m s^-2]\n";
    long long t = 1'000'000'000LL;
    for (int k = 0; k < 400; ++k) {
      t += k == 200 ? 30'000'000LL : 5'000'000LL;  // one 30 ms gap at 200 Hz
      if (k == 300) t -= 12'000'000LL;             // the clock steps back 12 ms
      imu << t << ",0,0,0,0,0,9.81\n";
    }
    imu << t + 5'000'000LL << ",nan,0,0,0,0,9.81\n";  // not a sample (KI-11)
  }
  ASSERT_TRUE(engine_->add_sensor("imu0", model::SensorRole::Imu).ok());
  DatasetImport imp;
  imp.path = rec;
  imp.reader = "euroc_asl";
  imp.bindings["cam0"] = "cam0";
  imp.bindings["imu0"] = "imu0";
  auto d = engine_->import_dataset(imp);
  ASSERT_TRUE(d.ok()) << d.error().to_string();
  auto t = dataset_timing(*engine_, d.value().id);
  ASSERT_TRUE(t.ok()) << t.error().to_string();
  const StreamTiming* imu = nullptr;
  const StreamTiming* cam = nullptr;
  for (const auto& s : t.value().streams) (s.kind == "imu" ? imu : cam) = &s;
  ASSERT_TRUE(imu && cam);
  EXPECT_EQ(cam->count, 20u);
  EXPECT_NEAR(cam->rate_hz, 20.0, 0.01);
  EXPECT_EQ(cam->non_increasing + cam->gaps, 0u);
  EXPECT_EQ(imu->non_increasing, 1u);
  EXPECT_EQ(imu->gaps, 1u);
  EXPECT_NEAR(imu->largest_interval_s, 0.030, 1e-6);
  std::string all;
  for (const auto& f : t.value().findings) all += f + "\n";
  EXPECT_NE(all.find("imu0: 1 timestamps do not increase"), std::string::npos) << all;
  EXPECT_EQ(imu->count, 400u);
  EXPECT_EQ(imu->unusable_rows, 1u);
  EXPECT_NE(all.find("imu0: 1 IMU rows hold no usable sample"), std::string::npos) << all;
  EXPECT_NE(all.find("imu0: 1 gaps over 3 sample intervals (largest 30.0 ms)"), std::string::npos) << all;
  EXPECT_NE(all.find("clock domain unknown"), std::string::npos) << all;
  EXPECT_EQ(all.find("cam0:"), std::string::npos) << all;
}

// What a review window or the live guidance shows as the limit is what the validation judges by, whoever set it.
TEST_F(EngineTest, TheLimitShownIsTheLimitJudgedBy) {
  algorithms::AlgorithmInfo info;
  info.checks = {{"own", "", model::CheckClass::Required, 1.0, ">=", ""}, {"fixed", "", model::CheckClass::Required, 1.0, ">=", "", false}, {"text", ""}};
  model::Task task;
  task.acceptance.thresholds = {{"own", 3.0}, {"fixed", 3.0}, {"elsewhere", 3.0}};
  for (const model::Task* t : {static_cast<const model::Task*>(nullptr), static_cast<const model::Task*>(&task)}) {
    for (const char* id : {"own", "fixed"}) {
      const double shown = algorithms::check_limit(info, id, t, -1);
      EXPECT_EQ(shown, t && std::string(id) == "own" ? 3.0 : 1.0) << id;
      const auto judged = algorithms::numeric_check(*algorithms::find_check(info, id), t ? t->acceptance.thresholds : Json::object(), 2.0);
      EXPECT_EQ(judged.threshold.get<double>(), shown) << id;
      EXPECT_EQ(judged.status == model::CheckStatus::Passed, 2.0 >= shown) << id;
    }
    EXPECT_EQ(algorithms::check_limit(info, "text", t, -1), -1);
    EXPECT_EQ(algorithms::check_limit(info, "elsewhere", t, -1), -1) << "a limit for a check that does not exist";
  }
}

// Samples that arrive in bursts are late, not lost: the rig's receive times look like this (KI-11).
TEST_F(EngineTest, SamplesInBurstsAreNotCalledMissing) {
  ASSERT_TRUE(engine_->add_sensor("imu0", model::SensorRole::Imu).ok());
  struct Case {
    int batch;        // samples handed over at once, 100 Hz on average
    int lost_from, lost_to;  // batches that never arrive
  };
  for (const Case c : {Case{4, 0, 0}, Case{10, 0, 0}, Case{10, 60, 80}}) {
    SCOPED_TRACE(std::to_string(c.batch) + " at a time, " + std::to_string(c.lost_to - c.lost_from) + " batches lost");
    const fs::path rec = root_ / ("bursts" + std::to_string(c.batch) + "_" + std::to_string(c.lost_to));
    fs::create_directories(rec / "mav0" / "imu0");
    {
      std::ofstream imu(rec / "mav0" / "imu0" / "data.csv");
      imu << "#timestamp [ns],w_RS_S_x [rad s^-1],w_RS_S_y [rad s^-1],w_RS_S_z [rad s^-1],a_RS_S_x [m s^-2],a_RS_S_y [m s^-2],"
             "a_RS_S_z [m s^-2]\n";
      for (int k = 0; k < 2000; ++k) {
        const int b = k / c.batch;
        if (b >= c.lost_from && b < c.lost_to) continue;
        imu << 1'000'000'000LL + b * c.batch * 10'000'000LL + (k % c.batch) * 100'000LL << ",0,0,0,0,0,9.81\n";
      }
    }
    DatasetImport imp;
    imp.path = rec;
    imp.reader = "euroc_asl";
    imp.bindings["imu0"] = "imu0";
    auto d = engine_->import_dataset(imp);
    ASSERT_TRUE(d.ok()) << d.error().to_string();
    auto t = dataset_timing(*engine_, d.value().id);
    ASSERT_TRUE(t.ok()) << t.error().to_string();
    ASSERT_EQ(t.value().streams.size(), 1u);
    const auto& s = t.value().streams[0];
    std::string all;
    for (const auto& f : t.value().findings) all += f + "\n";
    EXPECT_GT(s.gaps, 100u);  // over 3 times the mean interval
    EXPECT_NEAR(static_cast<double>(s.missing_samples), (c.lost_to - c.lost_from) * c.batch, 2.0) << all;
    if (c.batch == 4) {
      EXPECT_EQ(s.loss_note, "");
      EXPECT_EQ(all.find("gaps over"), std::string::npos) << all;
      EXPECT_NE(all.find("no sample is seen to be missing"), std::string::npos) << all;
    } else {
      EXPECT_GT(s.long_gaps, 150u);  // 99 ms between batches: the motion in between is not measured at these times
    }
  }
}

TEST(RunProgress, AShareOutsideZeroToOneIsUnknown) {
  for (const double f : {0.0, 0.4, 1.0}) EXPECT_EQ(algorithms::checked({"s", "m", f}).fraction, f);
  for (const double f : {-1.0, -0.1, 1.001, 2.66, std::nan(""), std::numeric_limits<double>::infinity()}) EXPECT_EQ(algorithms::checked({"s", "m", f}).fraction, -1) << f;
  EXPECT_EQ(algorithms::checked({"s", "m", 2.66}).message, "m");
}

}  // namespace
}  // namespace mscal::engine
