#include <gtest/gtest.h>

#include <fstream>

#include "mscal/core/ids.hpp"
#include "mscal/store/workspace_store.hpp"

namespace mscal {
namespace {

using model::CheckClass;
using model::CheckResult;
using model::CheckStatus;
using model::Outcome;
using store::WorkspaceStore;

class StoreTest : public ::testing::Test {
 protected:
  void SetUp() override {
    root_ = fs::temp_directory_path() / ("mscal_store_" + new_id("t"));
  }
  void TearDown() override { fs::remove_all(root_); }

  std::unique_ptr<WorkspaceStore> make() {
    model::Workspace ws;
    ws.name = "test";
    auto s = WorkspaceStore::create(root_, ws);
    EXPECT_TRUE(s.ok()) << (s.ok() ? "" : s.error().to_string());
    return std::move(s).value();
  }

  fs::path root_;
};

TEST_F(StoreTest, CreateOpenAndLock) {
  auto s = make();
  EXPECT_TRUE(is_valid_id(s->workspace().id, "ws"));
  auto second = WorkspaceStore::open(root_);
  ASSERT_FALSE(second.ok());
  EXPECT_EQ(second.error().code, "store.locked");
  s.reset();
  EXPECT_TRUE(WorkspaceStore::open(root_).ok());
}

TEST_F(StoreTest, CreateRefusesNonEmptyDir) {
  fs::create_directories(root_);
  std::ofstream(root_ / "x") << "x";
  model::Workspace ws;
  auto s = WorkspaceStore::create(root_, ws);
  ASSERT_FALSE(s.ok());
  EXPECT_EQ(s.error().code, "store.exists");
}

TEST_F(StoreTest, DatasetsAreImmutable) {
  auto s = make();
  model::Dataset d;
  d.id = new_id("dat");
  d.name = "a";
  ASSERT_TRUE(s->add_dataset(d).ok());
  d.name = "b";
  EXPECT_FALSE(s->add_dataset(d).ok());
  EXPECT_EQ(s->dataset(d.id).value().name, "a");
}

TEST_F(StoreTest, RunLifecycleSealsAndBecomesImmutable) {
  auto s = make();
  model::Run r;
  r.id = new_id("run");
  r.status = model::RunStatus::Running;
  ASSERT_TRUE(s->begin_run(r).ok());
  EXPECT_EQ(s->run_dir(r.id).filename().string(), r.id + ".partial");
  std::ofstream(s->run_dir(r.id) / "artifacts" / "obs.json") << "{\"n\":1}";
  r.artifacts.push_back({"artifacts/obs.json", "", 0, "observations"});
  r.status = model::RunStatus::Succeeded;
  auto sealed = s->seal_run(r);
  ASSERT_TRUE(sealed.ok()) << sealed.error().to_string();
  EXPECT_EQ(s->run_dir(r.id).filename().string(), r.id);
  EXPECT_FALSE(fs::exists(root_ / "runs" / (r.id + ".partial")));
  EXPECT_EQ(sealed.value().artifacts[0].bytes, 7u);
  EXPECT_EQ(sealed.value().artifacts[0].sha256.size(), 64u);

  const auto loaded = s->run(r.id).value();
  EXPECT_EQ(WorkspaceStore::content_hash(model::Json(loaded)), loaded.content_sha256);
  EXPECT_FALSE(s->update_running(loaded).ok());
  EXPECT_FALSE(s->seal_run(loaded).ok());
}

TEST_F(StoreTest, UnsealedRunIsAbortedOnReopen) {
  std::string id;
  {
    auto s = make();
    model::Run r;
    r.id = id = new_id("run");
    r.status = model::RunStatus::Running;
    r.artifacts.push_back({"artifacts/never_written.json", "", 0, ""});
    ASSERT_TRUE(s->begin_run(r).ok());
  }  // "crash": store closed without sealing
  auto s = WorkspaceStore::open(root_);
  ASSERT_TRUE(s.ok()) << s.error().to_string();
  ASSERT_EQ(s.value()->open_report().aborted_runs.size(), 1u);
  const auto r = s.value()->run(id).value();
  EXPECT_EQ(r.status, model::RunStatus::Aborted);
  EXPECT_TRUE(r.artifacts.empty());
  EXPECT_FALSE(r.content_sha256.empty());
}

TEST_F(StoreTest, ValidationsAreImmutableWithContentHash) {
  auto s = make();
  model::Validation v;
  v.run_id = "run_x";
  auto added = s->add_validation(v);
  ASSERT_TRUE(added.ok());
  EXPECT_TRUE(is_valid_id(added.value().id, "val"));
  EXPECT_FALSE(s->add_validation(added.value()).ok());
  const auto loaded = s->validation(added.value().id).value();
  EXPECT_EQ(WorkspaceStore::content_hash(model::Json(loaded)), loaded.content_sha256);
}

TEST_F(StoreTest, EventLogSurvivesReopen) {
  {
    auto s = make();
    model::AdoptionEvent e;
    e.type = "adopt";
    e.slot_key = "camera_intrinsics:snr_a";
    e.run_id = "run_1";
    EXPECT_EQ(s->append_event(e).value().seq, 1u);
    e.run_id = "run_2";
    EXPECT_EQ(s->append_event(e).value().seq, 2u);
  }
  auto s = WorkspaceStore::open(root_).value();
  ASSERT_EQ(s->events().size(), 2u);
  EXPECT_EQ(s->events()[1].run_id, "run_2");
}

TEST_F(StoreTest, TornLastEventLineIsQuarantined) {
  {
    auto s = make();
    model::AdoptionEvent e;
    e.type = "adopt";
    e.run_id = "run_1";
    ASSERT_TRUE(s->append_event(e).ok());
  }
  std::ofstream(root_ / "active" / "events.jsonl", std::ios::app) << "{\"seq\":2,\"crc\":\"0";
  auto s = WorkspaceStore::open(root_);
  ASSERT_TRUE(s.ok()) << s.error().to_string();
  EXPECT_EQ(s.value()->events().size(), 1u);
  EXPECT_FALSE(s.value()->open_report().quarantined_event_line.empty());
  EXPECT_TRUE(fs::exists(root_ / "active" / "events.quarantine.jsonl"));
  // The next append continues the sequence cleanly.
  model::AdoptionEvent e;
  e.type = "adopt";
  EXPECT_EQ(s.value()->append_event(e).value().seq, 2u);
}

TEST_F(StoreTest, CorruptMiddleEventLineRefusesOpen) {
  {
    auto s = make();
    model::AdoptionEvent e;
    e.type = "adopt";
    ASSERT_TRUE(s->append_event(e).ok());
    ASSERT_TRUE(s->append_event(e).ok());
  }
  auto text = read_file(root_ / "active" / "events.jsonl").value();
  text[text.find("adopt")] = 'X';  // damage line 1, keep line 2 intact
  ASSERT_TRUE(write_file_atomic(root_ / "active" / "events.jsonl", text).ok());
  auto s = WorkspaceStore::open(root_);
  ASSERT_FALSE(s.ok());
  EXPECT_EQ(s.error().code, "store.corrupt");
}

TEST(Model, OutcomeRules) {
  auto check = [](CheckClass c, CheckStatus s, bool enabled = true) {
    CheckResult r;
    r.check_class = c;
    r.status = s;
    r.enabled = enabled;
    return r;
  };
  using C = CheckClass;
  using S = CheckStatus;
  EXPECT_EQ(model::compute_outcome({}), Outcome::NotEvaluated);
  EXPECT_EQ(model::compute_outcome({check(C::Advisory, S::Failed)}), Outcome::NotEvaluated);
  EXPECT_EQ(model::compute_outcome({check(C::Mandatory, S::Passed), check(C::Required, S::Passed),
                                    check(C::Advisory, S::Failed)}),
            Outcome::Passed);
  EXPECT_EQ(model::compute_outcome({check(C::Mandatory, S::Passed), check(C::Required, S::Skipped)}),
            Outcome::Inconclusive);
  EXPECT_EQ(model::compute_outcome({check(C::Required, S::Skipped), check(C::Required, S::Failed)}),
            Outcome::Failed);
  EXPECT_EQ(model::compute_outcome({check(C::Required, S::Passed),
                                    check(C::Optional, S::Failed, /*enabled=*/false)}),
            Outcome::Passed);
  EXPECT_EQ(model::compute_outcome({check(C::Required, S::Passed), check(C::Optional, S::Failed)}),
            Outcome::Failed);
}

TEST(Model, ReadsWithMissingFieldsUseDefaults) {
  const auto j = model::Json::parse(R"({"schema":"mscal.run.v1","id":"run_x","status":"succeeded"})");
  const auto r = j.get<model::Run>();
  EXPECT_EQ(r.id, "run_x");
  EXPECT_EQ(r.status, model::RunStatus::Succeeded);
  EXPECT_TRUE(r.artifacts.empty());
  EXPECT_EQ(r.validation_data.mode, "holdout");
  // Run schema v2 reads v1 (inputs without area_of_use).
  EXPECT_STREQ(model::Run::kPreviousSchema, "mscal.run.v1");
  const auto v1 = model::Json::parse(R"({"schema":"mscal.run.v1","id":"run_y","inputs":[{"name":"intrinsics","source":"active",
                                          "run_id":"run_a","validation_id":"val_a"}]})").get<model::Run>();
  ASSERT_EQ(v1.inputs.size(), 1u);
  EXPECT_TRUE(v1.inputs[0].area_of_use.is_null());
}

TEST(Model, SlotKey) {
  EXPECT_EQ(model::slot_key("camera_intrinsics", {"snr_a"}), "camera_intrinsics:snr_a");
  EXPECT_EQ(model::slot_key("camera_imu", {"snr_c", "snr_i"}), "camera_imu:snr_c,snr_i");
}

TEST_F(StoreTest, PreviousTaskSchemaIsReadAndUpgraded) {
  auto s = make();
  // A v1 task file (written before input_sources existed).
  std::ofstream(root_ / "tasks" / "tsk_v1.json") << R"({"schema": "mscal.task.v1", "id": "tsk_v1", "name": "old",
      "kind": "camera_intrinsics", "sensors": ["snr_a"], "revision": 3})";
  auto t = s->task("tsk_v1");
  ASSERT_TRUE(t.ok()) << t.error().to_string();
  EXPECT_EQ(t.value().schema, model::Task::kSchema);  // upgraded in memory
  EXPECT_TRUE(t.value().input_sources.empty());       // v1: every input binds the Active result
  EXPECT_EQ(t.value().revision, 3);
  // An unknown schema is still refused.
  std::ofstream(root_ / "tasks" / "tsk_v9.json") << R"({"schema": "mscal.task.v9", "id": "tsk_v9"})";
  EXPECT_EQ(s->task("tsk_v9").error().code, "store.schema");
}

TEST_F(StoreTest, ParameterSetsAreImmutableWithContentHash) {
  auto s = make();
  model::ExternalParameterSet p;
  p.id = new_id("par");
  p.kind = "camera_intrinsics";
  p.source.type = "datasheet";
  auto added = s->add_parameters(p);
  ASSERT_TRUE(added.ok());
  EXPECT_FALSE(added.value().content_sha256.empty());
  EXPECT_FALSE(s->add_parameters(p).ok());  // same id: never overwritten
  EXPECT_EQ(s->parameters(p.id).value().source.type, "datasheet");
  EXPECT_EQ(s->parameter_sets().size(), 1u);
}

}  // namespace
}  // namespace mscal
