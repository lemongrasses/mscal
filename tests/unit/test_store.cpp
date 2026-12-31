#include <gtest/gtest.h>

#include <fstream>
#include <iterator>

#include "mscal/core/ids.hpp"
#include "mscal/store/workspace_store.hpp"

namespace mscal {
namespace {

using model::CheckClass;
using model::CheckResult;
using model::CheckStatus;
using model::Outcome;
using store::WorkspaceStore;

std::string slurp(const fs::path& p) {
  std::ifstream in(p, std::ios::binary);
  return std::string((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
}

void write_text(const fs::path& p, const std::string& text) {
  std::ofstream out(p, std::ios::binary | std::ios::trunc);
  out << text;
}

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

const model::Json kSquare = {{"type", "checkerboard"}, {"rows", 8}, {"cols", 9}, {"square_size_m", 0.06}};
const model::Json kTwoSizes = {{"type", "checkerboard"}, {"rows", 8}, {"cols", 9}, {"col_spacing_m", 0.05975}, {"row_spacing_m", 0.06}};

// v3 is written for a board that an older program would take for another one, and for nothing else (ADR-0013).
TEST_F(StoreTest, OnlyABoardWithTwoSquareSizesNeedsTheNewestVersion) {
  auto s = make();
  const auto schema = [](const fs::path& p) { return model::Json::parse(slurp(p))["schema"].get<std::string>(); };
  model::Task t;
  t.id = "tsk_a", t.settings["target"] = kTwoSizes;
  ASSERT_TRUE(s->save_task(t).ok());
  EXPECT_EQ(schema(root_ / "tasks" / "tsk_a.json"), "mscal.task.v3");
  auto back = s->task("tsk_a").value();
  EXPECT_EQ(back.schema, "mscal.task.v3");
  EXPECT_EQ(back.settings["target"], kTwoSizes);
  back.settings["target"] = kSquare;  // square again
  ASSERT_TRUE(s->save_task(back).ok());
  EXPECT_EQ(schema(root_ / "tasks" / "tsk_a.json"), "mscal.task.v2");

  for (const char* where : {"settings", "selection"}) {
    model::Run r;
    r.id = new_id("run");
    (std::string(where) == "settings" ? r.settings["target"] : r.selection["resolved_target"]) = kTwoSizes;
    ASSERT_TRUE(s->begin_run(r).ok());
    EXPECT_EQ(schema(s->run_dir(r.id) / "run.json"), "mscal.run.v3") << where;
    ASSERT_TRUE(s->update_running(r).ok());
    EXPECT_EQ(schema(s->run_dir(r.id) / "run.json"), "mscal.run.v3") << where;
    ASSERT_TRUE(s->seal_run(r).ok());
    EXPECT_EQ(schema(s->run_dir(r.id) / "run.json"), "mscal.run.v3") << where;
    EXPECT_EQ(s->verify_run(r.id).state, WorkspaceStore::Seal::Verified);
    EXPECT_EQ(s->run(r.id).value().schema, "mscal.run.v3");
  }
}

// A later program may add to a board's description without a new version, because this one does not read past what it does not know.
TEST_F(StoreTest, ABoardDescribedWithSomethingNewIsRefused) {
  auto s = make();
  model::Json bent = kTwoSizes;
  bent["bend_mm"] = 1.5;
  const auto refused = [](const auto& r) {
    ASSERT_FALSE(r.ok());
    EXPECT_EQ(r.error().code, "store.schema");
    EXPECT_NE(r.error().message.find("'bend_mm'"), std::string::npos) << r.error().message;
    EXPECT_NE(r.error().message.find("written by a newer mscal"), std::string::npos) << r.error().message;
  };
  write_text(root_ / "tasks" / "tsk_b.json", model::Json{{"schema", "mscal.task.v3"}, {"id", "tsk_b"}, {"settings", {{"target", bent}}}}.dump());
  refused(s->task("tsk_b"));
  fs::create_directories(root_ / "runs" / "run_b");
  write_text(root_ / "runs" / "run_b" / "run.json", model::Json{{"schema", "mscal.run.v3"}, {"id", "run_b"}, {"selection", {{"resolved_target", bent}}}}.dump());
  refused(s->run("run_b"));
  write_text(root_ / "page_board.json", model::Json{{"schema", "mscal.page_board.v1"}, {"target", bent}}.dump());
  refused(s->page_board());
  EXPECT_EQ(s->unreadable_records().size(), 3u);
  // Older versions are read as tolerantly as before.
  write_text(root_ / "tasks" / "tsk_c.json", model::Json{{"schema", "mscal.task.v2"}, {"id", "tsk_c"}, {"settings", {{"target", bent}}}}.dump());
  EXPECT_TRUE(s->task("tsk_c").ok());
  write_text(root_ / "page_board.json", model::Json{{"schema", "mscal.page_board.v2"}, {"target", kTwoSizes}}.dump());
  EXPECT_EQ(s->page_board().error().code, "store.schema");
}

TEST_F(StoreTest, ACutOffRunOfANewerProgramIsLeftAlone) {
  make().reset();
  model::Json bent = kTwoSizes;
  bent["bend_mm"] = 1.5;
  const std::map<std::string, model::Json> runs{
      {"run_later", {{"schema", "mscal.run.v4"}, {"id", "run_later"}, {"status", "running"}}},
      {"run_field", {{"schema", "mscal.run.v3"}, {"id", "run_field"}, {"status", "running"}, {"settings", {{"target", bent}}}}},
      {"run_two", {{"schema", "mscal.run.v3"}, {"id", "run_two"}, {"status", "running"}, {"settings", {{"target", kTwoSizes}}}}}};
  for (const auto& [id, j] : runs) {
    fs::create_directories(root_ / "runs" / (id + ".partial"));
    write_text(root_ / "runs" / (id + ".partial") / "run.json", j.dump());
  }
  auto s = WorkspaceStore::open(root_);
  ASSERT_TRUE(s.ok()) << s.error().to_string();
  EXPECT_EQ(s.value()->open_report().aborted_runs, std::vector<std::string>{"run_two"});
  for (const char* id : {"run_later", "run_field"}) EXPECT_EQ(slurp(root_ / "runs" / (std::string(id) + ".partial") / "run.json"), runs.at(id).dump()) << id;
  EXPECT_EQ(s.value()->unreadable_records().size(), 2u);
  const auto two = s.value()->run("run_two").value();  // of this program: closed, with its board
  EXPECT_EQ(two.status, model::RunStatus::Aborted);
  EXPECT_EQ(two.settings["target"], kTwoSizes);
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

// A sealed record's content hash is written, exported as provenance and now checked. These are the
// controls the scheme was accepted on: reformatting the file must not raise a false alarm, a changed
// value must, and a record of the previous schema version must still verify (hashing the record this
// build would construct from it would report every run sealed before run.v2 as modified).
TEST_F(StoreTest, SealVerificationCatchesAChangedValueAndNotAReformattedFile) {
  using Seal = WorkspaceStore::Seal;
  fs::path file;
  std::string sealed_hash;
  {
    auto s = make();
    model::Run run;
    run.id = new_id("run");
    run.task_id = "tsk_x";
    run.kind = "camera_intrinsics";
    run.algorithm_id = "camera_intrinsics.opencv";
    run.status = model::RunStatus::Succeeded;
    run.result = {{"intrinsics", {{"fx", 500.2196963792596}, {"fy", 500.3}, {"cx", 320.0}, {"cy", 240.0}}}};
    ASSERT_TRUE(s->begin_run(run).ok());
    auto sealed = s->seal_run(run);
    ASSERT_TRUE(sealed.ok()) << sealed.error().to_string();
    sealed_hash = sealed.value().content_sha256;
    ASSERT_FALSE(sealed_hash.empty());
    file = s->run_dir(run.id) / "run.json";
    EXPECT_EQ(s->verify_run(run.id).state, Seal::Verified);
  }
  ASSERT_TRUE(fs::exists(file));

  // Untouched.
  auto check = WorkspaceStore::verify_seal(file);
  EXPECT_EQ(check.state, Seal::Verified);
  EXPECT_EQ(check.stored, sealed_hash);

  // Re-indented and with its keys written in another order: the same content, so still verified
  // (content_hash always dumps the parsed JSON compact).
  const model::Json parsed = model::Json::parse(slurp(file));
  write_text(file, parsed.dump(4) + "\n");
  EXPECT_EQ(WorkspaceStore::verify_seal(file).state, Seal::Verified) << "re-indenting is not a change of content";
  write_text(file, parsed.dump());
  EXPECT_EQ(WorkspaceStore::verify_seal(file).state, Seal::Verified);

  // One value changed in the last digit, the hash left as it was.
  model::Json changed = parsed;
  changed["result"]["intrinsics"]["fx"] = 500.2196963792597;
  write_text(file, changed.dump(1));
  const auto bad = WorkspaceStore::verify_seal(file);
  EXPECT_EQ(bad.state, Seal::Modified);
  EXPECT_EQ(bad.stored, sealed_hash);
  EXPECT_NE(bad.computed, sealed_hash);

  // A record of the previous schema version verifies: the file is hashed as stored, never as this
  // build would rebuild it (load_record would upgrade run.v1 to run.v2 in memory).
  model::Json old = parsed;
  old["schema"] = model::Run::kPreviousSchema;
  old.erase("content_sha256");
  old["content_sha256"] = WorkspaceStore::content_hash(old);
  write_text(file, old.dump(2));
  EXPECT_EQ(WorkspaceStore::verify_seal(file).state, Seal::Verified) << "a previous-schema record must not read as modified";

  // Not sealed, and unreadable.
  model::Json running = parsed;
  running["content_sha256"] = "";
  write_text(file, running.dump());
  EXPECT_EQ(WorkspaceStore::verify_seal(file).state, Seal::NotSealed);
  write_text(file, "{ not json");
  EXPECT_EQ(WorkspaceStore::verify_seal(file).state, Seal::Unreadable);
}

// A record the build cannot read is left out of the list it belongs to, so the store can say what it
// could not read and why -- and says which side is newer when a schema does not match, because that
// is the difference between "update mscal" and "this file is damaged".
TEST_F(StoreTest, UnreadableRecordsAreAccountedForNotDropped) {
  auto s = make();
  model::Validation good;
  good.run_id = "run_a";
  good.outcome = Outcome::Passed;
  ASSERT_TRUE(s->add_validation(good).ok());
  EXPECT_EQ(s->validations().size(), 1u);
  EXPECT_TRUE(s->unreadable_records().empty());

  const fs::path broken = root_ / "validations" / "val_broken.json";
  write_text(broken, "{ not json");
  EXPECT_EQ(s->validations().size(), 1u) << "an unreadable record cannot be listed";
  ASSERT_EQ(s->unreadable_records().size(), 1u);
  EXPECT_NE(s->unreadable_records()[0].find("val_broken.json"), std::string::npos) << s->unreadable_records()[0];

  // Written by a newer mscal.
  const model::Json newer = {{"schema", "mscal.validation.v99"}, {"id", "val_future"}};
  write_text(broken, newer.dump());
  EXPECT_EQ(s->validations().size(), 1u);
  const auto why = s->unreadable_records();
  ASSERT_EQ(why.size(), 1u);
  EXPECT_NE(why[0].find("newer mscal"), std::string::npos) << why[0];
  EXPECT_NE(why[0].find("mscal.validation.v99"), std::string::npos) << why[0];

  // A schema version too large for the type it is parsed into is read as a mismatch, not a crash
  // (std::stol aborted mscal here, KI-10).
  write_text(broken, model::Json({{"schema", "mscal.validation.v99999999999999999999"}, {"id", "v"}}).dump());
  EXPECT_EQ(s->validations().size(), 1u);
  ASSERT_EQ(s->unreadable_records().size(), 1u);
  EXPECT_NE(s->unreadable_records()[0].find("v99999999999999999999"), std::string::npos)
      << s->unreadable_records()[0];

  // A record with no schema field at all is not read as if it matched a type that has no previous
  // version (model::Validation is one): it is reported like any other record that cannot be read.
  write_text(broken, model::Json({{"id", "val_no_schema"}}).dump());
  EXPECT_EQ(s->validations().size(), 1u);
  ASSERT_EQ(s->unreadable_records().size(), 1u);
  EXPECT_NE(s->unreadable_records()[0].find("(none)"), std::string::npos) << s->unreadable_records()[0];

  // Repaired: the account does not keep an old problem alive.
  fs::remove(broken);
  EXPECT_EQ(s->validations().size(), 1u);
  EXPECT_TRUE(s->unreadable_records().empty()) << "a record that is gone must not leave a problem behind";
}

}  // namespace
}  // namespace mscal
