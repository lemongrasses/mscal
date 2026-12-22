// Workflow overview (engine::plan_workflow) on a synthetic rig: steps from sensors and algorithm
// declarations, order from the dependency graph, states through run -> validate -> adopt, staleness.

#include <gtest/gtest.h>

#include <algorithm>
#include <cstdio>
#include <fstream>
#include <numeric>

#include <opencv2/imgcodecs.hpp>

#include "mscal/core/ids.hpp"
#include "mscal/engine/engine.hpp"
#include "mscal/engine/evidence.hpp"
#include "mscal/engine/workflow.hpp"
#include "synthetic.hpp"

namespace mscal::engine {
namespace {

using model::Outcome;
using model::RunStatus;
using model::ValidationMode;

void write_text(const fs::path& p, const std::string& text) {
  fs::create_directories(p.parent_path());
  std::ofstream(p) << text;
}

class WorkflowTest : public ::testing::Test {
 protected:
  static void SetUpTestSuite() {
    data_ = new fs::path(fs::temp_directory_path() / ("mscal_workflow_data_" + new_id("t")));
    // Board sweep for cam0 intrinsics (rendered, known intrinsics).
    const fs::path board = *data_ / "board";
    fs::create_directories(board);
    const cv::Matx33d K(500, 0, 320, 0, 500, 240, 0, 0, 1);
    auto poses = testing::random_poses(30, 8 * 0.03, 5 * 0.03, 21);
    testing::push_to_edges(poses, 8 * 0.03, 5 * 0.03, K, {640, 480});  // corners reach the image edges (radial_coverage)
    for (std::size_t i = 0; i < poses.size(); ++i) {
      char name[32];
      std::snprintf(name, sizeof(name), "%019zu.png", 1000000000 + i * 50000000);
      cv::imwrite((board / name).string(), testing::render_checkerboard(K, poses[i], 6, 9, 0.03, {640, 480}));
    }
    // A rig recording in the ASL layout with cam0, imu0 and lidar0 (content irrelevant here).
    const fs::path m = *data_ / "rig" / "mav0";
    fs::create_directories(m / "cam0" / "data");
    fs::copy_file(board / "0000000001000000000.png", m / "cam0" / "data" / "1000000000.png");
    write_text(m / "cam0" / "data.csv", "#timestamp [ns],filename\n1000000000,1000000000.png\n");
    write_text(m / "imu0" / "data.csv",
               "#timestamp [ns],w_RS_S_x [rad s^-1],w_RS_S_y [rad s^-1],w_RS_S_z [rad s^-1],a_RS_S_x [m s^-2],"
               "a_RS_S_y [m s^-2],a_RS_S_z [m s^-2]\n1000000000,0,0,0,0,0,9.81\n1005000000,0,0,0,0,0,9.81\n");
    fs::create_directories(m / "lidar0" / "data");
    const float rec[5] = {1.f, 2.f, 3.f, 7.f, 0.f};
    std::ofstream(m / "lidar0" / "data" / "1000000000.xyzit", std::ios::binary)
        .write(reinterpret_cast<const char*>(rec), sizeof(rec));
    write_text(m / "lidar0" / "data.csv", "#timestamp [ns],filename\n1000000000,1000000000.xyzit\n");
  }
  static void TearDownTestSuite() {
    fs::remove_all(*data_);
    delete data_;
  }

  void SetUp() override {
    root_ = fs::temp_directory_path() / ("mscal_workflow_ws_" + new_id("t"));
    engine_ = Engine::create_workspace(root_, "rig", model::WorkspaceKind::Project).value();
    for (const auto& [name, role] : std::vector<std::pair<std::string, model::SensorRole>>{
             {"cam0", model::SensorRole::Camera}, {"cam1", model::SensorRole::Camera}, {"imu0", model::SensorRole::Imu},
             {"lidar0", model::SensorRole::Lidar}, {"gnss0", model::SensorRole::Gnss}}) {
      ids_[name] = engine_->add_sensor(name, role).value().id;
    }
    DatasetImport board;
    board.path = *data_ / "board";
    board.reader = "image_folder";
    board.bindings["images"] = ids_["cam0"];
    board_ = engine_->import_dataset(board).value().id;
    DatasetImport rig;
    rig.path = *data_ / "rig";
    rig.reader = "euroc_asl";
    rig.bindings = {{"cam0", ids_["cam0"]}, {"imu0", ids_["imu0"]}, {"lidar0", ids_["lidar0"]}};
    auto r = engine_->import_dataset(rig);
    ASSERT_TRUE(r.ok()) << r.error().to_string();
  }
  void TearDown() override {
    engine_.reset();
    fs::remove_all(root_);
  }

  std::string key(const std::string& kind, const std::vector<std::string>& names) {
    std::vector<std::string> v;
    for (const auto& n : names) v.push_back(ids_[n]);
    return model::slot_key(kind, v);
  }
  static const WorkflowStep* find(const WorkflowPlan& p, const std::string& slot) {
    for (const auto& s : p.steps) {
      if (s.slot_key == slot) return &s;
    }
    return nullptr;
  }
  static int index_of(const WorkflowPlan& p, const std::string& slot) {
    for (std::size_t i = 0; i < p.steps.size(); ++i) {
      if (p.steps[i].slot_key == slot) return static_cast<int>(i);
    }
    return -1;
  }

  model::Task intrinsics_task() {
    TaskSpec spec;
    spec.kind = "camera_intrinsics";
    spec.sensors = {ids_["cam0"]};
    spec.dataset_ids = {board_};
    spec.settings["target"] = {{"type", "checkerboard"}, {"rows", 6}, {"cols", 9}, {"square_size_m", 0.03}};
    spec.settings["max_detect_frames"] = 0;
    return engine_->create_task(spec).value();
  }
  model::Run run(const std::string& task_id) { return engine_->start_run(task_id).value()->wait().value(); }

  // A sealed, accepted and adopted run built by hand (algorithms that cannot run on the toy rig data).
  model::Run adopt_by_hand(const std::string& kind, const std::vector<std::string>& sensors,
                           const std::vector<model::InputBinding>& inputs) {
    auto& st = engine_->store();
    model::Run r;
    r.id = new_id("run");
    r.kind = kind;
    r.sensors = sensors;
    r.status = RunStatus::Succeeded;
    r.inputs = inputs;
    EXPECT_TRUE(st.begin_run(r).ok());
    r = st.seal_run(r).value();
    model::Validation v;
    v.run_id = r.id;
    v.mode = ValidationMode::Acceptance;
    v.outcome = Outcome::Passed;
    v = st.add_validation(v).value();
    model::AdoptionEvent e;
    e.type = "adopt";
    e.slot_key = model::slot_key(kind, sensors);
    e.run_id = r.id;
    e.validation_id = v.id;
    EXPECT_TRUE(st.append_event(e).ok());
    return r;
  }

  static fs::path* data_;
  fs::path root_;
  std::unique_ptr<Engine> engine_;
  std::map<std::string, std::string> ids_;
  std::string board_;
};
fs::path* WorkflowTest::data_ = nullptr;

TEST_F(WorkflowTest, StepsFollowSensorsDataAndDependencies) {
  const auto plan = plan_workflow(*engine_);
  // Single-sensor kinds for every fitting sensor; pairs only where a dataset holds both sensors.
  const auto* i0 = find(plan, key("camera_intrinsics", {"cam0"}));
  const auto* i1 = find(plan, key("camera_intrinsics", {"cam1"}));
  const auto* noise = find(plan, key("imu_noise", {"imu0"}));
  const auto* ci = find(plan, key("camera_imu", {"cam0", "imu0"}));
  const auto* lc = find(plan, key("lidar_camera", {"cam0", "lidar0"}));
  const auto* li = find(plan, key("lidar_imu", {"lidar0", "imu0"}));
  ASSERT_TRUE(i0 && i1 && noise && ci && lc && li);
  EXPECT_EQ(find(plan, key("camera_imu", {"cam1", "imu0"})), nullptr);    // no data with cam1 + imu0
  EXPECT_EQ(find(plan, key("lidar_camera", {"cam1", "lidar0"})), nullptr);
  EXPECT_EQ(find(plan, key("camera_imu_rotation", {"cam0", "imu0"})), nullptr);  // covered by camera_imu
  EXPECT_EQ(plan.steps.size(), 6u);
  const auto notes = std::accumulate(plan.notes.begin(), plan.notes.end(), std::string());
  EXPECT_NE(notes.find("cam1 + imu0"), std::string::npos) << notes;
  EXPECT_NE(notes.find("gnss0"), std::string::npos) << notes;

  // Order: stage 0 before stage 1; the consumer after its upstream.
  EXPECT_EQ(i0->stage, 0);
  EXPECT_EQ(li->stage, 0);
  EXPECT_EQ(ci->stage, 1);
  ASSERT_EQ(ci->upstream.size(), 1u);
  EXPECT_EQ(ci->upstream[0], i0->slot_key);
  EXPECT_LT(index_of(plan, i0->slot_key), index_of(plan, ci->slot_key));
  EXPECT_LT(index_of(plan, li->slot_key), index_of(plan, ci->slot_key));  // fewer sensors, same stage first otherwise
  for (std::size_t i = 1; i < plan.steps.size(); ++i) EXPECT_LE(plan.steps[i - 1].stage, plan.steps[i].stage);

  // States before anything was done.
  EXPECT_EQ(i0->state, StepState::NoTask);
  EXPECT_EQ(i0->action, StepAction::CreateTask);
  // The board sweep is suitable; the rig recording's single cam0 frame is below the min_views check.
  ASSERT_EQ(i0->datasets.size(), 1u);
  ASSERT_EQ(i0->unsuitable.size(), 1u);
  EXPECT_NE(i0->unsuitable[0].find("has 1 samples"), std::string::npos) << i0->unsuitable[0];
  EXPECT_NE(i0->unsuitable[0].find("at least 10"), std::string::npos) << i0->unsuitable[0];
  EXPECT_EQ(i1->state, StepState::NeedsData);
  EXPECT_EQ(i1->action, StepAction::ImportData);
  EXPECT_EQ(ci->state, StepState::WaitingForUpstream);
  EXPECT_EQ(ci->upstream_missing, ci->upstream);
  EXPECT_EQ(lc->state, StepState::WaitingForUpstream);
  EXPECT_EQ(li->state, StepState::NoTask);
  EXPECT_EQ(plan.next, index_of(plan, i0->slot_key));
  // What a passed validation does not establish travels with the LiDAR steps only.
  EXPECT_FALSE(lc->caution.empty());
  EXPECT_FALSE(li->caution.empty());
  EXPECT_TRUE(i0->caution.empty());
  EXPECT_FALSE(noise->recording.empty());

  // Sensors overview.
  ASSERT_EQ(plan.sensors.size(), 5u);
  EXPECT_EQ(plan.sensors[0].name, "cam0");
  EXPECT_EQ(plan.sensors[0].streams, 2u);
  EXPECT_EQ(plan.sensors[0].steps, 3u);  // intrinsics, camera-IMU, LiDAR-camera
  EXPECT_FALSE(plan.sensors[4].calibratable);
  const auto j = to_json(plan);
  EXPECT_EQ(j["steps"].size(), 6u);
  EXPECT_EQ(j["steps"][0]["state"], "no_task");
}

TEST_F(WorkflowTest, StatesFollowRunValidateAdoptAndStaleness) {
  const std::string slot = key("camera_intrinsics", {"cam0"});
  const auto task = intrinsics_task();
  auto plan = plan_workflow(*engine_);
  EXPECT_EQ(find(plan, slot)->state, StepState::NotRun);
  EXPECT_EQ(find(plan, slot)->task_id, task.id);

  const auto r1 = run(task.id);
  ASSERT_EQ(r1.status, RunStatus::Succeeded) << r1.message;
  plan = plan_workflow(*engine_);
  EXPECT_EQ(find(plan, slot)->state, StepState::NeedsValidation);
  EXPECT_EQ(find(plan, slot)->run_id, r1.id);

  // Exploratory validations do not count.
  ASSERT_TRUE(engine_->validate(r1.id, ValidationMode::Exploratory).ok());
  EXPECT_EQ(find(plan_workflow(*engine_), slot)->state, StepState::NeedsValidation);

  const auto v1 = engine_->validate(r1.id, ValidationMode::Acceptance).value();
  ASSERT_EQ(v1.outcome, Outcome::Passed);
  plan = plan_workflow(*engine_);
  EXPECT_EQ(find(plan, slot)->state, StepState::ReadyToAdopt);
  EXPECT_EQ(find(plan, slot)->action, StepAction::Adopt);
  EXPECT_EQ(find(plan, slot)->validation_id, v1.id);
  EXPECT_EQ(plan.next, index_of(plan, slot));

  ASSERT_TRUE(engine_->adopt(v1.id, "t").ok());
  plan = plan_workflow(*engine_);
  EXPECT_EQ(find(plan, slot)->state, StepState::Active);
  EXPECT_EQ(find(plan, slot)->action, StepAction::None);
  // The camera-IMU step no longer waits; the next step moves on to the first open one.
  const std::string ci = key("camera_imu", {"cam0", "imu0"});
  EXPECT_EQ(find(plan, ci)->state, StepState::NoTask);
  EXPECT_NE(plan.next, index_of(plan, slot));
  EXPECT_EQ(plan.sensors[0].active, 1u);

  // A downstream result bound to this Active run, then a new intrinsics run adopted: stale.
  model::InputBinding in;
  in.name = "intrinsics";
  in.source = "active";
  in.slot_key = slot;
  in.run_id = r1.id;
  in.validation_id = v1.id;
  adopt_by_hand("camera_imu", {ids_["cam0"], ids_["imu0"]}, {in});
  EXPECT_EQ(find(plan_workflow(*engine_), ci)->state, StepState::Active);
  const auto r2 = run(task.id);
  ASSERT_TRUE(engine_->adopt(engine_->validate(r2.id, ValidationMode::Acceptance).value().id, "t").ok());
  plan = plan_workflow(*engine_);
  const auto* step = find(plan, ci);
  EXPECT_EQ(step->state, StepState::ActiveNotValid);
  EXPECT_EQ(step->action, StepAction::Rerun);
  EXPECT_EQ(plan.next, index_of(plan, ci));  // started work first, before steps without a task
  ASSERT_FALSE(step->details.empty());
  EXPECT_NE(step->details[0].find("stale"), std::string::npos);

  // A covered kind shows up (not suggested) once it has records.
  adopt_by_hand("camera_imu_rotation", {ids_["cam0"], ids_["imu0"]}, {});
  plan = plan_workflow(*engine_);
  const auto* rot = find(plan, key("camera_imu_rotation", {"cam0", "imu0"}));
  ASSERT_NE(rot, nullptr);
  EXPECT_FALSE(rot->suggested);
}

TEST_F(WorkflowTest, SuggestedTaskReusesTheTargetOfTheSameData) {
  auto plan = plan_workflow(*engine_);
  auto spec = suggest_task(*engine_, *find(plan, key("camera_intrinsics", {"cam0"})));
  EXPECT_EQ(spec.algorithm_id, "camera_intrinsics.opencv");
  EXPECT_EQ(spec.sensors, std::vector<std::string>{ids_["cam0"]});
  ASSERT_EQ(spec.dataset_ids.size(), 1u);
  EXPECT_EQ(spec.name, "cam0 camera intrinsics");
  EXPECT_FALSE(spec.settings.contains("target"));  // nothing to copy from yet
  EXPECT_TRUE(suggest_task(*engine_, *find(plan, key("imu_noise", {"imu0"}))).settings.empty());  // takes no target

  const auto task = intrinsics_task();
  ASSERT_TRUE(engine_->adopt(engine_->validate(run(task.id).id, ValidationMode::Acceptance).value().id, "t").ok());
  plan = plan_workflow(*engine_);
  spec = suggest_task(*engine_, *find(plan, key("camera_imu", {"cam0", "imu0"})));
  EXPECT_EQ(spec.sensors, (std::vector<std::string>{ids_["cam0"], ids_["imu0"]}));
  EXPECT_EQ(spec.settings["target"], task.settings["target"]);  // same camera
  EXPECT_TRUE(engine_->create_task(spec).ok());
}

TEST_F(WorkflowTest, SeveralTasksPerSlotNewestRunDecides) {
  const std::string slot = key("camera_intrinsics", {"cam0"});
  const auto a = intrinsics_task();
  const auto b = intrinsics_task();
  ASSERT_EQ(run(a.id).status, RunStatus::Succeeded);
  auto plan = plan_workflow(*engine_);
  EXPECT_EQ(find(plan, slot)->tasks.size(), 2u);
  EXPECT_EQ(find(plan, slot)->task_id, a.id);
  EXPECT_EQ(find(plan, slot)->state, StepState::NeedsValidation);
  // A newer run on the other task takes over.
  ASSERT_EQ(run(b.id).status, RunStatus::Succeeded);
  plan = plan_workflow(*engine_);
  EXPECT_EQ(find(plan, slot)->task_id, b.id);
}

// Hand-built records for states the toy data cannot produce by running.
class WorkflowStatesTest : public WorkflowTest {
 protected:
  model::Run seal(const std::string& kind, const std::vector<std::string>& sensors, RunStatus status,
                  const std::vector<model::InputBinding>& inputs = {}, const std::string& task_id = "") {
    model::Run r;
    r.id = new_id("run");
    r.kind = kind;
    r.sensors = sensors;
    r.task_id = task_id;
    r.status = status;
    r.inputs = inputs;
    EXPECT_TRUE(engine_->store().begin_run(r).ok());
    return engine_->store().seal_run(r).value();
  }
  model::Validation accept(const model::Run& r, model::Outcome outcome = Outcome::Passed) {
    model::Validation v;
    v.run_id = r.id;
    v.mode = ValidationMode::Acceptance;
    v.task_id = r.task_id;      // as the program writes it
    v.acceptance_revision = 1;  // a new task's revision
    v.compatibility = "compatible";
    v.outcome = outcome;
    return engine_->store().add_validation(v).value();
  }
  void adopt(const model::Run& r, const model::Validation& v) {
    model::AdoptionEvent e;
    e.type = "adopt";
    e.slot_key = model::slot_key(r.kind, r.sensors);
    e.run_id = r.id;
    e.validation_id = v.id;
    ASSERT_TRUE(engine_->store().append_event(e).ok());
  }
  model::InputBinding bound_to(const model::Run& upstream, const model::Validation& v) {
    model::InputBinding in;
    in.name = "intrinsics";
    in.source = "active";
    in.slot_key = model::slot_key(upstream.kind, upstream.sensors);
    in.run_id = upstream.id;
    in.validation_id = v.id;
    return in;
  }
  std::vector<std::string> ci_sensors() { return {ids_["cam0"], ids_["imu0"]}; }
};

TEST_F(WorkflowStatesTest, EmptyStreamsAndShortRecordingsAreNotSuitable) {
  // A recording that lists images that are missing (count 0) for cam1, and 5 s of IMU data for imu0.
  const fs::path m = root_ / "partial" / "mav0";
  fs::create_directories(m / "cam1" / "data");
  write_text(m / "cam1" / "data.csv", "#timestamp [ns],filename\n1000000000,1000000000.png\n1050000000,1050000000.png\n");
  std::string imu = "#timestamp [ns],w_RS_S_x [rad s^-1],w_RS_S_y [rad s^-1],w_RS_S_z [rad s^-1],a_RS_S_x [m s^-2],"
                    "a_RS_S_y [m s^-2],a_RS_S_z [m s^-2]\n";
  for (int i = 0; i <= 1000; ++i) imu += std::to_string(1000000000LL + i * 5000000LL) + ",0,0,0,0,0,9.81\n";
  write_text(m / "imu0" / "data.csv", imu);
  DatasetImport imp;
  imp.path = root_ / "partial";
  imp.reader = "euroc_asl";
  imp.name = "partial";
  imp.bindings = {{"cam1", ids_["cam1"]}, {"imu0", ids_["imu0"]}};
  ASSERT_TRUE(engine_->import_dataset(imp).ok());

  auto plan = plan_workflow(*engine_);
  const auto* cam1 = find(plan, key("camera_intrinsics", {"cam1"}));
  ASSERT_NE(cam1, nullptr);
  EXPECT_EQ(cam1->state, StepState::NeedsData);
  EXPECT_EQ(cam1->label, "Needs suitable data");
  ASSERT_EQ(cam1->unsuitable.size(), 1u);
  EXPECT_NE(cam1->unsuitable[0].find("cam1 (cam1) has no data (2 listed files missing)"), std::string::npos) << cam1->unsuitable[0];
  // The pair is listed (both sensors are bound) but not suitable either: the camera stream is empty.
  const auto* pair = find(plan, key("camera_imu", {"cam1", "imu0"}));
  ASSERT_NE(pair, nullptr);
  EXPECT_FALSE(pair->unsuitable.empty());
  // IMU noise: 5 s against the 2 h of the duration check; the rig's IMU (2 samples, 5 ms) is too short too.
  const auto* noise = find(plan, key("imu_noise", {"imu0"}));
  ASSERT_NE(noise, nullptr);
  EXPECT_EQ(noise->state, StepState::NeedsData);
  EXPECT_TRUE(noise->datasets.empty());
  ASSERT_EQ(noise->unsuitable.size(), 2u);
  const std::string all = noise->unsuitable[0] + noise->unsuitable[1];
  EXPECT_NE(all.find("partial: imu0 has 5 s of data; IMU noise (Allan variance) needs 2.0 h or more with the IMU at rest"),
            std::string::npos) << all;
  EXPECT_NE(noise->summary.find("No suitable recording yet"), std::string::npos);
  EXPECT_EQ(noise->action, StepAction::ImportData);

  // A task that formally lowers the duration threshold makes the recording acceptable for that task.
  TaskSpec spec;
  spec.kind = "imu_noise";
  spec.sensors = {ids_["imu0"]};
  spec.dataset_ids = {engine_->store().datasets().back().id};
  spec.thresholds = {{"duration_s", 1.0}};
  ASSERT_TRUE(engine_->create_task(spec).ok());
  plan = plan_workflow(*engine_);
  noise = find(plan, key("imu_noise", {"imu0"}));
  EXPECT_EQ(noise->state, StepState::NotRun);
  EXPECT_EQ(noise->datasets.size(), 1u);
}

TEST_F(WorkflowStatesTest, CancelledAndAbortedRunsAreNotFailures) {
  TaskSpec spec;
  spec.kind = "lidar_imu";
  spec.sensors = {ids_["lidar0"], ids_["imu0"]};
  spec.dataset_ids = {engine_->store().datasets().back().id};
  const auto task = engine_->create_task(spec).value();
  const std::string li = key("lidar_imu", {"lidar0", "imu0"});
  seal("lidar_imu", spec.sensors, RunStatus::Cancelled, {}, task.id);
  auto plan = plan_workflow(*engine_);
  EXPECT_EQ(find(plan, li)->state, StepState::RunCancelled);
  EXPECT_EQ(find(plan, li)->phase, StepPhase::Cancelled);
  EXPECT_EQ(find(plan, li)->label, "Run cancelled");
  EXPECT_EQ(find(plan, li)->action, StepAction::Rerun);
  seal("lidar_imu", spec.sensors, RunStatus::Aborted, {}, task.id);
  EXPECT_EQ(find(plan_workflow(*engine_), li)->label, "Run aborted");
  seal("lidar_imu", spec.sensors, RunStatus::Failed, {}, task.id);
  EXPECT_EQ(find(plan_workflow(*engine_), li)->label, "Run failed");
}

TEST_F(WorkflowStatesTest, FailedStepHasAWayOutAndNotNowMovesTheNextStep) {
  // Intrinsics adopted (real run); camera-IMU has a run whose validation failed; an older run passed.
  const auto task = intrinsics_task();
  const auto r1 = run(task.id);
  const auto v1 = engine_->validate(r1.id, ValidationMode::Acceptance).value();
  ASSERT_TRUE(engine_->adopt(v1.id, "t").ok());
  const std::string ci = key("camera_imu", {"cam0", "imu0"});
  TaskSpec cs;
  cs.kind = "camera_imu";
  cs.sensors = ci_sensors();
  cs.dataset_ids = {engine_->store().datasets().back().id};
  cs.settings["target"] = {{"type", "checkerboard"}, {"rows", 6}, {"cols", 9}, {"square_size_m", 0.03}};
  const auto ct = engine_->create_task(cs).value();
  const auto older = seal("camera_imu", ci_sensors(), RunStatus::Succeeded, {bound_to(r1, v1)}, ct.id);
  accept(older, Outcome::Passed);
  const auto failed = seal("camera_imu", ci_sensors(), RunStatus::Succeeded, {bound_to(r1, v1)}, ct.id);
  accept(failed, Outcome::Failed);
  // Everything else out of the way: the other steps set to "not now", except the failed one.
  for (const auto& s : plan_workflow(*engine_).steps) {
    if (s.slot_key != ci && s.state != StepState::Active) ASSERT_TRUE(set_deferred(*engine_, s.slot_key, true).ok());
  }
  auto plan = plan_workflow(*engine_);
  const auto* step = find(plan, ci);
  EXPECT_EQ(step->state, StepState::ValidationFailed);
  EXPECT_EQ(step->label, "Validation failed");
  EXPECT_EQ(plan.next, index_of(plan, ci));
  const auto details = std::accumulate(step->details.begin(), step->details.end(), std::string());
  EXPECT_NE(details.find("Ways forward"), std::string::npos);
  EXPECT_NE(details.find(older.id + " passed its acceptance validation earlier"), std::string::npos) << details;
  // "Not now": the next step moves (here: nothing left), the state is still shown.
  ASSERT_TRUE(set_deferred(*engine_, ci, true).ok());
  plan = plan_workflow(*engine_);
  EXPECT_EQ(plan.next, -1);
  EXPECT_TRUE(find(plan, ci)->deferred);
  EXPECT_EQ(find(plan, ci)->state, StepState::ValidationFailed);
  // Back in the plan.
  ASSERT_TRUE(set_deferred(*engine_, ci, false).ok());
  EXPECT_EQ(plan_workflow(*engine_).next, index_of(plan, ci));
  // Deferral survives reopening the workspace.
  ASSERT_TRUE(set_deferred(*engine_, ci, true).ok());
  engine_.reset();
  engine_ = Engine::open_workspace(root_).value();
  EXPECT_TRUE(find(plan_workflow(*engine_), ci)->deferred);
  // Adopting the step (here the older passed run) clears "not now".
  const model::Validation* older_v = nullptr;
  const auto vals = engine_->store().validations();
  for (const auto& v : vals) {
    if (v.run_id == older.id) older_v = &v;
  }
  ASSERT_NE(older_v, nullptr);
  const auto adopted = engine_->adopt(older_v->id, "t");
  ASSERT_TRUE(adopted.ok()) << adopted.error().to_string();
  EXPECT_FALSE(find(plan_workflow(*engine_), ci)->deferred);
}

TEST_F(WorkflowStatesTest, DownstreamOutdatedAfterUpstreamChanges) {
  const auto task = intrinsics_task();
  const auto r1 = run(task.id);
  const auto v1 = engine_->validate(r1.id, ValidationMode::Acceptance).value();
  ASSERT_TRUE(engine_->adopt(v1.id, "t").ok());
  const std::string ci = key("camera_imu", {"cam0", "imu0"});
  const std::string lc = key("lidar_camera", {"cam0", "lidar0"});
  // camera-IMU adopted on r1; LiDAR-camera validated on r1 but not adopted.
  const auto c1 = seal("camera_imu", ci_sensors(), RunStatus::Succeeded, {bound_to(r1, v1)});
  adopt(c1, accept(c1));
  TaskSpec ls;
  ls.kind = "lidar_camera";
  ls.sensors = {ids_["cam0"], ids_["lidar0"]};
  ls.dataset_ids = {engine_->store().datasets().back().id};
  ls.settings["target"] = {{"type", "checkerboard_set"}, {"square_size_m", 0.1}};
  const auto lt = engine_->create_task(ls).value();
  const auto l1 = seal("lidar_camera", ls.sensors, RunStatus::Succeeded, {bound_to(r1, v1)}, lt.id);
  const auto lv = accept(l1);
  auto plan = plan_workflow(*engine_);
  EXPECT_EQ(find(plan, ci)->label, "Adopted");
  EXPECT_EQ(find(plan, lc)->state, StepState::ReadyToAdopt);

  // (1, 2) Recalibrating the intrinsics: the adopted camera-IMU and the validated LiDAR-camera are outdated.
  const auto r2 = run(task.id);
  ASSERT_TRUE(engine_->adopt(engine_->validate(r2.id, ValidationMode::Acceptance).value().id, "t").ok());
  plan = plan_workflow(*engine_);
  EXPECT_EQ(find(plan, ci)->phase, StepPhase::Outdated);
  EXPECT_EQ(find(plan, ci)->label, "Outdated — upstream result changed");
  EXPECT_EQ(find(plan, ci)->action, StepAction::Rerun);
  EXPECT_EQ(find(plan, lc)->state, StepState::RunOutdated);
  EXPECT_EQ(find(plan, lc)->label, "Outdated — upstream result changed");
  const auto preview = engine_->preview_adopt(lv.id).value();
  EXPECT_FALSE(preview.allowed);  // and the adopt dialog is blocked
  EXPECT_FALSE(engine_->adopt(lv.id, "t").ok());

  // (4) Re-adopting the original intrinsics run clears it.
  ASSERT_TRUE(engine_->adopt(engine_->validate(r1.id, ValidationMode::Acceptance).value().id, "t").ok());
  plan = plan_workflow(*engine_);
  EXPECT_EQ(find(plan, ci)->label, "Adopted");
  EXPECT_EQ(find(plan, lc)->state, StepState::ReadyToAdopt);

  // (3) The upstream itself becomes invalid (stricter acceptance, re-evaluation fails): blocked downstream.
  ASSERT_TRUE(engine_->apply_acceptance(task.id, {{"rms_px", 1e-6}}, {}).ok());
  plan = plan_workflow(*engine_);
  EXPECT_EQ(find(plan, key("camera_intrinsics", {"cam0"}))->label, "Outdated — acceptance settings changed");
  EXPECT_EQ(find(plan, ci)->label, "Outdated — an earlier step is not valid");
  EXPECT_EQ(find(plan, ci)->action, StepAction::DoUpstream);
  for (const auto& s : engine_->active_slots()) {  // every surface takes this label
    if (s.slot_key == ci) EXPECT_EQ(describe_slot(*engine_, s).label, find(plan, ci)->label);
  }
}

TEST_F(WorkflowStatesTest, ExternalIntrinsicsInputIsNotWaiting) {
  const fs::path yaml = root_ / "camchain.yaml";
  write_text(yaml, "cam0:\n  camera_model: pinhole\n  distortion_coeffs: [0.0, 0.0, 0.0, 0.0]\n  distortion_model: radtan\n"
                   "  intrinsics: [500, 500, 320, 240]\n  resolution: [640, 480]\n");
  ParameterImport pi;
  pi.kind = "camera_intrinsics";
  pi.sensors = {ids_["cam0"]};
  pi.file = yaml;
  pi.format = "kalibr_camchain";
  pi.source_type = "datasheet";
  const auto par = engine_->import_parameters(pi);
  ASSERT_TRUE(par.ok()) << par.error().to_string();
  TaskSpec spec;
  spec.kind = "camera_imu";
  spec.sensors = ci_sensors();
  spec.dataset_ids = {engine_->store().datasets().back().id};
  spec.settings["target"] = {{"type", "checkerboard"}, {"rows", 6}, {"cols", 9}, {"square_size_m", 0.03}};
  spec.input_sources["intrinsics"] = par.value().id;
  ASSERT_TRUE(engine_->create_task(spec).ok());
  const auto plan = plan_workflow(*engine_);
  const auto* ci = find(plan, key("camera_imu", {"cam0", "imu0"}));
  EXPECT_TRUE(ci->upstream_missing.empty());
  EXPECT_EQ(ci->state, StepState::NotRun);  // not waiting for the (missing) Active intrinsics
}

// A made-up second method of a kind (no calibration: it returns at once), to test what the program does with two.
class SecondMethod final : public algorithms::Algorithm {
 public:
  explicit SecondMethod(const std::string& id, const std::string& kind = "camera_imu", bool is_default = false) {
    info_.id = id;
    info_.version = "1.0.0";
    info_.kind = kind;
    info_.title = "Second method";
    info_.default_for_kind = is_default;
    info_.sensors = {{model::SensorRole::Camera, "camera"}, {model::SensorRole::Imu, "imu"}};
    info_.inputs = {{"intrinsics", "camera_intrinsics", 0, true, "camera intrinsics"}};
    info_.validator_id = "test.second_checks";
    info_.checks = {{"second_only", "Known to the second method only", model::CheckClass::Required, 1.0, "<=", ""}};
    info_.caution = "A made-up method: its accuracy is not accepted.";
  }
  const algorithms::AlgorithmInfo& info() const override { return info_; }
  Status check_settings(const model::Json&) const override { return ok_status(); }
  algorithms::RunOutput run(const algorithms::RunContext&) override {
    algorithms::RunOutput out;
    out.status = RunStatus::Succeeded;
    out.result = {{"made_up", true}};
    return out;
  }

 private:
  algorithms::AlgorithmInfo info_;
};

class SecondValidator final : public algorithms::Validator {
 public:
  std::string id() const override { return "test.second_checks"; }
  std::string version() const override { return "1.0.0"; }
  bool compatible_with(const std::string&, const std::string&, std::string*) const override { return true; }
  algorithms::ValidationOutput validate(const algorithms::ValidationContext&) override {
    algorithms::ValidationOutput out;
    model::CheckResult c;
    c.id = "second_only";
    c.check_class = model::CheckClass::Required;
    c.status = model::CheckStatus::Passed;
    out.checks.push_back(c);
    return out;
  }
};

constexpr const char* kTodays = "camera_imu.accel_lever_arm";
constexpr const char* kSecond = "test.second_camera_imu";

class TwoMethodsTest : public WorkflowStatesTest {
 protected:
  void SetUp() override {
    static const bool registered = [] {
      algorithms::Registry::builtin().add(std::make_shared<SecondMethod>(kSecond));
      algorithms::Registry::builtin().add(std::make_shared<SecondValidator>());
      return true;
    }();
    (void)registered;
    WorkflowStatesTest::SetUp();
    write_text(root_ / "camchain.yaml",
               "cam0:\n  camera_model: pinhole\n  distortion_coeffs: [0.0, 0.0, 0.0, 0.0]\n  distortion_model: radtan\n"
               "  intrinsics: [500, 500, 320, 240]\n  resolution: [640, 480]\n");
    ParameterImport pi;
    pi.kind = "camera_intrinsics";
    pi.sensors = {ids_["cam0"]};
    pi.file = root_ / "camchain.yaml";
    pi.format = "kalibr_camchain";
    pi.source_type = "datasheet";
    const auto par = engine_->import_parameters(pi);
    ASSERT_TRUE(par.ok()) << par.error().to_string();
    intrinsics_ = par.value().id;
  }
  Result<model::Task> camera_imu_task(const std::string& algorithm_id = "") {
    TaskSpec spec;
    spec.kind = "camera_imu";
    spec.algorithm_id = algorithm_id;
    spec.sensors = ci_sensors();
    spec.dataset_ids = {engine_->store().datasets().back().id};
    spec.settings["target"] = {{"type", "checkerboard"}, {"rows", 6}, {"cols", 9}, {"square_size_m", 0.03}};
    spec.input_sources["intrinsics"] = intrinsics_;
    return engine_->create_task(spec);
  }
  std::string slot() { return key("camera_imu", {"cam0", "imu0"}); }

  std::string intrinsics_;
};

TEST(Registry, TheDefaultOfAKindIsMarkedAndNeverGuessed) {
  algorithms::Registry r;
  EXPECT_EQ(r.default_for("k"), nullptr);
  r.add(std::make_shared<SecondMethod>("k.first", "k"));
  ASSERT_NE(r.default_for("k"), nullptr);  // the only one needs no mark
  EXPECT_EQ(r.default_for("k")->info().id, "k.first");
  r.add(std::make_shared<SecondMethod>("k.second", "k"));
  EXPECT_EQ(r.default_for("k"), nullptr);  // two, none marked: not the first registered
  r.add(std::make_shared<SecondMethod>("k.third", "k", true));
  ASSERT_NE(r.default_for("k"), nullptr);
  EXPECT_EQ(r.default_for("k")->info().id, "k.third");
  r.add(std::make_shared<SecondMethod>("k.fourth", "k", true));
  EXPECT_EQ(r.default_for("k"), nullptr);  // two marked
}

TEST(Registry, EveryKindOfTheProgramHasADefault) {
  const auto& r = algorithms::Registry::builtin();
  for (const auto& a : r.algorithms()) {
    EXPECT_NE(r.default_for(a->info().kind), nullptr) << "kind " << a->info().kind << " has several methods and not exactly one default";
  }
  ASSERT_NE(r.default_for("camera_imu"), nullptr);
  EXPECT_EQ(r.default_for("camera_imu")->info().id, kTodays);
}

TEST_F(TwoMethodsTest, ATaskThatNamesOnlyTheKindGetsTheDefault) {
  // The collecting page, the capture window and `mscal task create --kind` name only the kind.
  const auto by_kind = camera_imu_task();
  ASSERT_TRUE(by_kind.ok()) << by_kind.error().to_string();
  EXPECT_EQ(by_kind.value().algorithm_id, kTodays);
  const auto by_id = camera_imu_task(kSecond);
  ASSERT_TRUE(by_id.ok()) << by_id.error().to_string();
  EXPECT_EQ(by_id.value().algorithm_id, kSecond);
  // Stored tasks keep the method they were made with.
  engine_.reset();
  engine_ = Engine::open_workspace(root_).value();
  EXPECT_EQ(engine_->store().task(by_kind.value().id).value().algorithm_id, kTodays);
  EXPECT_EQ(engine_->store().task(by_id.value().id).value().algorithm_id, kSecond);
}

TEST_F(TwoMethodsTest, TheWorkflowSuggestsTheDefault) {
  const auto plan = plan_workflow(*engine_);
  int steps = 0;
  for (const auto& s : plan.steps) steps += s.slot_key == slot() ? 1 : 0;
  EXPECT_EQ(steps, 1);  // one step for the calibration, not one for each method
  ASSERT_NE(find(plan, slot()), nullptr);
  EXPECT_EQ(find(plan, slot())->algorithm_id, kTodays);
  EXPECT_EQ(suggest_task(*engine_, *find(plan, slot())).algorithm_id, kTodays);
}

TEST_F(TwoMethodsTest, AStepIsACandidateWhenTheMethodOfItsRunIs) {
  const std::string caution = SecondMethod(kSecond).info().caution;
  auto step = [&] { return *find(plan_workflow(*engine_), slot()); };
  ASSERT_TRUE(camera_imu_task().ok());
  EXPECT_EQ(step().caution, "");  // today's method has none

  const auto second = camera_imu_task(kSecond).value();
  const auto r = run(second.id);
  ASSERT_EQ(r.status, RunStatus::Succeeded) << r.message;
  const auto v = engine_->validate(r.id, ValidationMode::Acceptance).value();
  ASSERT_EQ(v.outcome, Outcome::Passed);
  auto s = step();
  EXPECT_EQ(s.state, StepState::ReadyToAdopt);
  EXPECT_EQ(s.caution, caution);
  EXPECT_NE(s.label.find("candidate"), std::string::npos) << s.label;
  EXPECT_EQ(s.label, describe_run(*engine_, r).label);  // one wording everywhere

  ASSERT_TRUE(engine_->adopt(v.id, "t").ok());
  s = step();
  EXPECT_EQ(s.state, StepState::Active);
  EXPECT_EQ(s.caution, caution);
  EXPECT_NE(s.label.find("candidate"), std::string::npos) << s.label;
}

TEST_F(TwoMethodsTest, LimitsOfOneMethodDoNotJudgeTheResultOfAnother) {
  const auto todays = camera_imu_task().value();
  const auto second = camera_imu_task(kSecond).value();
  const auto r = run(second.id);
  ASSERT_EQ(r.status, RunStatus::Succeeded) << r.message;
  ASSERT_TRUE(engine_->adopt(engine_->validate(r.id, ValidationMode::Acceptance).value().id, "t").ok());
  auto judged = [&] { return engine_->store().validations().size(); };
  const auto before = judged();
  ASSERT_TRUE(engine_->apply_acceptance(todays.id, model::Json::object(), {}).ok());
  EXPECT_EQ(judged(), before);  // the adopted result is the other method's
  ASSERT_TRUE(engine_->apply_acceptance(second.id, {{"second_only", 2.0}}, {}).ok());
  EXPECT_EQ(judged(), before + 1);  // its own method's task judges it again, as before
}

// KI-27: two tasks for the same sensors and the same method, limits applied in both, equal revision numbers.
// The run of the first is adopted. What the second task's limits say must not reach it.
class TwoTasksTest : public TwoMethodsTest {
 protected:
  void SetUp() override {
    TwoMethodsTest::SetUp();
    one_ = intrinsics_task();
    two_ = intrinsics_task();
    run_ = run(one_.id);
    ASSERT_EQ(run_.status, RunStatus::Succeeded) << run_.message;
    const auto v = engine_->validate(run_.id, ValidationMode::Acceptance).value();
    ASSERT_EQ(v.outcome, Outcome::Passed);
    ASSERT_TRUE(engine_->adopt(v.id, "t").ok());
  }
  void apply(const model::Task& task, double rms_px) {
    const auto t = engine_->apply_acceptance(task.id, {{"rms_px", rms_px}}, {});
    ASSERT_TRUE(t.ok()) << t.error().to_string();
    ASSERT_EQ(t.value().acceptance.revision, 2);  // equal in both tasks: without that the case is another one
  }
  // The record an old program left: this run, judged by the second task's limits.
  std::string old_judgement_of_the_second_task(Outcome expected) {
    const auto other = run(two_.id);
    EXPECT_EQ(other.status, RunStatus::Succeeded) << other.message;
    auto v = engine_->validate(other.id, ValidationMode::Acceptance).value();
    EXPECT_EQ(v.outcome, expected);
    EXPECT_EQ(v.task_id, two_.id);
    EXPECT_EQ(v.acceptance_revision, 2);
    v.id.clear();
    v.created_at.clear();
    v.run_id = run_.id;
    return engine_->store().add_validation(v).value().id;
  }
  std::string own_judgement() {
    std::string id;
    for (const auto& v : engine_->store().validations()) {
      if (v.run_id == run_.id && v.task_id == one_.id) id = v.id;
    }
    return id;
  }
  // A result of a third task takes the place of the run.
  void replace() {
    const auto r = run(intrinsics_task().id);
    const auto v = engine_->validate(r.id, ValidationMode::Acceptance).value();
    ASSERT_TRUE(engine_->adopt(v.id, "t").ok());
  }
  std::string old_judgement_after(double rms_px, Outcome expected) {
    apply(two_, rms_px);
    return old_judgement_of_the_second_task(expected);
  }
  int judgements_of_the_run() {
    int n = 0;
    for (const auto& v : engine_->store().validations()) n += v.run_id == run_.id ? 1 : 0;
    return n;
  }
  // Every record on disk, byte for byte.
  std::map<std::string, std::string> records() {
    std::map<std::string, std::string> out;
    for (const char* dir : {"validations", "runs", "tasks", "active"}) {
      for (const auto& f : fs::recursive_directory_iterator(root_ / dir)) {
        if (!f.is_regular_file()) continue;
        std::ifstream in(f.path(), std::ios::binary);
        out[f.path().string()] = std::string(std::istreambuf_iterator<char>(in), {});
      }
    }
    return out;
  }
  // The standing of the adopted result, in every place that gives it or uses it.
  void expect_valid(bool valid, const std::string& when) {
    SCOPED_TRACE(when);
    const auto slots = engine_->active_slots();
    ASSERT_EQ(slots.size(), 1u);
    EXPECT_EQ(slots[0].reasons.empty(), valid) << (slots[0].reasons.empty() ? "" : slots[0].reasons.front());
    const std::string label = valid ? "Adopted" : "Outdated — acceptance settings changed";
    EXPECT_EQ(find(plan_workflow(*engine_), slots[0].slot_key)->label, label);
    EXPECT_EQ(describe_run(*engine_, run_).label, label);
    EXPECT_EQ(result_evidence(*engine_, run_.id).value().validation_id, own_judgement());  // the checks shown beside it
    ExportOptions o;
    for (const bool by_run : {false, true}) {
      o.out_dir = root_ / "exports" / new_id("t");
      const auto x = by_run ? engine_->export_run(run_.id, slots[0].validation.id, o) : engine_->export_slot(slots[0].slot_key, o);
      ASSERT_TRUE(x.ok()) << x.error().to_string();
      EXPECT_EQ(x.value().formal, valid);
      std::ifstream in(o.out_dir / "calibration.json");
      const auto doc = model::Json::parse(in);
      EXPECT_EQ(doc["status"], valid ? "formal" : "diagnostic");
      EXPECT_EQ(doc["state"], label);
    }
    // A run that needs these intrinsics takes them only when they are valid.
    const auto needs = camera_imu_task(kSecond).value();
    ASSERT_TRUE(engine_->set_task_input_source(needs.id, "intrinsics", "").ok());
    const auto started = engine_->start_run(needs.id);
    EXPECT_EQ(started.ok(), valid);
    if (started.ok()) {
      const auto r = started.value()->wait().value();
      ASSERT_EQ(r.inputs.size(), 1u);
      EXPECT_EQ(r.inputs[0].run_id, run_.id);
    } else {
      EXPECT_EQ(started.error().code, "run.missing_input");
    }
  }

  static constexpr double kLoose = 1.0, kStrict = 1e-9;
  model::Task one_, two_;
  model::Run run_;
};

TEST_F(TwoTasksTest, StrictLimitsOfAnotherTaskDoNotTakeAGoodResultAway) {
  apply(one_, kLoose);
  expect_valid(true, "own limits");
  const int before = judgements_of_the_run();
  apply(two_, kStrict);
  EXPECT_EQ(judgements_of_the_run(), before);
  expect_valid(true, "after the other task's strict limits");
}

TEST_F(TwoTasksTest, LooseLimitsOfAnotherTaskDoNotMakeAFailedResultValid) {
  apply(one_, kStrict);
  expect_valid(false, "own limits");
  const int before = judgements_of_the_run();
  apply(two_, kLoose);
  EXPECT_EQ(judgements_of_the_run(), before);
  expect_valid(false, "after the other task's loose limits");
}

TEST_F(TwoTasksTest, AnOldWorkspaceWithSuchAJudgementReadsRight) {
  for (const bool good : {true, false}) {
    if (!good) {
      TearDown();
      SetUp();
      if (HasFatalFailure()) return;
    }
    apply(one_, good ? kLoose : kStrict);
    apply(two_, good ? kStrict : kLoose);
    old_judgement_of_the_second_task(good ? Outcome::Failed : Outcome::Passed);
    engine_.reset();
    const auto before = records();
    engine_ = Engine::open_workspace(root_).value();
    engine_->active_slots();
    plan_workflow(*engine_);
    EXPECT_EQ(records(), before);  // reading it changes nothing
    expect_valid(good, good ? "good result, judged as failed by the other" : "failed result, judged as passed by the other");
  }
}

TEST_F(TwoTasksTest, AReplacedResultIsNotAdoptedAgainThroughTheOtherTasksJudgement) {
  apply(one_, kStrict);
  const auto others = old_judgement_after(kLoose, Outcome::Passed);
  replace();
  const auto p = engine_->preview_adopt(others).value();
  EXPECT_FALSE(p.allowed);
  ASSERT_EQ(p.blockers.size(), 1u);  // nothing else stands in the way
  EXPECT_NE(p.blockers[0].find("another task"), std::string::npos) << p.blockers[0];
  EXPECT_FALSE(engine_->adopt(others, "t").ok());
  EXPECT_FALSE(engine_->preview_adopt(own_judgement()).value().allowed);  // failed
  EXPECT_EQ(describe_run(*engine_, run_).label, "Validation failed");
}

TEST_F(TwoTasksTest, AReplacedResultIsAdoptedAgainThroughItsOwnJudgement) {
  apply(one_, kLoose);
  old_judgement_after(kStrict, Outcome::Failed);
  replace();
  EXPECT_EQ(describe_run(*engine_, run_).label, "Validated — ready to adopt");
  const auto a = engine_->adopt(own_judgement(), "t");
  ASSERT_TRUE(a.ok()) << a.error().to_string();
  expect_valid(true, "adopted again");
}

TEST_F(TwoTasksTest, AResultAnOldProgramAdoptedThroughTheOtherTasksJudgementIsNotValid) {
  apply(one_, kStrict);
  const auto others = old_judgement_after(kLoose, Outcome::Passed);
  replace();
  model::AdoptionEvent e;
  e.type = "adopt";
  e.slot_key = key("camera_intrinsics", {"cam0"});
  e.run_id = run_.id;
  e.validation_id = others;
  ASSERT_TRUE(engine_->store().append_event(e).ok());
  expect_valid(false, "adopted by an old program");
}

TEST(Workflow, EmptyWorkspaceAsksForSensors) {
  const auto root = fs::temp_directory_path() / ("mscal_workflow_empty_" + new_id("t"));
  auto e = Engine::create_workspace(root, "empty", model::WorkspaceKind::Project).value();
  const auto plan = plan_workflow(*e);
  EXPECT_TRUE(plan.steps.empty());
  EXPECT_EQ(plan.next, -1);
  ASSERT_FALSE(plan.notes.empty());
  EXPECT_NE(plan.notes[0].find("sensors"), std::string::npos);
  e.reset();
  fs::remove_all(root);
}

}  // namespace
}  // namespace mscal::engine
