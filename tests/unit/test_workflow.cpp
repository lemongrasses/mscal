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
    const auto poses = testing::random_poses(30, 8 * 0.03, 5 * 0.03, 21);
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
  EXPECT_EQ(i0->datasets.size(), 2u);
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
