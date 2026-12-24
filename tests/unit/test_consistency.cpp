// One calibration result, one state everywhere: the workflow plan, `mscal status`, `mscal workflow --json`
// and the export (calibration.json, report.html) show the same label for adopted, adopted-with-caution
// (LiDAR: accuracy not formally accepted) and outdated results. Runs the real CLI binary (MSCAL_CLI).

#include <gtest/gtest.h>

#include <array>
#include <cstdio>
#include <fstream>
#include <memory>
#include <sstream>

#include <opencv2/imgcodecs.hpp>

#include "mscal/core/ids.hpp"
#include "mscal/engine/engine.hpp"
#include "mscal/engine/workflow.hpp"
#include "synthetic.hpp"
#include "tree_path.hpp"

namespace mscal::engine {
namespace {

using model::Outcome;
using model::RunStatus;
using model::ValidationMode;

std::string cli(const fs::path& ws, const std::string& args, int* rc = nullptr) {
  const std::string cmd = std::string("MSCAL_WORKSPACE='") + ws.string() + "' '" + mscal::testing::tree_path(MSCAL_CLI) + "' " + args + " 2>&1";
  std::unique_ptr<FILE, int (*)(FILE*)> p(popen(cmd.c_str(), "r"), pclose);
  std::string out;
  std::array<char, 4096> buf{};
  while (p && fgets(buf.data(), static_cast<int>(buf.size()), p.get())) out += buf.data();
  const int status = p ? pclose(p.release()) : -1;
  if (rc) *rc = WEXITSTATUS(status);
  return out;
}

std::string read_text(const fs::path& p) {
  std::ifstream in(p);
  std::stringstream s;
  s << in.rdbuf();
  return s.str();
}

TEST(Consistency, SameStateInPlanCliWorkflowAndExport) {
  const fs::path base = fs::temp_directory_path() / ("mscal_consistency_" + new_id("t"));
  const fs::path ws = base / "ws";
  const fs::path images = base / "board";
  fs::create_directories(images);
  const cv::Matx33d K(500, 0, 320, 0, 500, 240, 0, 0, 1);
  auto poses = testing::random_poses(24, 8 * 0.03, 5 * 0.03, 9);
  testing::push_to_edges(poses, 8 * 0.03, 5 * 0.03, K, {640, 480});  // corners reach the image edges (radial_coverage)
  for (std::size_t i = 0; i < poses.size(); ++i) {
    char f[32];
    std::snprintf(f, sizeof(f), "%04zu.png", i);
    cv::imwrite((images / f).string(), testing::render_checkerboard(K, poses[i], 6, 9, 0.03, {640, 480}));
  }
  std::map<std::string, std::string> labels;  // slot -> label from the engine
  std::string lidar_slot, imu_slot, intr_slot;
  {
    auto e = Engine::create_workspace(ws, "consistency", model::WorkspaceKind::Project).value();
    const auto cam = e->add_sensor("cam0", model::SensorRole::Camera).value().id;
    const auto velo = e->add_sensor("velo", model::SensorRole::Lidar).value().id;
    const auto imu = e->add_sensor("imu0", model::SensorRole::Imu).value().id;
    DatasetImport imp;
    imp.path = images;
    imp.reader = "image_folder";
    imp.bindings["images"] = cam;
    const auto d = e->import_dataset(imp).value();
    TaskSpec spec;
    spec.kind = "camera_intrinsics";
    spec.sensors = {cam};
    spec.dataset_ids = {d.id};
    spec.settings["target"] = {{"type", "checkerboard"}, {"rows", 6}, {"cols", 9}, {"square_size_m", 0.03}};
    const auto task = e->create_task(spec).value();
    auto run_adopt = [&] {
      const auto r = e->start_run(task.id).value()->wait().value();
      const auto v = e->validate(r.id, ValidationMode::Acceptance).value();
      std::string not_passed;
      for (const auto& c : v.checks) {
        if (c.status != model::CheckStatus::Passed && c.check_class != model::CheckClass::Advisory) not_passed += c.id + ": " + c.reason + "; ";
      }
      EXPECT_EQ(v.outcome, Outcome::Passed) << not_passed;
      EXPECT_TRUE(e->adopt(v.id, "t").ok());
      return std::make_pair(r, v);
    };
    const auto [r1, v1] = run_adopt();
    // Hand-built downstream results (the toy data cannot run them): sealed, accepted, adopted.
    auto downstream = [&](const std::string& kind, const std::string& algo, const std::vector<std::string>& sensors,
                          const model::Run& up, const model::Validation& upv) {
      model::Run r;
      r.id = new_id("run");
      r.kind = kind;
      r.algorithm_id = algo;
      r.sensors = sensors;
      r.status = RunStatus::Succeeded;
      model::InputBinding in;
      in.name = "intrinsics";
      in.source = "active";
      in.slot_key = model::slot_key(up.kind, up.sensors);
      in.run_id = up.id;
      in.validation_id = upv.id;
      r.inputs = {in};
      EXPECT_TRUE(e->store().begin_run(r).ok());
      r = e->store().seal_run(r).value();
      model::Validation v;
      v.run_id = r.id;
      v.mode = ValidationMode::Acceptance;
      v.outcome = Outcome::Passed;
      v = e->store().add_validation(v).value();
      model::AdoptionEvent ev;
      ev.type = "adopt";
      ev.slot_key = model::slot_key(kind, sensors);
      ev.run_id = r.id;
      ev.validation_id = v.id;
      EXPECT_TRUE(e->store().append_event(ev).ok());
      return ev.slot_key;
    };
    imu_slot = downstream("camera_imu", "camera_imu.accel_lever_arm", {cam, imu}, r1, v1);  // outdated below
    const auto [r2, v2] = run_adopt();
    lidar_slot = downstream("lidar_camera", "lidar_camera.target_planes", {cam, velo}, r2, v2);
    intr_slot = model::slot_key("camera_intrinsics", {cam});
    for (const auto& s : e->active_slots()) labels[s.slot_key] = describe_slot(*e, s).label;
    const auto plan = plan_workflow(*e);
    for (const auto& step : plan.steps) {
      if (labels.count(step.slot_key)) EXPECT_EQ(step.label, labels[step.slot_key]) << step.slot_key;
    }
  }  // release the workspace lock for the CLI
  ASSERT_EQ(labels[intr_slot], "Adopted");
  ASSERT_EQ(labels[lidar_slot], "Adopted as candidate — accuracy not formally accepted");
  ASSERT_EQ(labels[imu_slot], "Outdated — upstream result changed");

  // `mscal status`: the same label per slot, and the LiDAR caution line.
  int rc = 0;
  const std::string status = cli(ws, "status", &rc);
  ASSERT_EQ(rc, 0) << status;
  for (const auto& [slot, label] : labels) {
    const auto at = status.find(slot + "\n");
    ASSERT_NE(at, std::string::npos) << slot << "\n" << status;
    const auto state = status.find("  state ", at);
    EXPECT_EQ(status.substr(state + 8, status.find('\n', state) - state - 8), label) << status;
  }
  const auto lidar_at = status.find(lidar_slot + "\n");
  const auto lidar_end = status.find("\ncamera", lidar_at + 1);
  const std::string lidar_block = status.substr(lidar_at, lidar_end == std::string::npos ? std::string::npos : lidar_end - lidar_at);
  EXPECT_NE(lidar_block.find("caution: Accuracy not formally accepted"), std::string::npos) << lidar_block;

  // `mscal workflow --json`: the same label and phase.
  const auto plan = model::Json::parse(cli(ws, "workflow --json", &rc));
  ASSERT_EQ(rc, 0);
  for (const auto& step : plan["steps"]) {
    const std::string slot = step["slot_key"];
    if (!labels.count(slot)) continue;
    EXPECT_EQ(step["label"], labels[slot]) << slot;
    EXPECT_EQ(step["phase"], slot == imu_slot ? "outdated" : "adopted") << slot;
  }

  // Exports: calibration.json state and caution, report banner.
  for (const auto& [slot, label] : labels) {
    const fs::path out = base / ("export_" + std::to_string(std::hash<std::string>{}(slot)));
    const std::string msg = cli(ws, "export --slot '" + slot + "' --out '" + out.string() + "'", &rc);
    ASSERT_EQ(rc, 0) << msg;
    const auto doc = model::Json::parse(read_text(out / "calibration.json"));
    EXPECT_EQ(doc["state"], label) << slot;
    // A cautioned kind is never a "formal" export (corrected 2026-10-29: was "formal"; owner 2026-11-04: a
    // candidate result, schema v3, was "formal_checks_only").
    EXPECT_EQ(doc["status"], slot == imu_slot ? "diagnostic" : slot == lidar_slot ? "candidate" : "formal") << slot;
    EXPECT_EQ(doc.contains("caution"), slot == lidar_slot) << slot;
    EXPECT_EQ(doc.contains("accuracy_acceptance"), slot == lidar_slot) << slot;
    if (slot == lidar_slot) {
      EXPECT_EQ(doc["accuracy_acceptance"]["status"], "not_accepted");
    }
    const std::string html = read_text(out / "report.html");
    EXPECT_EQ(html.find("accuracy not formally accepted") != std::string::npos, slot == lidar_slot) << slot;
    if (slot == lidar_slot) {
      EXPECT_NE(msg.find("CANDIDATE"), std::string::npos) << msg;
    }
  }
  // No CLI surface shows an unqualified "passed" or "formal" for the LiDAR-camera result.
  const std::string history = cli(ws, "history", &rc);
  ASSERT_EQ(rc, 0) << history;
  const std::string lidar_export =
      cli(ws, "export --slot '" + lidar_slot + "' --out '" + (base / "export_lidar_again").string() + "'", &rc);
  bool in_lidar_run = false;
  std::istringstream lines(history + "\n" + lidar_export);
  std::string line;
  std::size_t qualified = 0;
  while (std::getline(lines, line)) {
    if (line.find("lidar_camera.target_planes") != std::string::npos) in_lidar_run = true;
    else if (line.rfind("run_", 0) == 0) in_lidar_run = false;
    const bool lidar_line = in_lidar_run || line.find("export:") != std::string::npos;
    if (!lidar_line) continue;
    for (const char* word : {"passed", "formal"}) {
      if (line.find(word) == std::string::npos) continue;
      EXPECT_NE(line.find("accuracy not formally accepted"), std::string::npos) << "unqualified '" << word << "': " << line;
      ++qualified;
    }
  }
  EXPECT_GE(qualified, 2u);  // the validation line in the history and the export message
  fs::remove_all(base);
}

}  // namespace
}  // namespace mscal::engine
