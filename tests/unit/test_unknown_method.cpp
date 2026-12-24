// A result of a method that this program does not have (KI-43): it is never plain "Adopted" and never exported as formal, in the
// engine, on the command line and in the exported files, and no record is touched. The workspace is written by another program
// (foreign_method_workspace.cpp) that has the method; here it is not registered. The GUI: test_gui_unknown_method.cpp.

#include <gtest/gtest.h>

#include <array>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <map>
#include <memory>

#include "mscal/core/ids.hpp"
#include "mscal/engine/engine.hpp"
#include "mscal/engine/evidence.hpp"
#include "mscal/engine/sensor_pose.hpp"
#include "mscal/engine/workflow.hpp"
#include "input_scene.hpp"
#include "pose_scene.hpp"
#include "tree_path.hpp"

namespace mscal::engine {
namespace {

const std::string kAdoptedAs = std::string("Adopted as candidate — ") + kMethodNotKnown;

std::string text_of(const fs::path& p) {
  std::ifstream in(p, std::ios::binary);
  return {std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>()};
}

bool has(const std::string& text, const std::string& part) { return text.find(part) != std::string::npos; }

class UnknownMethod : public ::testing::Test {
 protected:
  void SetUp() override {
    base_ = fs::temp_directory_path() / ("mscal_unknown_method_" + new_id("t"));
    fs::create_directories(base_);
  }
  void TearDown() override { fs::remove_all(base_); }
  void write(const std::string& what, const std::string& caution = "") {
    const std::string cmd = "'" + mscal::testing::tree_path(MSCAL_FOREIGN_WORKSPACE) + "' '" + ws().string() + "' " + what + (caution.empty() ? "" : " '" + caution + "'");
    ASSERT_EQ(std::system(cmd.c_str()), 0);
    ASSERT_EQ(algorithms::Registry::builtin().algorithm("foreign.camera_imu"), nullptr);
    before_ = records();
    ASSERT_GE(before_.size(), 4u);
  }
  fs::path ws() const { return base_ / "ws"; }
  // Every stored file but the lock and what is written on demand.
  std::map<std::string, std::string> records() const {
    std::map<std::string, std::string> all;
    for (const auto& f : fs::recursive_directory_iterator(ws())) {
      const std::string name = fs::relative(f.path(), ws()).string();
      if (f.is_regular_file() && f.path().filename() != ".lock" && name.rfind("exports", 0) != 0) all[name] = text_of(f.path());
    }
    return all;
  }
  std::string cli(const std::string& args) {
    const std::string cmd = "MSCAL_WORKSPACE='" + ws().string() + "' '" + mscal::testing::tree_path(MSCAL_CLI) + "' " + args + " 2>&1";
    FILE* p = popen(cmd.c_str(), "r");
    std::string out;
    std::array<char, 4096> buf{};
    while (p && fgets(buf.data(), static_cast<int>(buf.size()), p)) out += buf.data();
    EXPECT_EQ(p ? pclose(p) : -1, 0) << args << "\n" << out;
    return out;
  }
  static const WorkflowStep* step(const WorkflowPlan& plan) {
    for (const auto& s : plan.steps) {
      if (s.kind == "camera_imu") return &s;
    }
    return nullptr;
  }

  fs::path base_;
  std::map<std::string, std::string> before_;
};

// With a caution in the record of its checks, and without one: a later version may accept its method, this one cannot tell.
TEST_F(UnknownMethod, AnAdoptedResultIsACandidateEverywhere) {
  for (const std::string recorded : {"Made up: not accepted.\nA second line.", ""}) {
    SCOPED_TRACE(recorded.empty() ? "nothing recorded" : "caution recorded");
    fs::remove_all(base_);
    fs::create_directories(base_);
    write("adopt", recorded);
    std::string slot;
    {
      auto e = Engine::open_workspace(ws()).value();
      const auto slots = e->active_slots();
      ASSERT_EQ(slots.size(), 1u);
      ASSERT_TRUE(slots[0].reasons.empty()) << slots[0].reasons.front();  // valid: only its accuracy is not accepted
      slot = slots[0].slot_key;
      const auto& run = slots[0].run;
      const auto& val = slots[0].validation;
      ASSERT_EQ(val.data.contains("accuracy_acceptance"), !recorded.empty());
      for (const auto& label : {describe_slot(*e, slots[0]), describe_run(*e, run)}) {
        EXPECT_EQ(label.phase, StepPhase::Adopted);
        EXPECT_EQ(label.label, kAdoptedAs);
        EXPECT_TRUE(has(label.caution, "foreign.camera_imu is not known to this version")) << label.caution;
        EXPECT_EQ(has(label.caution, "Made up: not accepted. A second line."), !recorded.empty()) << label.caution;
        EXPECT_FALSE(has(label.caution, "\n"));
      }
      EXPECT_EQ(outcome_text(*e, val), std::string("passed — candidate result: ") + kMethodNotKnown);
      const auto plan = plan_workflow(*e);
      ASSERT_NE(step(plan), nullptr);
      EXPECT_EQ(step(plan)->label, kAdoptedAs);
      EXPECT_FALSE(step(plan)->caution.empty());
      const auto ev = result_evidence(*e, run.id);
      ASSERT_TRUE(ev.ok()) << ev.error().to_string();
      EXPECT_EQ(ev.value().state, kAdoptedAs);
      EXPECT_FALSE(ev.value().caution.empty());
      const auto pose = sensor_pose(*e, run, &val);
      ASSERT_TRUE(pose);
      EXPECT_EQ(pose->standing, PoseStanding::Candidate);
      EXPECT_EQ(pose->standing_text, std::string("Candidate result: ") + kMethodNotKnown);
    }
    const std::string status = cli("status"), workflow = cli("workflow"), history = cli("history");
    EXPECT_TRUE(has(status, "  state " + kAdoptedAs + "\n")) << status;
    EXPECT_TRUE(has(status, "  caution: The method foreign.camera_imu is not known")) << status;
    EXPECT_TRUE(has(workflow, kAdoptedAs + ": ")) << workflow;
    EXPECT_TRUE(has(history, std::string("passed — candidate result: ") + kMethodNotKnown)) << history;

    const fs::path out = base_ / "export";
    fs::remove_all(out);
    const std::string said = cli("export --slot '" + slot + "' --out '" + out.string() + "'");
    EXPECT_EQ(said.rfind("CANDIDATE", 0), 0u) << said;
    const auto doc = model::Json::parse(text_of(out / "calibration.json"));
    EXPECT_EQ(doc["schema"], "mscal.calibration_export.v3");
    EXPECT_EQ(doc["status"], "candidate");
    EXPECT_EQ(doc["state"], kAdoptedAs);
    EXPECT_EQ(doc["accuracy_acceptance"]["status"], "not_accepted");
    EXPECT_EQ(doc["accuracy_acceptance"]["result_class"], "candidate");
    EXPECT_TRUE(has(doc["caution"], "is not known to this version"));
    const std::string report = text_of(out / "report.html");
    EXPECT_FALSE(has(report, "Formal result")) << report;
    EXPECT_TRUE(has(report, std::string("Candidate result — ") + kMethodNotKnown));
    int yaml = 0;
    for (const auto& f : fs::directory_iterator(out)) {
      if (f.path().extension() != ".yaml") continue;
      ++yaml;
      const std::string text = text_of(f.path());
      const auto at = text.find("# CANDIDATE RESULT");
      ASSERT_NE(at, std::string::npos) << f.path() << "\n" << text;
      EXPECT_EQ(text.find('\n', at), text.size() - 1) << text;  // one comment line, whatever the record holds
    }
    EXPECT_GE(yaml, 1);
    EXPECT_EQ(records(), before_);  // nothing stored was edited
  }
}

TEST_F(UnknownMethod, AResultThatIsNotAdoptedYetIsNotReadyLikeAnAcceptedOne) {
  write("leave");
  auto e = Engine::open_workspace(ws()).value();
  const auto run = e->store().runs().at(0);
  const auto val = e->store().validations().at(0);
  const std::string ready = std::string("Checks passed — can be adopted as a candidate (") + kMethodNotKnown + ")";
  EXPECT_EQ(describe_run(*e, run).label, ready);
  const auto plan = plan_workflow(*e);
  ASSERT_NE(step(plan), nullptr);
  EXPECT_EQ(step(plan)->label, ready);
  EXPECT_FALSE(step(plan)->caution.empty());
  const auto p = e->preview_adopt(val.id);
  ASSERT_TRUE(p.ok()) << p.error().to_string();
  EXPECT_TRUE(has(p.value().caution, "is not known to this version")) << p.value().caution;
}

// Each text file of a candidate says so itself, also when this version knows the method (KI-46); one of an accepted method does not.
TEST_F(UnknownMethod, TheTextFilesOfAKnownCandidateSaySoToo) {
  auto e = Engine::create_workspace(ws(), "known", model::WorkspaceKind::Project).value();
  const std::string cam = e->add_sensor("cam0", model::SensorRole::Camera).value().id, imu = e->add_sensor("imu0", model::SensorRole::Imu).value().id;
  int candidates = 0;
  for (const auto& method : algorithms::Registry::builtin().algorithms_for("camera_imu")) {
    SCOPED_TRACE(method->info().id);
    const bool candidate = !method->info().caution.empty();
    candidates += candidate ? 1 : 0;
    model::Run r = testing::pose_run("camera_imu");
    r.id = new_id("run"), r.algorithm_id = method->info().id, r.sensors = {cam, imu};
    ASSERT_TRUE(e->store().begin_run(r).ok());
    r = e->store().seal_run(r).value();
    model::Validation v = testing::pose_validation(model::Outcome::Passed);
    v.run_id = r.id;
    v = e->store().add_validation(v).value();
    model::AdoptionEvent ev;
    ev.type = "adopt", ev.slot_key = model::slot_key(r.kind, r.sensors), ev.run_id = r.id, ev.validation_id = v.id;
    ASSERT_TRUE(e->store().append_event(ev).ok());
    ExportOptions opts;
    opts.out_dir = base_ / method->info().id;
    const auto out = e->export_slot(ev.slot_key, opts);
    ASSERT_TRUE(out.ok()) << out.error().to_string();
    for (const char* name : {"camera_imu.yaml", "camchain-imucam.yaml"}) {
      const std::string text = text_of(opts.out_dir / name);
      ASSERT_FALSE(text.empty()) << name;
      const std::string line = "# CANDIDATE RESULT - ACCURACY NOT FORMALLY ACCEPTED (checks only): " + method->info().caution + "\n";
      EXPECT_EQ(has(text, line), candidate) << name << "\n" << text;
      EXPECT_EQ(has(text, "CANDIDATE"), candidate) << name << "\n" << text;
    }
  }
  EXPECT_GE(candidates, 1);
}

// A result is at most as accepted as the calibrations it was computed with: a camera + IMU result of the first method, which has no
// caution of its own, on camera calibrations of each kind. What an accepted one gives is as it was; see input_scene.hpp.
TEST_F(UnknownMethod, AResultIsAtMostAsAcceptedAsItsInputs) {
  using testing::CameraFrom;
  struct Case {
    CameraFrom from;
    bool candidate;
    std::string sentence, note;
  };
  const std::string set = "the imported parameter set \"from elsewhere\"";
  for (const auto& c : std::vector<Case>{
           {CameraFrom::Ours, false, "", ""},
           {CameraFrom::Kalibr, false, "", "Uses a camera calibration from outside this workspace (" + set + "); this workspace holds no check of its accuracy."},
           {CameraFrom::UnknownMethod, true, "Uses a camera calibration whose accuracy is not accepted: run @, method foreign.camera.", ""},
           {CameraFrom::CandidateExport, true, "Uses a camera calibration whose accuracy is not accepted: " + set + ".", ""},
           {CameraFrom::UnreadableSet, true, "Uses a camera calibration whose record cannot be read, so its accuracy is not accepted: parameter set @.", ""},
           {CameraFrom::UnreadableValidation, true,
            "Uses a camera calibration whose record cannot be read, so its accuracy is not accepted: run @, method camera_intrinsics.opencv.", ""}}) {
    SCOPED_TRACE(static_cast<int>(c.from));
    fs::remove_all(base_);
    fs::create_directories(base_);
    const auto scene = testing::input_scene(base_, c.from);
    before_ = records();
    std::string caution = c.sentence;
    if (const auto at = caution.find('@'); at != std::string::npos) caution.replace(at, 1, scene.camera);
    const std::string adopted = c.candidate ? "Adopted as candidate — accuracy not formally accepted" : "Adopted";
    {
      auto e = Engine::open_workspace(ws()).value();
      const auto run = e->store().run(scene.run_id).value();
      const auto val = e->store().validation(scene.validation_id).value();
      const auto s = result_standing(*e, run, &val);
      EXPECT_TRUE(s.method_known);
      EXPECT_EQ(s.inputs_accepted, !c.candidate);
      EXPECT_EQ(s.caution, caution);
      EXPECT_EQ(s.input_note, c.note);
      int seen = 0;
      for (const auto& slot : e->active_slots()) {
        if (slot.slot_key != scene.slot) continue;
        ++seen;
        ASSERT_TRUE(slot.reasons.empty()) << slot.reasons.front();
        EXPECT_EQ(describe_slot(*e, slot).label, adopted);
        EXPECT_EQ(describe_slot(*e, slot).caution, caution);
      }
      EXPECT_EQ(seen, 1);
      EXPECT_EQ(describe_run(*e, run).label, adopted);
      EXPECT_EQ(outcome_text(*e, val), c.candidate ? std::string("passed — ") + kCheckedNotAccepted : "passed");
      const auto plan = plan_workflow(*e);
      ASSERT_NE(step(plan), nullptr);
      EXPECT_EQ(step(plan)->label, adopted);
      EXPECT_EQ(step(plan)->caution, caution);
      const auto ev = result_evidence(*e, run.id);
      ASSERT_TRUE(ev.ok()) << ev.error().to_string();
      EXPECT_EQ(ev.value().state, adopted);
      EXPECT_EQ(ev.value().caution, caution);
      const auto pose = sensor_pose(*e, run, &val);
      ASSERT_TRUE(pose);
      EXPECT_EQ(pose->standing, c.candidate ? PoseStanding::Candidate : PoseStanding::Passed);
    }
    const std::string status = cli("status"), history = cli("history"), workflow = cli("workflow");
    EXPECT_TRUE(has(status, "  state " + adopted + "\n")) << status;
    EXPECT_EQ(has(status, "  caution: Uses a camera calibration"), c.candidate) << status;
    EXPECT_EQ(has(workflow, "caution: Uses a camera calibration"), c.candidate) << workflow;
    EXPECT_EQ(has(history, kCheckedNotAccepted), c.candidate) << history;

    const fs::path out = base_ / "export";
    const std::string said = cli("export --slot '" + scene.slot + "' --out '" + out.string() + "'");
    EXPECT_EQ(said.rfind("CANDIDATE", 0) == 0, c.candidate) << said;
    const auto doc = model::Json::parse(text_of(out / "calibration.json"));
    EXPECT_EQ(doc["status"], c.candidate ? "candidate" : "formal");
    EXPECT_EQ(doc["state"], adopted);
    EXPECT_EQ(doc.contains("caution"), c.candidate);
    ASSERT_EQ(doc.contains("accuracy_acceptance"), c.candidate);
    if (c.candidate) {
      EXPECT_EQ(doc["caution"], caution);
      EXPECT_EQ(doc["accuracy_acceptance"]["status"], "not_accepted");
      EXPECT_EQ(doc["accuracy_acceptance"]["reasons"], model::Json::array({caution}));
    }
    const std::string report = text_of(out / "report.html");
    EXPECT_EQ(has(report, "Formal result"), !c.candidate);
    EXPECT_EQ(has(report, "at most as accepted as the calibrations"), c.candidate);
    EXPECT_EQ(has(report, "from outside this workspace"), !c.note.empty());
    for (const char* name : {"camera_imu.yaml", "camchain-imucam.yaml"}) {
      const std::string text = text_of(out / name);
      ASSERT_FALSE(text.empty()) << name;
      EXPECT_EQ(has(text, "\n# CANDIDATE RESULT"), c.candidate) << text;
      EXPECT_EQ(has(text, "from outside this workspace"), !c.note.empty()) << text;
      if (!c.note.empty()) EXPECT_TRUE(has(text, "\n# " + c.note + "\n")) << text;
    }
    EXPECT_EQ(records(), before_);  // looked up when shown; nothing stored was edited
  }
}

// What is asked before a result is taken into use: the preview behind the adopt dialog and the simple page's button.
TEST_F(UnknownMethod, ThePreviewOfAnAdoptionNamesAnInputThatIsNotAccepted) {
  using testing::CameraFrom;
  for (const auto from : {CameraFrom::Ours, CameraFrom::Kalibr, CameraFrom::UnknownMethod, CameraFrom::CandidateExport, CameraFrom::UnreadableSet,
                          CameraFrom::UnreadableValidation}) {
    SCOPED_TRACE(static_cast<int>(from));
    fs::remove_all(base_);
    fs::create_directories(base_);
    const auto scene = testing::input_scene(base_, from, false);
    auto e = Engine::open_workspace(ws()).value();
    const auto p = e->preview_adopt(scene.validation_id);
    ASSERT_TRUE(p.ok()) << p.error().to_string();
    EXPECT_TRUE(p.value().allowed) << (p.value().blockers.empty() ? "" : p.value().blockers.front());  // it can be adopted, as a candidate
    if (from == CameraFrom::Ours || from == CameraFrom::Kalibr) {
      EXPECT_EQ(p.value().caution, "");
      continue;
    }
    EXPECT_EQ(p.value().caution.rfind("Uses a camera calibration whose ", 0), 0u) << p.value().caution;
    EXPECT_TRUE(has(p.value().caution, "accuracy is not accepted")) << p.value().caution;
    EXPECT_TRUE(has(p.value().caution, scene.camera)) << p.value().caution;
  }
}

// The same before it is adopted, and for a method that has a caution of its own: both are said.
TEST_F(UnknownMethod, WhatItsInputsAreIsSaidBeforeAdoptingAndBesideTheMethodsOwnCaution) {
  const auto scene = testing::input_scene(base_, testing::CameraFrom::UnknownMethod, false);
  auto e = Engine::open_workspace(ws()).value();
  auto run = e->store().run(scene.run_id).value();
  EXPECT_EQ(describe_run(*e, run).label, "Checks passed — can be adopted as a candidate (accuracy not formally accepted)");
  const auto plan = plan_workflow(*e);
  ASSERT_NE(step(plan), nullptr);
  EXPECT_TRUE(has(step(plan)->caution, "Uses a camera calibration whose accuracy is not accepted")) << step(plan)->caution;
  for (const auto& method : e->registry().algorithms_for("camera_imu")) {
    const std::string own = method->info().caution;
    run.algorithm_id = method->info().id;
    const auto s = result_standing(*e, run, nullptr);
    EXPECT_EQ(s.caution.rfind(own, 0), 0u) << s.caution;
    EXPECT_TRUE(has(s.caution, "Uses a camera calibration whose accuracy is not accepted")) << s.caution;
    EXPECT_EQ(s.accuracy_acceptance["reasons"].size(), own.empty() ? 1u : 2u);
  }
}

TEST(ResultStanding, AMethodThatIsKnownSpeaksForItselfAndNoMethodSaysNothing) {
  const auto& registry = algorithms::Registry::builtin();
  model::Validation v;
  v.data["accuracy_acceptance"] = {{"status", "not_accepted"}, {"reasons", {"from the record"}}};
  model::Run run;
  EXPECT_TRUE(result_standing(registry, run, &v).caution.empty());  // an unreadable record: its own reasons speak
  for (const auto& a : registry.algorithms()) {
    run.algorithm_id = a->info().id;
    const auto s = result_standing(registry, run, &v);
    EXPECT_TRUE(s.method_known) << run.algorithm_id;
    EXPECT_EQ(s.caution, a->info().caution);
    EXPECT_EQ(s.accuracy_acceptance, accuracy_acceptance(a->info()));
  }
  // Whatever a record holds there, the result of an unknown method is not accepted.
  run.algorithm_id = "foreign.camera_imu";
  for (const model::Json& odd : {model::Json(), model::Json("text"), model::Json{{"status", "accepted"}}, model::Json{{"status", 3}, {"reasons", 4}},
                                 model::Json{{"status", "not_accepted"}, {"reasons", {1, nullptr}}}}) {
    v.data = {{"accuracy_acceptance", odd}};
    const auto s = result_standing(registry, run, &v);
    EXPECT_FALSE(s.method_known);
    EXPECT_FALSE(s.caution.empty()) << odd.dump();
    EXPECT_EQ(s.accuracy_acceptance["status"], "not_accepted") << odd.dump();
  }
}

}  // namespace
}  // namespace mscal::engine
