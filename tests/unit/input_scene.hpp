#pragma once

// An adopted camera + IMU result, by default of the first method, whose own accuracy statement is empty, computed with one of several camera
// calibrations (KI-43: a result is at most as accepted as its inputs). The records are made up and written by the store itself.

#include <filesystem>
#include <fstream>
#include <string>

#include "mscal/core/ids.hpp"
#include "mscal/engine/engine.hpp"
#include "pose_scene.hpp"
#include "tree_path.hpp"

namespace mscal::testing {

enum class CameraFrom {
  Ours,                  // adopted here, by the method of this program
  UnknownMethod,         // adopted here, by a method that this program does not have
  CandidateExport,       // imported from the calibration.json of a workspace where it was a candidate
  Kalibr,                // imported from a Kalibr file, which says nothing of its accuracy
  UnreadableSet,         // an imported set whose record is not there
  UnreadableValidation,  // adopted here; the validation that the run was bound with is not there
};

struct InputScene {
  std::string slot, run_id, validation_id;
  std::string camera;  // what names the calibration in the sentence: a run, a set
};

template <typename T>
T need(Result<T> r) {
  if (!r.ok()) throw std::runtime_error(r.error().to_string());
  return std::move(r).value();
}

inline model::AdoptionEvent in_use(engine::Engine& e, model::Run r, bool adopt = true) {
  r.id = new_id("run");
  if (const auto s = e.store().begin_run(r); !s.ok()) throw std::runtime_error(s.error().to_string());
  r = need(e.store().seal_run(r));
  auto v = pose_validation(model::Outcome::Passed);
  v.run_id = r.id, v.task_id = r.task_id, v.acceptance_revision = r.task_id.empty() ? v.acceptance_revision : 1, v.compatibility = "compatible";
  v = need(e.store().add_validation(v));
  model::AdoptionEvent ev;
  ev.type = "adopt", ev.slot_key = model::slot_key(r.kind, r.sensors), ev.run_id = r.id, ev.validation_id = v.id;
  return adopt ? need(e.store().append_event(ev)) : ev;
}

inline model::Run camera_run(const std::string& cam, const std::string& method) {
  std::ifstream in(tree_path(MSCAL_FIXTURES_DIR) + "/old_formats/calibration_export_v1.json");
  model::Run r;
  r.kind = "camera_intrinsics", r.algorithm_id = method, r.sensors = {cam}, r.status = model::RunStatus::Succeeded;
  r.result = model::Json::parse(in)["result"];
  return r;
}

// `root`: a new folder; the workspace is root/ws, and what is imported comes from root/other.
inline InputScene input_scene(const std::filesystem::path& root, CameraFrom from, bool adopt = true, const std::string& method = "camera_imu.accel_lever_arm") {
  const auto create = [&](const char* name) { return need(engine::Engine::create_workspace(root / name, name, model::WorkspaceKind::Project)); };
  const auto camera_of = [](engine::Engine& e) { return need(e.add_sensor("cam0", model::SensorRole::Camera)).id; };
  auto e = create("ws");
  const std::string cam = camera_of(*e), imu = need(e->add_sensor("imu0", model::SensorRole::Imu)).id;
  InputScene s;
  model::InputBinding b;
  b.name = "intrinsics";
  if (from == CameraFrom::CandidateExport || from == CameraFrom::Kalibr) {
    auto other = create("other");
    const bool candidate = from == CameraFrom::CandidateExport;
    const auto ev = in_use(*other, camera_run(camera_of(*other), candidate ? "foreign.camera" : "camera_intrinsics.opencv"));
    engine::ExportOptions opts;
    opts.out_dir = root / "camera";
    need(other->export_slot(ev.slot_key, opts));
    engine::ParameterImport p;
    p.kind = "camera_intrinsics", p.sensors = {cam}, p.source_type = "prior_system", p.name = "from\nelsewhere";  // a line break must not end a comment line
    p.format = candidate ? "mscal_json" : "kalibr_camchain";
    p.file = opts.out_dir / (candidate ? "calibration.json" : "camchain.yaml");
    const auto set = need(e->import_parameters(p));
    b.source = "external", b.external_id = set.id, b.external_revision = set.revision, b.values = set.values;
    s.camera = "from elsewhere";
  } else if (from == CameraFrom::UnreadableSet) {
    b.source = "external", b.external_id = s.camera = "ext_not_there", b.external_revision = 1, b.values = camera_run(cam, "").result;
  } else {
    const auto run = camera_run(cam, from == CameraFrom::UnknownMethod ? "foreign.camera" : "camera_intrinsics.opencv");
    const auto ev = in_use(*e, run);
    b.source = "active", b.slot_key = ev.slot_key, b.run_id = s.camera = ev.run_id, b.values = run.result;
    b.validation_id = from == CameraFrom::UnreadableValidation ? "val_not_there" : ev.validation_id;
  }
  auto r = pose_run("camera_imu");
  r.sensors = {cam, imu}, r.inputs = {b}, r.algorithm_id = method;
  model::Task task;  // what a preview of the adoption compares with
  task.id = r.task_id = new_id("task"), task.name = "camera + IMU", task.kind = r.kind, task.sensors = r.sensors, task.algorithm_id = r.algorithm_id;
  task.acceptance.revision = 1;
  if (const auto saved = e->store().save_task(task); !saved.ok()) throw std::runtime_error(saved.error().to_string());
  const auto ev = in_use(*e, r, adopt);
  s.slot = ev.slot_key, s.run_id = ev.run_id, s.validation_id = ev.validation_id;
  return s;
}

}  // namespace mscal::testing
