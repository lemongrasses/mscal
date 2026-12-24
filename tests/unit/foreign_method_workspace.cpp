// Writes the workspace of a program that has a method the others do not have (KI-43): a made-up camera + IMU method that returns
// a fixed pose is run, checked and, with "adopt", adopted by the engine itself. Used by test_unknown_method and test_gui_unknown_method.
//   mscal_foreign_method_workspace <new folder> adopt|leave [<the method's caution>]

#include <filesystem>
#include <iostream>

#include "mscal/engine/engine.hpp"
#include "tree_path.hpp"

namespace {

using namespace mscal;

class ForeignMethod final : public algorithms::Algorithm {
 public:
  explicit ForeignMethod(const std::string& caution) {
    info_.id = "foreign.camera_imu", info_.version = "9.0.0", info_.kind = "camera_imu", info_.title = "Foreign method";
    info_.sensors = {{model::SensorRole::Camera, "camera"}, {model::SensorRole::Imu, "imu"}};
    info_.inputs = {{"intrinsics", "camera_intrinsics", 0, true, "camera intrinsics"}};
    info_.validator_id = "foreign.checks";
    info_.checks = {{"foreign_check", "Known to the foreign method only", model::CheckClass::Required, 1.0, "<=", ""}};
    info_.caution = caution;
  }
  const algorithms::AlgorithmInfo& info() const override { return info_; }
  Status check_settings(const model::Json&) const override { return ok_status(); }
  algorithms::RunOutput run(const algorithms::RunContext&) override {
    algorithms::RunOutput out;
    out.status = model::RunStatus::Succeeded;
    out.message = "made up";
    out.result = {{"T_cam_imu", {{"rotation", {{0.0, -1.0, 0.0}, {0.0, 0.0, -1.0}, {1.0, 0.0, 0.0}}}, {"translation", {0.01, 0.02, 0.03}}}},
                  {"timeshift_cam_imu_s", 0.004}};
    return out;
  }

 private:
  algorithms::AlgorithmInfo info_;
};

class ForeignChecks final : public algorithms::Validator {
 public:
  std::string id() const override { return "foreign.checks"; }
  std::string version() const override { return "9.0.0"; }
  bool compatible_with(const std::string&, const std::string&, std::string*) const override { return true; }
  algorithms::ValidationOutput validate(const algorithms::ValidationContext&) override {
    algorithms::ValidationOutput out;
    model::CheckResult c;
    c.id = "foreign_check", c.title = "Known to the foreign method only";
    c.check_class = model::CheckClass::Required;
    c.status = model::CheckStatus::Passed;
    out.checks.push_back(c);
    return out;
  }
};

template <typename T>
T need(Result<T> r) {
  if (r.ok()) return std::move(r).value();
  std::cerr << r.error().to_string() << "\n";
  std::exit(1);
}

}  // namespace

int main(int argc, char** argv) {
  if (argc < 3) return 2;
  algorithms::Registry::builtin().add(std::make_shared<ForeignMethod>(argc > 3 ? argv[3] : ""));
  algorithms::Registry::builtin().add(std::make_shared<ForeignChecks>());
  auto e = need(engine::Engine::create_workspace(argv[1], "foreign", model::WorkspaceKind::Project));
  const std::string cam = need(e->add_sensor("cam0", model::SensorRole::Camera)).id, imu = need(e->add_sensor("imu0", model::SensorRole::Imu)).id;
  engine::DatasetImport imp;
  // Four pictures and 0.2 s of a simulated rig; the method reads none of it. A copy: a folder that two tests look at in the same
  // moment can seem to be recorded just then.
  imp.path = std::string(argv[1]) + "_recording";
  std::filesystem::copy(mscal::testing::tree_path(MSCAL_FIXTURES_DIR) + "/old_formats/capture_v1", imp.path, std::filesystem::copy_options::recursive);
  imp.bindings = {{"cam0", cam}, {"imu0", imu}};
  engine::ParameterImport camera;  // so that the step does not wait for a camera calibration
  camera.kind = "camera_intrinsics", camera.sensors = {cam}, camera.format = "mscal_json", camera.source_type = "prior_system";
  camera.file = mscal::testing::tree_path(MSCAL_FIXTURES_DIR) + "/old_formats/calibration_export_v1.json";
  engine::TaskSpec spec;
  spec.input_sources["intrinsics"] = need(e->import_parameters(camera)).id;
  spec.kind = "camera_imu", spec.algorithm_id = "foreign.camera_imu", spec.sensors = {cam, imu};
  spec.dataset_ids = {need(e->import_dataset(imp)).id};
  const auto run = need(need(e->start_run(need(e->create_task(spec)).id))->wait());
  const auto v = need(e->validate(run.id, model::ValidationMode::Acceptance));
  if (run.status != model::RunStatus::Succeeded || v.outcome != model::Outcome::Passed) return 1;
  if (std::string(argv[2]) == "adopt") need(e->adopt(v.id, "test", ""));
  return 0;
}
