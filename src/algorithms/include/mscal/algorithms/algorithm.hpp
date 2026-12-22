#pragma once

// Calibration algorithm and validator contracts (built-in registry, no plugin loader).
//
// An algorithm declares its settings, the checks its validator evaluates and their
// classes, and runs against a frozen Run snapshot. Validators are separate so old Runs
// can be re-validated with newer validators (requirements §7.1).

#include <atomic>
#include <filesystem>
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include "mscal/core/result.hpp"
#include "mscal/model/records.hpp"

namespace mscal::algorithms {

namespace fs = std::filesystem;
using model::Json;

struct SettingSpec {
  std::string key;
  std::string type;  // "enum" | "int" | "number" | "bool" | "object"
  Json default_value;
  std::vector<std::string> choices;  // for enums
  bool advanced = false;
  std::string description;
};

struct CheckSpec {
  std::string id;
  std::string title;
  model::CheckClass check_class = model::CheckClass::Required;
  Json default_threshold;   // null for non-numeric checks
  std::string comparator;   // "<=", ">=", ""
  std::string unit;
  bool threshold_adjustable = true;
  bool enabled_by_default = true;  // optional checks only
};

// One subject sensor of a task, in order (e.g. camera then IMU for camera-IMU).
struct SensorSpec {
  model::SensorRole role = model::SensorRole::Camera;
  std::string name;  // e.g. "camera", "imu"
};

// An upstream calibration the algorithm consumes: the Active result of `kind` for the task's
// sensor number `sensor_index`. Bound when a Run starts (identity + values copied into the Run).
struct InputSpec {
  std::string name;
  std::string kind;
  std::size_t sensor_index = 0;
  bool required = true;
  std::string description;
};

// Data a calibration cannot do without, checked on a dataset's stream summary before a task is
// suggested. Only hard facts: a requirement ties a measurable quantity of one sensor's stream to an
// existing check, whose threshold (the task's acceptance setting, else the check default) applies. An
// empty stream never qualifies, with or without a requirement.
struct DataRequirement {
  enum class Measure { Samples, DurationS };
  std::size_t sensor_index = 0;
  std::string check_id;  // e.g. "duration_s", "min_views"
  Measure measure = Measure::Samples;
  std::string what;      // what the data must show, e.g. "with the IMU at rest"
};

struct AlgorithmInfo {
  std::string id;
  std::string version;
  std::string kind;  // calibration kind, e.g. "camera_intrinsics"
  std::string title;
  std::string description;
  std::vector<SensorSpec> sensors;
  std::vector<InputSpec> inputs;
  std::vector<SettingSpec> settings;
  std::string validator_id;
  std::vector<CheckSpec> checks;
  // Workflow metadata (no effect on results). `covered_by_kind`: a result of that kind for the same
  // sensors contains this one (e.g. a rotation-only initialisation), so the workflow overview suggests
  // that kind instead. `caution`: what a passed validation does not establish, shown with every result
  // of this kind (workflow, viewer, export). `recording`: what data the calibration needs, for the user.
  std::string covered_by_kind;
  std::string caution;
  std::string recording;
  std::vector<DataRequirement> data_requirements;
  // The method a task gets that names only the kind. Exactly one method of a kind that has several carries it;
  // a second method is chosen by its id. Not stored: a task and a run keep the id of the method they use.
  bool default_for_kind = false;

  Json default_settings() const;
};

class CancelToken {
 public:
  void request() { flag_.store(true); }
  bool requested() const { return flag_.load(); }

 private:
  std::atomic<bool> flag_{false};
};

struct Progress {
  std::string stage;
  std::string message;
  double fraction = -1.0;  // [0, 1]; -1: unknown (no fake percentages)
};
// A fraction that is not in [0, 1] is a mistake of who measured it: unknown, rather than a full bar.
Progress checked(Progress p);
using ProgressFn = std::function<void(const Progress&)>;

struct ResolvedDataset {
  model::Dataset record;
  fs::path path;  // absolute
};

struct RunContext {
  const model::Run& run;
  std::vector<ResolvedDataset> datasets;
  fs::path run_dir;  // artifacts go to run_dir / "artifacts"
  ProgressFn progress;
  const CancelToken& cancel;
};

struct RunOutput {
  model::RunStatus status = model::RunStatus::Failed;
  std::string message;
  Json result = Json::object();
  Json diagnostics = Json::object();
  Json selection = Json::object();
  std::vector<model::ArtifactRef> artifacts;  // paths relative to run_dir
};

class Algorithm {
 public:
  virtual ~Algorithm() = default;
  virtual const AlgorithmInfo& info() const = 0;
  // Checks settings before a Run starts (preflight).
  virtual Status check_settings(const Json& settings) const = 0;
  virtual RunOutput run(const RunContext& ctx) = 0;
};

struct ValidationContext {
  const model::Run& run;
  fs::path run_dir;
  const model::Task& task;
  model::ValidationMode mode;
  std::vector<ResolvedDataset> extra_datasets;  // independent validation dataset, if any
  std::vector<ResolvedDataset> source_datasets;  // the run's own datasets (empty when not resolvable)
  const CancelToken& cancel;
};

struct ValidationOutput {
  std::vector<model::CheckResult> checks;
  Json data = Json::object();
  Json metrics = Json::object();
  std::string compatibility = "compatible";
};

class Validator {
 public:
  virtual ~Validator() = default;
  virtual std::string id() const = 0;
  virtual std::string version() const = 0;
  // Whether this validator understands results produced by (algorithm, version).
  virtual bool compatible_with(const std::string& algorithm_id, const std::string& version,
                               std::string* reason) const = 0;
  virtual ValidationOutput validate(const ValidationContext& ctx) = 0;
};

class Registry {
 public:
  static Registry& builtin();  // all algorithms compiled into this build

  void add(std::shared_ptr<Algorithm> a);
  void add(std::shared_ptr<Validator> v);
  std::shared_ptr<Algorithm> algorithm(const std::string& id) const;
  std::shared_ptr<Validator> validator(const std::string& id) const;
  std::vector<std::shared_ptr<Algorithm>> algorithms() const;
  std::vector<std::shared_ptr<Algorithm>> algorithms_for(const std::string& kind) const;
  // The method marked `default_for_kind`, or the only one of the kind; null when none or more than one is marked
  // among several (never a guess by the order of registration).
  std::shared_ptr<Algorithm> default_for(const std::string& kind) const;

 private:
  std::vector<std::shared_ptr<Algorithm>> algorithms_;
  std::vector<std::shared_ptr<Validator>> validators_;
};

// Evaluates a numeric check: passes when `value <comparator> threshold`.
model::CheckResult numeric_check(const CheckSpec& spec, const Json& thresholds, double value,
                                 bool enabled = true);
model::CheckResult skipped_check(const CheckSpec& spec, const std::string& reason, bool enabled = true);
const CheckSpec* find_check(const AlgorithmInfo& info, const std::string& id);
// The limit a check is judged by: the task's own where the algorithm allows one, else the check's default.
Json limit_of(const CheckSpec& spec, const Json& task_thresholds);
// The same as a number, for what is shown before there is a run (review windows, live guidance, suitability of a
// recording), so that it cannot disagree with the validation. `task` may be null; `fallback`: no such check, or no number.
double check_limit(const AlgorithmInfo& info, const std::string& id, const model::Task* task, double fallback);

// Checks that `values` has the result format of `kind` that consuming algorithms read
// (camera_intrinsics, camera_imu, lidar_camera), e.g. before binding external parameters.
Status check_result_values(const std::string& kind, const Json& values);

}  // namespace mscal::algorithms
