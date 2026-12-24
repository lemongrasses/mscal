#pragma once

// Calibration engine: the services shared by the CLI and the GUI.
// No GUI or OpenCV types in this header.

#include <atomic>
#include <condition_variable>
#include <filesystem>
#include <map>
#include <memory>
#include <optional>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "mscal/algorithms/algorithm.hpp"
#include "mscal/core/result.hpp"
#include "mscal/model/records.hpp"
#include "mscal/store/workspace_store.hpp"

namespace mscal::engine {

namespace fs = std::filesystem;
using model::Json;

struct DatasetImport {
  fs::path path;
  std::string reader = "auto";
  std::string name;
  std::map<std::string, std::string> bindings;  // stream name -> sensor id
};

struct TaskSpec {
  std::string name;
  std::string kind;
  std::vector<std::string> sensors;
  std::string algorithm_id;           // empty: the default algorithm of `kind`
  Json settings = Json::object();     // merged over the algorithm defaults
  std::vector<std::string> dataset_ids;
  model::ValidationDataSpec validation_data;
  Json thresholds = Json::object();   // overrides of default check thresholds
  std::optional<std::vector<std::string>> enabled_optional_checks;  // nullopt: the algorithm's defaults
  // Input name -> ExternalParameterSet id (id or unique id prefix); other inputs bind Active results.
  std::map<std::string, std::string> input_sources;
};

// Import of a calibration not solved by mscal (ADR-0004 §6): kept with its source and frames.
struct ParameterImport {
  std::string name;
  std::string kind;                  // camera_intrinsics | camera_imu | lidar_camera
  std::vector<std::string> sensors;  // names or ids, in the kind's sensor order
  fs::path file;
  std::string format;                // kitti_cam_to_cam | kitti_velo_to_cam | kalibr_camchain
  std::string selector;              // part of the file, e.g. "00" or "cam0" (format default if empty)
  std::string source_type = "document";  // vendor_certificate | datasheet | document | prior_system | reference_dataset | manual
  std::string description;
  std::string notes;
};

struct StreamSummary {
  std::string name;
  std::string kind;
  std::size_t count = 0;
  Json details = Json::object();
};

struct DatasetPreview {
  std::string reader;
  fs::path root;
  std::vector<StreamSummary> streams;
};

// External parameter import: the formats (`auto` first: by content and kind) and the kinds with the
// roles of their sensors, in order. Formats and conventions: src/engine/src/param_formats.hpp.
const std::vector<std::string>& parameter_formats();
const std::map<std::string, std::vector<model::SensorRole>>& parameter_kinds();

// Reads a dataset without registering it (for binding streams to sensors before import).
Result<DatasetPreview> inspect_dataset(const fs::path& path, const std::string& reader = "auto");
// Kalibr-style target YAML -> target settings JSON ({"type": ..., ...}).
Result<Json> target_settings_from_kalibr_yaml(const fs::path& path);

struct DatasetCheck {
  bool path_exists = false;
  bool unchanged = false;
  model::Fingerprint current;
};

// Live view of a running solver. Thread-safe.
class RunHandle {
 public:
  const std::string& run_id() const { return run_id_; }
  void cancel() { cancel_.request(); }
  bool cancel_requested() const { return cancel_.requested(); }
  bool finished() const { return finished_.load(); }
  algorithms::Progress progress() const;
  // Blocks until the run is sealed; returns the sealed record (or the sealing error).
  Result<model::Run> wait();
  ~RunHandle();

 private:
  friend class Engine;
  std::string run_id_;
  algorithms::CancelToken cancel_;
  std::atomic<bool> finished_{false};
  mutable std::mutex mu_;
  std::condition_variable cv_;
  algorithms::Progress progress_;
  std::unique_ptr<Result<model::Run>> outcome_;
  std::thread thread_;
};

// Why an Active result (or a run) is not formally valid; the machine-readable twin of the reason text.
enum class SlotIssue {
  Unreadable,          // adopted records cannot be read
  Changed,             // a sealed record no longer matches the content hash it carries
  NotReevaluated,      // newer acceptance settings applied, no validation under them yet
  FailedReevaluation,  // validation under the newer acceptance settings did not pass
  StaleUpstream,       // an input's Active result was replaced after the run
  DatasetMissing,
  DatasetChanged,      // fingerprint differs from the one recorded by the run
  BlockedByUpstream,   // an input slot is itself not valid
};

struct SlotStatus {
  std::string slot_key;
  std::string task_id;
  model::AdoptionEvent active;
  model::Run run;
  model::Validation validation;
  std::vector<std::string> reasons;  // empty = formally valid
  std::vector<SlotIssue> issues;     // one per reason, same order
  std::vector<std::string> upstream; // one per reason, same order: the slot it speaks of (StaleUpstream, BlockedByUpstream), else empty
  // Information that does not change validity, e.g. "validated with an older validator version:
  // validate again" (validator updates never invalidate adopted results on their own).
  std::vector<std::string> notices;
};
// Whether a run would take this Active result as its input: only one without reasons. Notices do not count. The one rule for
// starting a run, for judging a recording that needs the result, and for a page that offers to collect one.
bool usable_as_input(const SlotStatus& s);

struct AdoptPreview {
  bool allowed = false;
  std::vector<std::string> blockers;
  std::string slot_key;
  Json current = nullptr;   // result of the current Active (null if none)
  Json proposed;            // result of the run being adopted
  Json changes = Json::array();  // [{field, current, proposed, delta}]
  Json current_metrics = nullptr;
  Json proposed_metrics;
  std::string caution;  // non-empty: adopting does not accept the accuracy (shown in the adopt dialog)
  bool only_inputs = false;  // the caution is about the calibrations it was computed with; the method has none of its own
};

struct ExportOptions {
  fs::path out_dir;  // empty: <workspace>/exports/<timestamp>_<kind>
  bool json = true;
  bool yaml = true;
  bool html = true;
};

// What a passed validation of a kind does not establish: for algorithms with a caution (LiDAR-camera,
// LiDAR-IMU: KI-2/3/4) {"status": "not_accepted", "reasons": [...], "basis": ...}; null otherwise. Stored
// in their validation records and exports; every surface qualifies "passed" / "formal" with it.
Json accuracy_acceptance(const algorithms::AlgorithmInfo& info);

// What every surface says of a result's accuracy. A method this program has: its own caution, as above. A method it does not
// have (the workspace was used with another version, KI-43): never accepted, whatever the record says; what was recorded
// with its checks (`validation`, may be null) is repeated. A run that names no method has no statement: the empty one of an
// unreadable record, whose reasons speak, and none that the engine wrote (it takes the method from the task).
struct ResultStanding {
  bool method_known = true;
  bool inputs_accepted = true;         // false: it was computed with a calibration that is not accepted itself
  std::string caution;                 // one line; empty: nothing to say
  Json accuracy_acceptance = nullptr;  // for the export
  std::string input_note;              // one line; an input from outside this workspace that says nothing of its accuracy
};
// The method alone. What is shown or exported asks the one below.
ResultStanding result_standing(const algorithms::Registry& registry, const model::Run& run, const model::Validation* validation);
class Engine;
// The method and the inputs: a result is at most as accepted as the calibrations it was computed with (KI-43). They are looked
// up in the workspace when asked, nothing is stored; an input whose record cannot be read is not accepted.
ResultStanding result_standing(Engine& engine, const model::Run& run, const model::Validation* validation);
inline constexpr const char* kMethodNotKnown = "method not known to this version; accuracy not accepted";

struct ExportResult {
  fs::path dir;
  bool formal = false;  // false = diagnostic export
  std::string accuracy_limitation;  // non-empty: formal within the checks only, accuracy not formally accepted
  std::vector<std::string> reasons;
  std::vector<fs::path> files;
};

// Whose limits a judgement of a run was made with. Only those of the run's own task count: an acceptance revision
// counts the changes of one task's limits, and up to 0.1.0 another task's limits could judge a run too (KI-27).
bool judged_by_own_task(const model::Validation& v, const model::Run& run);

// The judgement of `run` that counts: the newest of this mode made for the run's own task; with `revision`, only
// one made at that acceptance revision. Null when there is none. Points into `validations`.
const model::Validation* judgement_of(const std::vector<model::Validation>& validations, const model::Run& run,
                                      model::ValidationMode mode = model::ValidationMode::Acceptance,
                                      std::optional<int> revision = std::nullopt);

class Engine {
 public:
  static Result<std::unique_ptr<Engine>> create_workspace(const fs::path& root, const std::string& name,
                                                          model::WorkspaceKind kind);
  static Result<std::unique_ptr<Engine>> open_workspace(const fs::path& root);
  // Creates an implicit (standalone) workspace under WorkspaceStore::default_standalone_dir().
  static Result<std::unique_ptr<Engine>> create_standalone(const std::string& name);
  ~Engine();

  store::WorkspaceStore& store() { return *store_; }
  const algorithms::Registry& registry() const { return *registry_; }

  // Sensors
  Result<model::Sensor> add_sensor(const std::string& name, model::SensorRole role,
                                   const std::string& frame_id = "", const std::string& model = "");
  Result<model::Sensor> find_sensor(const std::string& id_or_name) const;

  // Datasets
  Result<model::Dataset> import_dataset(const DatasetImport& spec);
  Result<DatasetCheck> check_dataset(const std::string& dataset_id);

  // External parameter sets (never Runs, never Active; bindable as task inputs)
  Result<model::ExternalParameterSet> import_parameters(const ParameterImport& spec);
  std::vector<model::ExternalParameterSet> parameter_sets() const;
  Result<model::ExternalParameterSet> find_parameters(const std::string& id_or_prefix) const;

  // Tasks
  Result<model::Task> create_task(const TaskSpec& spec);
  // Binds `input` to an external parameter set (empty: back to the Active result); new revision.
  Result<model::Task> set_task_input_source(const std::string& task_id, const std::string& input,
                                            const std::string& parameter_set_id);
  Result<model::Task> update_task_settings(const std::string& task_id, const Json& patch);
  // Formally applies new acceptance settings: bumps the acceptance revision and re-evaluates the Active
  // result of the task's slot with a new Acceptance validation (no solver), when a run of this task made it.
  Result<model::Task> apply_acceptance(const std::string& task_id, const Json& thresholds,
                                       const std::vector<std::string>& enabled_optional_checks);

  // Runs (one solver at a time)
  Result<std::shared_ptr<RunHandle>> start_run(const std::string& task_id);
  std::shared_ptr<RunHandle> current_run() const;

  // Validations
  Result<model::Validation> validate(const std::string& run_id, model::ValidationMode mode);

  // Adoption
  Result<AdoptPreview> preview_adopt(const std::string& validation_id);

  // Integrity of the records an action would vouch for: the run's own file, its artifacts and, when
  // given, the validation's file, each re-hashed against the content hash it carries. Empty when
  // everything verifies. One sentence per damaged record, used identically by the CLI, the GUI and
  // the export, so every surface says the same thing. Reading and listing never consult this: a
  // damaged record stays visible; only acceptance validation, adoption and a formal export refuse it.
  std::vector<std::string> seal_problems(const model::Run& run, const model::Validation* val) const;
  Result<model::AdoptionEvent> adopt(const std::string& validation_id, const std::string& actor,
                                     const std::string& note = "");

  // Status
  std::vector<SlotStatus> active_slots(bool verify_datasets = false);
  std::vector<std::string> run_reasons(const model::Run& run, bool verify_datasets = false);
  // The same checks with their codes (`reasons` and `upstream`, when given, receive the text and the slot it speaks of, in the same order).
  std::vector<SlotIssue> run_issues(const model::Run& run, bool verify_datasets = false,
                                    std::vector<std::string>* reasons = nullptr, std::vector<std::string>* upstream = nullptr);

  // Export
  Result<ExportResult> export_slot(const std::string& slot_key, const ExportOptions& opts);
  Result<ExportResult> export_run(const std::string& run_id, const std::string& validation_id,
                                  const ExportOptions& opts);

 private:
  Result<AdoptPreview> preview_adopt_impl(const std::string& validation_id);
  explicit Engine(std::unique_ptr<store::WorkspaceStore> store);
  Result<std::vector<algorithms::ResolvedDataset>> resolve(const std::vector<std::string>& ids);
  // Checks that a parameter set fits `input` of `algo` for the task sensors; returns its id.
  Result<std::string> check_input_source(const algorithms::Algorithm& algo, const std::vector<std::string>& sensors,
                                         const std::string& input, const std::string& parameter_set) const;
  std::vector<std::string> changed_device_stamps(const model::Run& run, const std::string& dataset_id) const;
  Result<model::Validation> validate_locked(const model::Run& run, const model::Task& task,
                                            model::ValidationMode mode);
  Result<ExportResult> export_impl(const model::Run& run, const model::Validation* validation,
                                   const model::AdoptionEvent* active, const std::vector<std::string>& reasons,
                                   const std::string& state_label, const ExportOptions& opts);

  std::unique_ptr<store::WorkspaceStore> store_;
  algorithms::Registry* registry_;
  mutable std::mutex run_mu_;
  std::shared_ptr<RunHandle> current_run_;
};

}  // namespace mscal::engine
