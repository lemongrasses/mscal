#pragma once

// Persisted records of a calibration workspace (ADR-0004).
//
// Every record carries a `schema` string ("mscal.<kind>.v<N>"). Algorithm-specific
// payloads (settings, results, diagnostics) are kept as JSON objects so the record
// schemas stay stable while algorithms evolve.

#include <cstdint>
#include <map>
#include <string>
#include <vector>

#include <nlohmann/json.hpp>

namespace mscal::model {

using Json = nlohmann::json;

// ---------------------------------------------------------------- workspace

enum class WorkspaceKind { Project, Standalone };
enum class SensorRole { Camera, Imu, Lidar, Gnss };

struct Sensor {
  std::string id;
  std::string name;
  SensorRole role = SensorRole::Camera;
  std::string frame_id;
  std::string model;  // free text, e.g. "Basler acA1300-75gc"
  std::string notes;
};

struct Workspace {
  static constexpr const char* kSchema = "mscal.workspace.v1";
  std::string schema = kSchema;
  std::string id;
  std::string name;
  WorkspaceKind kind = WorkspaceKind::Project;
  std::string created_at;
  std::vector<Sensor> sensors;
  Json settings = Json::object();
};

// ---------------------------------------------------------------- dataset

struct StreamBinding {
  std::string stream;     // reader-specific stream name, e.g. "cam0"
  std::string sensor_id;  // workspace sensor this stream belongs to
  std::string kind;       // "images", "imu", ...
};

// Lightweight change detection (not an integrity proof): per-file size, mtime and a
// sampled-block hash, combined into one manifest hash.
struct Fingerprint {
  std::string method;  // e.g. "sampled-sha256.v1"
  std::uint64_t file_count = 0;
  std::uint64_t total_bytes = 0;
  std::string manifest_sha256;
  std::string computed_at;
};

// Immutable once written. Relinking to different content creates a new record with
// `supersedes` pointing at the previous one.
struct Dataset {
  static constexpr const char* kSchema = "mscal.dataset.v1";
  std::string schema = kSchema;
  std::string id;
  std::string name;
  std::string reader;  // e.g. "euroc_asl", "image_folder"
  std::string path;    // absolute, or relative to the workspace root
  std::string supersedes;
  std::vector<StreamBinding> streams;
  Json time_base = Json::object();  // {"clock_domain": "...", "unit": "ns"} or Unknown
  Fingerprint fingerprint;
  Json metadata = Json::object();   // reader-provided summary (counts, resolution, ...)
  std::string created_at;
};

// ---------------------------------------------------------------- task

enum class ConstraintKind { InitialGuess, Fixed, Prior };

struct Constraint {
  std::string parameter;  // algorithm-declared parameter name
  ConstraintKind kind = ConstraintKind::InitialGuess;
  Json value;
  std::string unit;
  Json sigma;             // prior only; null otherwise
  std::string source;     // "measured" | "cad" | "history" | "manual" | ...
  std::string note;
};

struct ValidationDataSpec {
  std::string mode = "holdout";  // "none" | "holdout" | "dataset"
  double holdout_fraction = 0.2;
  std::string dataset_id;        // mode == "dataset"
};

struct AcceptanceSettings {
  int revision = 1;
  Json thresholds = Json::object();             // check id -> threshold
  std::vector<std::string> enabled_optional_checks;
  std::string applied_at;
};

struct Task {
  static constexpr const char* kSchema = "mscal.task.v2";
  static constexpr const char* kPreviousSchema = "mscal.task.v1";  // read as v2 (no input_sources)
  static constexpr const char* kNewestSchema = "mscal.task.v3";    // only with a board that v2 cannot describe, see schema_for()
  std::string schema = kSchema;
  std::string id;
  std::string name;
  std::string kind;                  // e.g. "camera_intrinsics"
  std::vector<std::string> sensors;  // ordered subject sensor ids
  std::string algorithm_id;
  Json settings = Json::object();
  std::vector<Constraint> constraints;
  std::vector<std::string> dataset_ids;
  ValidationDataSpec validation_data;
  AcceptanceSettings acceptance;
  // Input name -> ExternalParameterSet id. Inputs not listed bind the Active result (v2).
  std::map<std::string, std::string> input_sources;
  int revision = 1;
  std::string created_at;
  std::string updated_at;
};

// ---------------------------------------------------------------- external parameters

// Where an externally obtained calibration came from (ADR-0004 §6).
struct ParameterSource {
  std::string type;         // vendor_certificate | datasheet | document | prior_system | reference_dataset | manual
  std::string description;  // free text, e.g. "KITTI raw 2011_09_26 calib_cam_to_cam.txt"
  std::string file;         // file imported (absolute path at import time)
  std::string file_sha256;
  std::string format;       // kitti_cam_to_cam | kitti_velo_to_cam | kalibr_camchain
  std::string selector;     // part of the file used, e.g. "00" or "cam0"
};

// A calibration not solved by mscal (vendor, datasheet, other tool, reference dataset). It can be
// bound as a task input, keeping its source and frame conventions; it is never a Run and never
// Active. Immutable; a corrected set is a new record.
struct ExternalParameterSet {
  static constexpr const char* kSchema = "mscal.params.v1";
  std::string schema = kSchema;
  std::string id;
  std::string name;
  std::string kind;                  // result kind, e.g. "camera_intrinsics"
  std::vector<std::string> sensors;  // ordered subject sensor ids
  int revision = 1;
  Json values = Json::object();      // same format as a Run result of `kind`
  ParameterSource source;
  Json frames = Json::object();      // coordinate frames / conventions of the values
  std::string notes;
  std::string created_at;
  std::string content_sha256;
};

// ---------------------------------------------------------------- the board

// The simple page's board when workspace.json cannot say it: one with two square sizes (ADR-0013). A record of its own, page_board.json, so
// that no form an older program reads is changed.
struct PageBoard {
  static constexpr const char* kSchema = "mscal.page_board.v1";
  std::string schema = kSchema;
  Json target;
};

// Whether a board's description (targets::to_json) is one that an older program would take for another board. Such a one is kept only in
// records that it refuses to read: task v3, run v3, PageBoard.
bool board_needs_v3(const Json& target);
// The first field of a board's description that this program does not know; empty: it knows them all. A reader of the records above refuses
// a board that has one, so that a later program can add to a board without a new version.
std::string unknown_board_field(const Json& target);

struct Task;
struct Run;
// The version a record is written in: the newest only if it holds a board that needs it, else the one it has had without such boards.
std::string schema_for(const Task& t);
std::string schema_for(const Run& r);
// The boards a record holds.
std::vector<Json> boards_of(const Task& t);
std::vector<Json> boards_of(const Run& r);

// ---------------------------------------------------------------- run

enum class RunStatus { Pending, Running, Succeeded, Failed, NotConverged, Cancelled, Aborted };

struct DatasetRef {
  std::string dataset_id;
  std::string fingerprint;  // manifest hash at run time
};

// Identity of an upstream input actually used by a Run (Stale detection compares ids).
struct InputBinding {
  std::string name;
  std::string source;  // "active" | "external"
  std::string slot_key;
  std::string run_id;
  std::string validation_id;
  std::string external_id;
  int external_revision = 0;
  Json values;
  std::string values_sha256;
  // Run schema v2: where the input may be used, copied from the validation that made it Active, e.g.
  // camera intrinsics' area_of_use (validator >= 1.2: radius_px, principal_point, source). Null when that
  // validation records none (older validator) and for external inputs.
  Json area_of_use;
};

struct ArtifactRef {
  std::string path;  // relative to the run directory
  std::string sha256;
  std::uint64_t bytes = 0;
  std::string description;
};

struct Run {
  static constexpr const char* kSchema = "mscal.run.v2";
  static constexpr const char* kPreviousSchema = "mscal.run.v1";  // read as v2 (inputs without area_of_use)
  static constexpr const char* kNewestSchema = "mscal.run.v3";    // only with a board that v2 cannot describe, see schema_for()
  std::string schema = kSchema;
  std::string id;
  std::string task_id;
  int task_revision = 0;
  std::string kind;
  std::vector<std::string> sensors;
  std::string algorithm_id;
  std::string algorithm_version;
  std::string software_version;
  Json settings = Json::object();
  std::vector<Constraint> constraints;
  std::vector<DatasetRef> datasets;
  std::vector<InputBinding> inputs;
  ValidationDataSpec validation_data;
  Json selection = Json::object();  // samples/frames actually used, calibration vs holdout
  RunStatus status = RunStatus::Pending;
  std::string message;
  Json result = Json::object();
  Json diagnostics = Json::object();
  std::vector<ArtifactRef> artifacts;
  std::string started_at;
  std::string finished_at;
  Json provenance = Json::object();  // e.g. import origin
  std::string content_sha256;        // set when sealed
};

// ---------------------------------------------------------------- validation

enum class ValidationMode { Exploratory, Acceptance };
enum class CheckClass { Mandatory, Required, Optional, Advisory };
enum class CheckStatus { Passed, Failed, Skipped, NotEvaluated };
enum class Outcome { Passed, Failed, Inconclusive, NotEvaluated };

struct CheckResult {
  std::string id;
  std::string title;
  CheckClass check_class = CheckClass::Required;
  bool enabled = true;  // optional checks may be disabled by acceptance settings
  CheckStatus status = CheckStatus::NotEvaluated;
  Json value;        // measured value (null if not evaluated)
  Json threshold;    // threshold used (null for non-numeric checks)
  std::string comparator;  // "<=", ">=", "==" or ""
  std::string unit;
  std::string reason;      // why it failed / was skipped
};

struct Validation {
  static constexpr const char* kSchema = "mscal.validation.v1";
  std::string schema = kSchema;
  std::string id;
  std::string run_id;
  std::string task_id;
  std::string validator_id;
  std::string validator_version;
  ValidationMode mode = ValidationMode::Exploratory;
  int acceptance_revision = 0;
  Json thresholds = Json::object();
  Json data = Json::object();     // which data was used (in-sample, holdout, dataset id)
  std::vector<CheckResult> checks;
  Outcome outcome = Outcome::NotEvaluated;
  std::string compatibility;      // "compatible" or a reason
  Json metrics = Json::object();  // extra numbers for display
  std::string created_at;
  Json provenance = Json::object();
  std::string content_sha256;
};

// Overall outcome from individual checks (§7.1): any enabled mandatory/required/optional
// check Failed -> Failed; else any of them Skipped/NotEvaluated -> Inconclusive; else, if at
// least one was evaluated -> Passed; no checks -> NotEvaluated. Advisory never decides.
Outcome compute_outcome(const std::vector<CheckResult>& checks);
// An Advisory check that reports a figure and states no condition at all: no comparator, no
// threshold, and a status that was never decided. It decides nothing (compute_outcome skips every
// Advisory check) and raises no warning; surfaces show it as "information". A check with a real
// pass/fail condition is never one of these, even an Advisory one with no numeric threshold
// (camera_intrinsics `distortion_monotonic_corners` passes or fails and keeps its own status).
bool is_information(const CheckResult& c);
// The status word to show for a check: "information" for the above, else to_string(c.status).
std::string status_text(const CheckResult& c);


// ---------------------------------------------------------------- active

struct AdoptionEvent {
  std::uint64_t seq = 0;  // assigned by the store
  std::string type;       // "adopt"
  std::string slot_key;
  std::string run_id;
  std::string validation_id;
  std::string actor;
  std::string at;
  std::string note;
};

// Key of the Active slot a run belongs to, e.g. "camera_intrinsics:snr_01J...".
std::string slot_key(const std::string& kind, const std::vector<std::string>& sensors);

// String helpers for display / CLI.
std::string to_string(RunStatus s);
std::string to_string(Outcome o);
std::string to_string(CheckStatus s);
std::string to_string(CheckClass c);
std::string to_string(ValidationMode m);
std::string to_string(SensorRole r);
std::string to_string(WorkspaceKind k);
bool parse_role(const std::string& s, SensorRole* out);

// ---------------------------------------------------------------- JSON
// Missing fields take their default values (forward-compatible reads).

NLOHMANN_JSON_SERIALIZE_ENUM(WorkspaceKind, {{WorkspaceKind::Project, "project"},
                                             {WorkspaceKind::Standalone, "standalone"}})
NLOHMANN_JSON_SERIALIZE_ENUM(SensorRole, {{SensorRole::Camera, "camera"},
                                          {SensorRole::Imu, "imu"},
                                          {SensorRole::Lidar, "lidar"},
                                          {SensorRole::Gnss, "gnss"}})
NLOHMANN_JSON_SERIALIZE_ENUM(ConstraintKind, {{ConstraintKind::InitialGuess, "initial_guess"},
                                              {ConstraintKind::Fixed, "fixed"},
                                              {ConstraintKind::Prior, "prior"}})
NLOHMANN_JSON_SERIALIZE_ENUM(RunStatus, {{RunStatus::Pending, "pending"},
                                         {RunStatus::Running, "running"},
                                         {RunStatus::Succeeded, "succeeded"},
                                         {RunStatus::Failed, "failed"},
                                         {RunStatus::NotConverged, "not_converged"},
                                         {RunStatus::Cancelled, "cancelled"},
                                         {RunStatus::Aborted, "aborted"}})
NLOHMANN_JSON_SERIALIZE_ENUM(ValidationMode, {{ValidationMode::Exploratory, "exploratory"},
                                              {ValidationMode::Acceptance, "acceptance"}})
NLOHMANN_JSON_SERIALIZE_ENUM(CheckClass, {{CheckClass::Mandatory, "mandatory"},
                                          {CheckClass::Required, "required"},
                                          {CheckClass::Optional, "optional"},
                                          {CheckClass::Advisory, "advisory"}})
NLOHMANN_JSON_SERIALIZE_ENUM(CheckStatus, {{CheckStatus::NotEvaluated, "not_evaluated"},
                                           {CheckStatus::Passed, "passed"},
                                           {CheckStatus::Failed, "failed"},
                                           {CheckStatus::Skipped, "skipped"}})
NLOHMANN_JSON_SERIALIZE_ENUM(Outcome, {{Outcome::NotEvaluated, "not_evaluated"},
                                       {Outcome::Passed, "passed"},
                                       {Outcome::Failed, "failed"},
                                       {Outcome::Inconclusive, "inconclusive"}})

NLOHMANN_DEFINE_TYPE_NON_INTRUSIVE_WITH_DEFAULT(Sensor, id, name, role, frame_id, model, notes)
NLOHMANN_DEFINE_TYPE_NON_INTRUSIVE_WITH_DEFAULT(Workspace, schema, id, name, kind, created_at,
                                                sensors, settings)
NLOHMANN_DEFINE_TYPE_NON_INTRUSIVE_WITH_DEFAULT(StreamBinding, stream, sensor_id, kind)
NLOHMANN_DEFINE_TYPE_NON_INTRUSIVE_WITH_DEFAULT(Fingerprint, method, file_count, total_bytes,
                                                manifest_sha256, computed_at)
NLOHMANN_DEFINE_TYPE_NON_INTRUSIVE_WITH_DEFAULT(Dataset, schema, id, name, reader, path,
                                                supersedes, streams, time_base, fingerprint,
                                                metadata, created_at)
NLOHMANN_DEFINE_TYPE_NON_INTRUSIVE_WITH_DEFAULT(Constraint, parameter, kind, value, unit, sigma,
                                                source, note)
NLOHMANN_DEFINE_TYPE_NON_INTRUSIVE_WITH_DEFAULT(ValidationDataSpec, mode, holdout_fraction,
                                                dataset_id)
NLOHMANN_DEFINE_TYPE_NON_INTRUSIVE_WITH_DEFAULT(AcceptanceSettings, revision, thresholds,
                                                enabled_optional_checks, applied_at)
NLOHMANN_DEFINE_TYPE_NON_INTRUSIVE_WITH_DEFAULT(Task, schema, id, name, kind, sensors,
                                                algorithm_id, settings, constraints, dataset_ids,
                                                validation_data, acceptance, input_sources, revision,
                                                created_at, updated_at)
NLOHMANN_DEFINE_TYPE_NON_INTRUSIVE_WITH_DEFAULT(ParameterSource, type, description, file, file_sha256,
                                                format, selector)
NLOHMANN_DEFINE_TYPE_NON_INTRUSIVE_WITH_DEFAULT(ExternalParameterSet, schema, id, name, kind, sensors,
                                                revision, values, source, frames, notes, created_at,
                                                content_sha256)
NLOHMANN_DEFINE_TYPE_NON_INTRUSIVE_WITH_DEFAULT(DatasetRef, dataset_id, fingerprint)
NLOHMANN_DEFINE_TYPE_NON_INTRUSIVE_WITH_DEFAULT(InputBinding, name, source, slot_key, run_id,
                                                validation_id, external_id, external_revision,
                                                values, values_sha256, area_of_use)
NLOHMANN_DEFINE_TYPE_NON_INTRUSIVE_WITH_DEFAULT(ArtifactRef, path, sha256, bytes, description)
NLOHMANN_DEFINE_TYPE_NON_INTRUSIVE_WITH_DEFAULT(Run, schema, id, task_id, task_revision, kind,
                                                sensors, algorithm_id, algorithm_version,
                                                software_version, settings, constraints, datasets,
                                                inputs, validation_data, selection, status,
                                                message, result, diagnostics, artifacts,
                                                started_at, finished_at, provenance,
                                                content_sha256)
NLOHMANN_DEFINE_TYPE_NON_INTRUSIVE_WITH_DEFAULT(CheckResult, id, title, check_class, enabled,
                                                status, value, threshold, comparator, unit,
                                                reason)
NLOHMANN_DEFINE_TYPE_NON_INTRUSIVE_WITH_DEFAULT(Validation, schema, id, run_id, task_id,
                                                validator_id, validator_version, mode,
                                                acceptance_revision, thresholds, data, checks,
                                                outcome, compatibility, metrics, created_at,
                                                provenance, content_sha256)
NLOHMANN_DEFINE_TYPE_NON_INTRUSIVE_WITH_DEFAULT(PageBoard, schema, target)
NLOHMANN_DEFINE_TYPE_NON_INTRUSIVE_WITH_DEFAULT(AdoptionEvent, seq, type, slot_key, run_id,
                                                validation_id, actor, at, note)

}  // namespace mscal::model
