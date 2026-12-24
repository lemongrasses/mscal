#pragma once

// Workflow overview (ADR-0006 §5): which calibrations the rig needs, in which order, how far each one
// is, and what to do next. Nothing is configured: the steps come from the workspace sensors and what
// the registered algorithms declare (sensor roles, upstream inputs, covered kinds, data requirements);
// the states come from the store (tasks, runs, validations, adoption events). The GUI Workflow page,
// the Status tab, `mscal workflow`, `mscal status` and exports all take their state labels from here.
//
// Rules:
// - One step per (calibration kind, sensor combination) = one Active slot. Kinds whose result is
//   contained in another kind (`covered_by_kind`) are suggested only when they already have tasks.
// - Single-sensor kinds: every fitting sensor. Multi-sensor kinds: a combination is a step when a
//   dataset binds streams to all its sensors, a task or Active result exists for it, or it is the only
//   combination; the others are listed in `notes`.
// - A bound recording is suitable only when every sensor's stream has data and meets the algorithm's
//   data requirements (thresholds of existing checks: the task's acceptance setting, else the default);
//   unsuitable recordings are listed with the reason. A length that cannot be told is not held against it.
// - Order: stage (0 without upstream inputs, else 1 + deepest upstream), then fewer sensors first,
//   then registry order, then workspace sensor order.
// - Several tasks per slot: the newest run across all of them decides the state (tasks are listed).
// - Only acceptance validations count; exploratory ones are mentioned in the details.
// - Next step: started, unfinished work first; then a step with suitable data but no task; then failed
//   steps (they need better data or settings, so they do not block the rest); then steps needing data.
//   Steps set to "not now" (deferred) are skipped; their state is still shown.

#include <string>
#include <vector>

#include "mscal/engine/engine.hpp"
#include "mscal/model/records.hpp"

namespace mscal::engine {

enum class StepState {
  NeedsData,           // no suitable recording of the step's sensors
  WaitingForUpstream,  // a required input has no valid Active result
  NoTask,              // suitable data is there, no task yet
  NotRun,              // task exists, never run
  Running,
  RunFailed,           // newest run failed or did not converge
  RunCancelled,        // newest run was cancelled or interrupted (aborted)
  RunOutdated,         // newest run used an upstream result that is no longer Active
  NeedsValidation,     // newest run succeeded, no acceptance validation (under the current settings)
  ValidationFailed,    // newest acceptance validation failed or was inconclusive
  ReadyToAdopt,        // newest acceptance validation passed, not adopted
  Active,              // Active result, formally valid
  ActiveNotValid,      // Active result with reasons (stale, changed data, newer acceptance settings, ...)
};

// What the user sees: the states named in the GUI, CLI and exports.
enum class StepPhase {
  NotStarted,
  NeedsData,
  Waiting,           // for an earlier step
  Running,
  RunFailed,
  Cancelled,         // run cancelled or aborted
  NotValidated,      // run succeeded, not validated yet
  ValidationFailed,  // failed or inconclusive
  Validated,         // passed, not adopted yet
  Adopted,
  Outdated,          // something it depends on changed
};

enum class StepAction {
  None,
  ImportData,
  DoUpstream,     // finish the upstream step first
  CreateTask,
  RunTask,
  ReviewRun,      // look at the failed run, adjust the task or the data, run again
  Validate,
  ReviewValidation,
  Adopt,
  Rerun,          // run the task again (e.g. upstream result changed)
  Revalidate,     // validate the Active run under the current acceptance settings
  CheckData,      // the dataset is missing or changed: re-import or restore it
};

struct WorkflowStep {
  std::string slot_key;
  std::string kind;
  std::string algorithm_id;
  std::string title;
  std::vector<std::string> sensors;           // sensor ids, in the algorithm's order
  int stage = 0;
  std::vector<std::string> upstream;          // slot keys of required inputs bound to Active results
  std::vector<std::string> upstream_missing;  // those without a valid Active result
  std::vector<std::string> datasets;          // suitable recordings (all sensors bound, data meets the requirements)
  std::vector<std::string> unsuitable;        // bound recordings that cannot be used, with the reason
  std::vector<std::string> tasks;             // tasks of this slot, oldest first
  std::string task_id;                        // task the state refers to (newest run's, else newest)
  std::string run_id;                         // run the state refers to
  std::string validation_id;                  // validation the state refers to
  StepState state = StepState::NoTask;
  StepPhase phase = StepPhase::NotStarted;
  std::string label;                          // the state as shown, e.g. "Outdated — upstream result changed"
  StepAction action = StepAction::None;
  std::string summary;                        // one line: what the state means and what to do
  std::vector<std::string> details;           // reasons and notes
  std::string caution;                        // the algorithm's caution, if any
  std::string recording;                      // what data the calibration needs
  bool suggested = true;                      // false: shown only because records exist (covered kind)
  bool deferred = false;                      // set to "not now" by the user: skipped for the next step
};

struct SensorOverview {
  std::string id;
  std::string name;
  model::SensorRole role = model::SensorRole::Camera;
  std::string model;
  std::size_t streams = 0;   // dataset streams bound to the sensor
  std::size_t steps = 0;     // workflow steps involving the sensor
  std::size_t active = 0;    // of which adopted and valid
  bool calibratable = true;  // some algorithm takes a sensor of this role
};

struct WorkflowPlan {
  std::vector<SensorOverview> sensors;
  std::vector<WorkflowStep> steps;  // recommended order
  int next = -1;                    // recommended next step, -1 when none is actionable
  std::vector<std::string> notes;
};

// `verify_datasets` re-checks dataset fingerprints (reads the files; slow on large datasets).
WorkflowPlan plan_workflow(Engine& engine, bool verify_datasets = false);

// A task for a step (for the user to review before it is created): the step's algorithm and sensors,
// a suitable dataset that no task of another kind uses (else the first suitable one), and the target of
// an existing task, preferring one on the same dataset, then one on the same sensors (newest wins).
TaskSpec suggest_task(Engine& engine, const WorkflowStep& step);

// Marks a step "not now" (or back). Kept in the workspace settings; only the next-step choice changes.
Status set_deferred(Engine& engine, const std::string& slot_key, bool deferred);

// The state of an Active slot as every surface shows it: Adopted (with the kind's caution, if any) or
// Outdated with the reason ("upstream result changed", "data changed or missing", ...).
struct SlotLabel {
  StepPhase phase = StepPhase::Adopted;
  std::string label;
  std::string caution;
};
SlotLabel describe_slot(Engine& engine, const SlotStatus& slot);
// The state of any run, with the same labels: its slot's label when it is the adopted run, else run
// failed / cancelled / not validated / validation failed / validated / outdated (upstream changed).
SlotLabel describe_run(Engine& engine, const model::Run& run);

// The same for a list of runs: what every row needs is read once, by the caller, for one fill of the list (KI-48). Not to be kept
// longer: it does not follow the workspace.
struct RunListRecords {
  std::vector<SlotStatus> active;
  std::vector<model::Validation> validations;
};
RunListRecords read_run_list_records(Engine& engine);
SlotLabel describe_run(Engine& engine, const model::Run& run, const RunListRecords& records);

// A validation outcome as every surface shows it: "passed — checks only, accuracy not formally accepted"
// for kinds with a caution (records written before this text existed included); the outcome otherwise.
std::string outcome_text(Engine& engine, const model::Validation& v);
inline constexpr const char* kCheckedNotAccepted = "candidate result: checks only, accuracy not formally accepted";

std::string to_string(StepState s);
std::string to_string(StepPhase p);
std::string to_string(StepAction a);
model::Json to_json(const WorkflowPlan& plan);

}  // namespace mscal::engine
