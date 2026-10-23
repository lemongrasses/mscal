#pragma once

// Workflow overview (ADR-0006 §5): which calibrations the rig needs, in which order, how far each one
// is, and what to do next. Nothing is configured: the steps come from the workspace sensors and what
// the registered algorithms declare (sensor roles, upstream inputs, covered kinds); the states come
// from the store (tasks, runs, validations, adoption events). The GUI Workflow page and
// `mscal workflow` show the same plan.
//
// Rules:
// - One step per (calibration kind, sensor combination) = one Active slot. Kinds whose result is
//   contained in another kind (`covered_by_kind`) are suggested only when they already have tasks.
// - Single-sensor kinds: every fitting sensor. Multi-sensor kinds: a combination is a step when a
//   dataset has streams of all its sensors, a task or Active result exists for it, or it is the only
//   combination; the others are listed in `notes`.
// - Order: stage (0 without upstream inputs, else 1 + deepest upstream), then fewer sensors first,
//   then registry order, then workspace sensor order.
// - Several tasks per slot: the newest run across all of them decides the state (tasks are listed).
// - Only acceptance validations count; exploratory ones are mentioned in the details.
// - Next step: the first started, unfinished step; else the first step with data but no task; else the
//   first step that needs data.

#include <string>
#include <vector>

#include "mscal/engine/engine.hpp"
#include "mscal/model/records.hpp"

namespace mscal::engine {

enum class StepState {
  NeedsData,           // no dataset has streams of all the step's sensors
  WaitingForUpstream,  // a required input has no valid Active result
  NoTask,              // data is there, no task yet
  NotRun,              // task exists, never run
  Running,
  RunFailed,           // newest run did not succeed
  RunOutdated,         // newest run used an upstream result that is no longer Active
  NeedsValidation,     // newest run succeeded, no acceptance validation
  ValidationFailed,    // newest acceptance validation failed or was inconclusive
  ReadyToAdopt,        // newest acceptance validation passed, not adopted
  Active,              // Active result, formally valid
  ActiveNotValid,      // Active result with reasons (stale, changed data, newer acceptance settings, ...)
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
  std::vector<std::string> datasets;          // datasets with streams of all the step's sensors
  std::vector<std::string> tasks;             // tasks of this slot, oldest first
  std::string task_id;                        // task the state refers to (newest run's, else newest)
  std::string run_id;                         // run the state refers to
  std::string validation_id;                  // validation the state refers to
  StepState state = StepState::NoTask;
  StepAction action = StepAction::None;
  std::string summary;                        // one line: what the state means
  std::vector<std::string> details;           // reasons and notes
  std::string caution;                        // the algorithm's caution, if any
  std::string recording;                      // what data the calibration needs
  bool suggested = true;                      // false: shown only because records exist (covered kind)
};

struct SensorOverview {
  std::string id;
  std::string name;
  model::SensorRole role = model::SensorRole::Camera;
  std::string model;
  std::size_t streams = 0;   // dataset streams bound to the sensor
  std::size_t steps = 0;     // workflow steps involving the sensor
  std::size_t active = 0;    // of which Active and valid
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
// the first dataset holding all of them, and the target of an existing task, preferring one on the same
// dataset, then one on the same sensors (newest wins).
TaskSpec suggest_task(Engine& engine, const WorkflowStep& step);

std::string to_string(StepState s);
std::string to_string(StepAction a);
model::Json to_json(const WorkflowPlan& plan);

}  // namespace mscal::engine
