#include "mscal/engine/workflow.hpp"
#include "mscal/targets/target.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <functional>
#include <map>
#include <set>

namespace mscal::engine {
namespace {

using model::Json;

// Every assignment of distinct sensors to the algorithm's sensor slots.
void combinations(const std::vector<std::vector<std::string>>& choices, std::size_t i, std::vector<std::string>& cur,
                  std::vector<std::vector<std::string>>& out) {
  if (i == choices.size()) {
    out.push_back(cur);
    return;
  }
  for (const auto& id : choices[i]) {
    if (std::find(cur.begin(), cur.end(), id) != cur.end()) continue;
    cur.push_back(id);
    combinations(choices, i + 1, cur, out);
    cur.pop_back();
  }
}

const model::StreamBinding* binding(const model::Dataset& d, const std::string& sensor) {
  for (const auto& b : d.streams) {
    if (b.sensor_id == sensor) return &b;
  }
  return nullptr;
}

std::string join(const std::vector<std::string>& v, const std::string& sep) {
  std::string out;
  for (std::size_t i = 0; i < v.size(); ++i) out += (i ? sep : "") + v[i];
  return out;
}

std::string human_duration(double s) {
  char b[64];
  if (s < 120) std::snprintf(b, sizeof(b), "%.0f s", s);
  else if (s < 7200) std::snprintf(b, sizeof(b), "%.0f min", s / 60);
  else std::snprintf(b, sizeof(b), "%.1f h", s / 3600);
  return b;
}

// Summary of one stream of a dataset record (count, length) as recorded at import.
struct StreamFacts {
  bool found = false;
  std::string kind;
  std::size_t count = 0;
  std::size_t missing = 0;
  double duration_s = std::nan("");  // NaN: not known
};

StreamFacts facts(const model::Dataset& d, const std::string& stream) {
  StreamFacts f;
  if (!d.metadata.contains("streams")) return f;
  for (const auto& s : d.metadata["streams"]) {
    if (s.value("name", "") != stream) continue;
    f.found = true;
    f.kind = s.value("kind", "");
    f.count = s.value("count", std::size_t{0});
    const Json det = s.value("details", Json::object());
    f.missing = det.value("missing_images", std::size_t{0}) + det.value("missing_scans", std::size_t{0});
    if (det.contains("duration_s") && det["duration_s"].is_number()) {
      f.duration_s = det["duration_s"].get<double>();
    } else if (det.contains("sensor_yaml") && det["sensor_yaml"].contains("rate_hz") && f.count > 1) {
      // Older imports: length from the sample count and the nominal rate.
      const Json& r = det["sensor_yaml"]["rate_hz"];
      const double rate = r.is_number() ? r.get<double>() : std::atof(r.get<std::string>().c_str());
      if (rate > 0) f.duration_s = static_cast<double>(f.count - 1) / rate;
    }
  }
  return f;
}

// Why a recording cannot serve a step ("" when it can). Hard facts only: empty streams, and the data
// requirements tied to existing checks (threshold from the task's acceptance settings, else the default).
std::string unsuitable_reason(const algorithms::AlgorithmInfo& info, const std::vector<std::string>& sensors,
                              const model::Dataset& d, const model::Task* task,
                              const std::function<std::string(const std::string&)>& name) {
  for (std::size_t i = 0; i < sensors.size(); ++i) {
    const auto* b = binding(d, sensors[i]);
    if (!b) return d.name + ": no stream of " + name(sensors[i]);
    const auto f = facts(d, b->stream);
    if (f.found && f.count == 0) {
      return d.name + ": " + name(sensors[i]) + " (" + b->stream + ") has no data" +
             (f.missing ? " (" + std::to_string(f.missing) + " listed files missing)" : "");
    }
  }
  for (const auto& req : info.data_requirements) {
    if (req.sensor_index >= sensors.size()) continue;
    const auto* check = algorithms::find_check(info, req.check_id);
    if (!check || !check->default_threshold.is_number()) continue;
    const double threshold = algorithms::check_limit(info, req.check_id, task, 0);
    const auto* b = binding(d, sensors[req.sensor_index]);
    if (!b) continue;
    const auto f = facts(d, b->stream);
    if (req.measure == algorithms::DataRequirement::Measure::DurationS) {
      if (std::isfinite(f.duration_s) && f.duration_s < threshold) {
        return d.name + ": " + name(sensors[req.sensor_index]) + " has " + human_duration(f.duration_s) + " of data; " +
               info.title + " needs " + human_duration(threshold) + " or more " + req.what + " (check \"" + check->title + "\")";
      }
    } else if (f.found && static_cast<double>(f.count) < threshold) {
      return d.name + ": " + name(sensors[req.sensor_index]) + " has " + std::to_string(f.count) + " samples; " + info.title +
             " needs at least " + std::to_string(static_cast<long long>(threshold)) + " " + req.what + " (check \"" +
             check->title + "\")";
    }
  }
  return "";
}

std::vector<std::string> deferred_slots(const model::Workspace& ws) {
  std::vector<std::string> out;
  if (!ws.settings.contains("workflow") || !ws.settings["workflow"].contains("deferred")) return out;
  for (const auto& s : ws.settings["workflow"]["deferred"]) {
    if (s.is_string()) out.push_back(s.get<std::string>());
  }
  return out;
}

struct Progress {
  StepState state = StepState::NotRun;
  StepAction action = StepAction::RunTask;
  std::string summary;
  std::vector<std::string> details;
  std::string validation_id;
};

StepPhase phase_of(StepState s) {
  switch (s) {
    case StepState::NeedsData: return StepPhase::NeedsData;
    case StepState::WaitingForUpstream: return StepPhase::Waiting;
    case StepState::NoTask:
    case StepState::NotRun: return StepPhase::NotStarted;
    case StepState::Running: return StepPhase::Running;
    case StepState::RunFailed: return StepPhase::RunFailed;
    case StepState::RunCancelled: return StepPhase::Cancelled;
    case StepState::RunOutdated:
    case StepState::ActiveNotValid: return StepPhase::Outdated;
    case StepState::NeedsValidation: return StepPhase::NotValidated;
    case StepState::ValidationFailed: return StepPhase::ValidationFailed;
    case StepState::ReadyToAdopt: return StepPhase::Validated;
    case StepState::Active: return StepPhase::Adopted;
  }
  return StepPhase::NotStarted;
}

}  // namespace

std::string to_string(StepState s) {
  switch (s) {
    case StepState::NeedsData: return "needs_data";
    case StepState::WaitingForUpstream: return "waiting_for_upstream";
    case StepState::NoTask: return "no_task";
    case StepState::NotRun: return "not_run";
    case StepState::Running: return "running";
    case StepState::RunFailed: return "run_failed";
    case StepState::RunCancelled: return "run_cancelled";
    case StepState::RunOutdated: return "run_outdated";
    case StepState::NeedsValidation: return "needs_validation";
    case StepState::ValidationFailed: return "validation_failed";
    case StepState::ReadyToAdopt: return "ready_to_adopt";
    case StepState::Active: return "active";
    case StepState::ActiveNotValid: return "active_not_valid";
  }
  return "unknown";
}

std::string to_string(StepPhase p) {
  switch (p) {
    case StepPhase::NotStarted: return "not_started";
    case StepPhase::NeedsData: return "needs_data";
    case StepPhase::Waiting: return "waiting";
    case StepPhase::Running: return "running";
    case StepPhase::RunFailed: return "run_failed";
    case StepPhase::Cancelled: return "cancelled";
    case StepPhase::NotValidated: return "not_validated";
    case StepPhase::ValidationFailed: return "validation_failed";
    case StepPhase::Validated: return "validated";
    case StepPhase::Adopted: return "adopted";
    case StepPhase::Outdated: return "outdated";
  }
  return "unknown";
}

std::string to_string(StepAction a) {
  switch (a) {
    case StepAction::None: return "none";
    case StepAction::ImportData: return "import_data";
    case StepAction::DoUpstream: return "do_upstream";
    case StepAction::CreateTask: return "create_task";
    case StepAction::RunTask: return "run_task";
    case StepAction::ReviewRun: return "review_run";
    case StepAction::Validate: return "validate";
    case StepAction::ReviewValidation: return "review_validation";
    case StepAction::Adopt: return "adopt";
    case StepAction::Rerun: return "rerun";
    case StepAction::Revalidate: return "revalidate";
    case StepAction::CheckData: return "check_data";
  }
  return "unknown";
}

namespace {
// A run that passed its checks and is not adopted.
std::string ready_label(const std::string& caution, bool method_known) {
  if (!method_known) return std::string("Checks passed — can be adopted as a candidate (") + kMethodNotKnown + ")";
  return caution.empty() ? "Validated — ready to adopt" : "Checks passed — can be adopted as a candidate (accuracy not formally accepted)";
}
}  // namespace

SlotLabel describe_slot(Engine& engine, const SlotStatus& slot) {
  SlotLabel l;
  const auto standing = result_standing(engine, slot.run, &slot.validation);
  l.caution = standing.caution;
  if (slot.reasons.empty()) {
    l.phase = StepPhase::Adopted;
    l.label = !standing.method_known ? std::string("Adopted as candidate — ") + kMethodNotKnown
              : l.caution.empty()    ? "Adopted"
                                     : "Adopted as candidate — accuracy not formally accepted";
    return l;
  }
  l.phase = StepPhase::Outdated;
  auto has = [&](SlotIssue i) { return std::find(slot.issues.begin(), slot.issues.end(), i) != slot.issues.end(); };
  if (has(SlotIssue::Changed)) l.label = "Not valid — a sealed record has been changed";
  else if (has(SlotIssue::BlockedByUpstream)) l.label = "Outdated — an earlier step is not valid";
  else if (has(SlotIssue::DatasetMissing) || has(SlotIssue::DatasetChanged)) l.label = "Outdated — data changed or missing";
  else if (has(SlotIssue::StaleUpstream)) l.label = "Outdated — upstream result changed";
  else if (has(SlotIssue::NotReevaluated) || has(SlotIssue::FailedReevaluation)) l.label = "Outdated — acceptance settings changed";
  else l.label = "Outdated — records unreadable";
  return l;
}

std::string outcome_text(Engine& engine, const model::Validation& v) {
  const std::string o = model::to_string(v.outcome);
  if (v.outcome != model::Outcome::Passed) return o;
  auto run = engine.store().run(v.run_id);
  if (!run.ok()) return o;
  const auto standing = result_standing(engine, run.value(), &v);
  if (!standing.method_known) return o + " — candidate result: " + kMethodNotKnown;
  return standing.caution.empty() ? o : o + " — " + kCheckedNotAccepted;
}

RunListRecords read_run_list_records(Engine& engine) { return {engine.active_slots(false), engine.store().validations()}; }

SlotLabel describe_run(Engine& engine, const model::Run& run) { return describe_run(engine, run, read_run_list_records(engine)); }

SlotLabel describe_run(Engine& engine, const model::Run& run, const RunListRecords& records) {
  for (const auto& s : records.active) {
    if (s.active.run_id == run.id) return describe_slot(engine, s);
  }
  SlotLabel l;
  const auto& validations = records.validations;  // the judgements point into it
  const auto standing = result_standing(engine, run, judgement_of(validations, run));
  l.caution = standing.caution;
  switch (run.status) {
    case model::RunStatus::Pending:
    case model::RunStatus::Running: return {StepPhase::Running, "Running", l.caution};
    case model::RunStatus::Cancelled: return {StepPhase::Cancelled, "Run cancelled", l.caution};
    case model::RunStatus::Aborted: return {StepPhase::Cancelled, "Run aborted", l.caution};
    case model::RunStatus::Failed:
    case model::RunStatus::NotConverged: return {StepPhase::RunFailed, "Run failed", l.caution};
    case model::RunStatus::Succeeded: break;
  }
  const auto issues = engine.run_issues(run, false);
  if (std::find(issues.begin(), issues.end(), SlotIssue::StaleUpstream) != issues.end()) {
    return {StepPhase::Outdated, "Outdated — upstream result changed", l.caution};
  }
  auto task = engine.store().task(run.task_id);
  const auto* acc = judgement_of(validations, run, model::ValidationMode::Acceptance,
                                 task.ok() ? std::optional<int>(task.value().acceptance.revision) : std::nullopt);
  if (!acc) {
    return {StepPhase::NotValidated, "Not validated", l.caution};
  }
  if (acc->outcome == model::Outcome::Passed) {
    return {StepPhase::Validated, ready_label(l.caution, standing.method_known), l.caution};
  }
  return {StepPhase::ValidationFailed, acc->outcome == model::Outcome::Inconclusive ? "Validation inconclusive" : "Validation failed",
          l.caution};
}

Status set_deferred(Engine& engine, const std::string& slot_key, bool deferred) {
  auto ws = engine.store().workspace();
  auto list = deferred_slots(ws);
  list.erase(std::remove(list.begin(), list.end(), slot_key), list.end());
  if (deferred) list.push_back(slot_key);
  if (!ws.settings.is_object()) ws.settings = Json::object();
  ws.settings["workflow"]["deferred"] = list;
  return engine.store().save_workspace(ws);
}

WorkflowPlan plan_workflow(Engine& engine, bool verify_datasets) {
  auto& st = engine.store();
  const auto ws = st.workspace();
  const auto datasets = st.datasets();
  const auto tasks = st.tasks();
  const auto runs = st.runs();  // oldest first
  const auto validations = st.validations();
  const auto slots = engine.active_slots(verify_datasets);
  const auto deferred = deferred_slots(ws);

  std::map<std::string, const SlotStatus*> active;
  for (const auto& s : slots) active[s.slot_key] = &s;
  std::map<std::string, std::size_t> sensor_order;
  std::map<std::string, std::string> sensor_names;
  for (std::size_t i = 0; i < ws.sensors.size(); ++i) {
    sensor_order[ws.sensors[i].id] = i;
    sensor_names[ws.sensors[i].id] = ws.sensors[i].name;
  }
  auto name = [&](const std::string& id) { return sensor_names.count(id) ? sensor_names[id] : id; };
  auto names = [&](const std::vector<std::string>& ids) {
    std::vector<std::string> n;
    for (const auto& id : ids) n.push_back(name(id));
    return join(n, " + ");
  };
  std::map<std::string, std::vector<const model::Task*>> tasks_by_slot;
  for (const auto& t : tasks) tasks_by_slot[model::slot_key(t.kind, t.sensors)].push_back(&t);
  auto valid_active = [&](const std::string& key) {
    const auto it = active.find(key);
    return it != active.end() && it->second->reasons.empty();
  };
  auto find_task = [&](const std::string& id) -> const model::Task* {
    for (const auto& t : tasks) {
      if (t.id == id) return &t;
    }
    return nullptr;
  };
  auto dataset_name = [&](const std::string& id) {
    for (const auto& d : datasets) {
      if (d.id == id) return d.name;
    }
    return id;
  };

  // One algorithm per kind (its default, which a task gets that names only the kind), in registry order.
  std::vector<std::shared_ptr<algorithms::Algorithm>> primary;
  std::map<std::string, std::string> kind_titles;
  for (const auto& a : engine.registry().algorithms()) {
    if (kind_titles.count(a->info().kind)) continue;
    const auto def = engine.registry().default_for(a->info().kind);
    primary.push_back(def ? def : a);
    kind_titles[a->info().kind] = primary.back()->info().title;
  }

  WorkflowPlan plan;
  struct Candidate {
    WorkflowStep step;
    std::size_t kind_index = 0;
    const algorithms::AlgorithmInfo* info = nullptr;
    std::vector<std::pair<std::string, std::string>> inputs;  // input name, upstream slot key
    std::vector<std::string> bound;                            // datasets binding all the step's sensors
  };
  std::vector<Candidate> cands;
  std::set<std::string> keys;
  for (std::size_t k = 0; k < primary.size(); ++k) {
    const auto& info = primary[k]->info();
    const bool covered = !info.covered_by_kind.empty() && kind_titles.count(info.covered_by_kind);
    std::vector<std::vector<std::string>> choices;
    for (const auto& spec : info.sensors) {
      std::vector<std::string> ids;
      for (const auto& s : ws.sensors) {
        if (s.role == spec.role) ids.push_back(s.id);
      }
      choices.push_back(ids);
    }
    std::vector<std::vector<std::string>> combos;
    std::vector<std::string> cur;
    if (!info.sensors.empty()) combinations(choices, 0, cur, combos);
    for (const auto& combo : combos) {
      const std::string key = model::slot_key(info.kind, combo);
      const bool has_records = tasks_by_slot.count(key) || active.count(key);
      std::vector<std::string> bound;
      for (const auto& d : datasets) {
        if (std::all_of(combo.begin(), combo.end(), [&](const std::string& id) { return binding(d, id) != nullptr; })) {
          bound.push_back(d.id);
        }
      }
      bool include = true;
      if (covered) include = has_records;
      else if (info.sensors.size() > 1) include = !bound.empty() || has_records || combos.size() == 1;
      if (!include) {
        if (!covered) plan.notes.push_back(info.title + " for " + names(combo) + ": no dataset has streams of all these "
                                           "sensors; import one to add this step.");
        continue;
      }
      Candidate c;
      c.kind_index = k;
      c.info = &info;
      c.bound = bound;
      c.step.slot_key = key;
      c.step.kind = info.kind;
      c.step.algorithm_id = info.id;
      c.step.title = info.title;
      c.step.sensors = combo;
      c.step.caution = info.caution;
      c.step.recording = info.recording;
      c.step.suggested = !covered;
      for (const auto& in : info.inputs) {
        if (!in.required || in.sensor_index >= combo.size()) continue;
        c.inputs.emplace_back(in.name, model::slot_key(in.kind, {combo[in.sensor_index]}));
        c.step.upstream.push_back(c.inputs.back().second);
      }
      keys.insert(key);
      cands.push_back(std::move(c));
    }
  }
  // Tasks of kinds no algorithm in this build provides (kept visible, never suggested).
  for (const auto& [key, ts] : tasks_by_slot) {
    if (keys.count(key)) continue;
    Candidate c;
    c.kind_index = primary.size();
    c.step.slot_key = key;
    c.step.kind = ts.front()->kind;
    c.step.algorithm_id = ts.front()->algorithm_id;
    c.step.title = ts.front()->kind + " (no algorithm in this build)";
    c.step.sensors = ts.front()->sensors;
    c.step.suggested = false;
    keys.insert(key);
    cands.push_back(std::move(c));
  }

  // Stages from the dependency graph (inputs are declared acyclic; depth is bounded anyway).
  std::map<std::string, std::size_t> index;
  for (std::size_t i = 0; i < cands.size(); ++i) index[cands[i].step.slot_key] = i;
  std::function<int(std::size_t, int)> stage = [&](std::size_t i, int depth) -> int {
    int s = 0;
    if (depth > 16) return s;
    for (const auto& up : cands[i].step.upstream) {
      const auto it = index.find(up);
      s = std::max(s, 1 + (it == index.end() ? 0 : stage(it->second, depth + 1)));
    }
    return s;
  };
  for (std::size_t i = 0; i < cands.size(); ++i) cands[i].step.stage = stage(i, 0);
  auto order_of = [&](const std::vector<std::string>& ids) {
    std::vector<std::size_t> o;
    for (const auto& id : ids) o.push_back(sensor_order.count(id) ? sensor_order[id] : 999);
    return o;
  };
  std::stable_sort(cands.begin(), cands.end(), [&](const Candidate& a, const Candidate& b) {
    if (a.step.stage != b.step.stage) return a.step.stage < b.step.stage;
    if (a.step.sensors.size() != b.step.sensors.size()) return a.step.sensors.size() < b.step.sensors.size();
    if (a.kind_index != b.kind_index) return a.kind_index < b.kind_index;
    return order_of(a.step.sensors) < order_of(b.step.sensors);
  });

  // The acceptance validation of a run that counts under its task's present settings, if any.
  auto acceptance_of = [&](const model::Run& run, const model::Task* task) {
    return judgement_of(validations, run, model::ValidationMode::Acceptance,
                        task ? std::optional<int>(task->acceptance.revision) : std::nullopt);
  };
  // Progress of a run that is not (yet) the Active one.
  auto progress = [&](const model::Run& run, const model::Task* task) {
    Progress p;
    if (run.status == model::RunStatus::Pending || run.status == model::RunStatus::Running) {
      p.state = StepState::Running;
      p.action = StepAction::None;
      p.summary = "A run is in progress.";
      return p;
    }
    if (run.status == model::RunStatus::Cancelled || run.status == model::RunStatus::Aborted) {
      p.state = StepState::RunCancelled;
      p.action = StepAction::Rerun;
      p.summary = run.status == model::RunStatus::Cancelled ? "The last run was cancelled; run it again when ready."
                                                            : "The last run was interrupted (aborted); run it again.";
      return p;
    }
    if (run.status != model::RunStatus::Succeeded) {
      p.state = StepState::RunFailed;
      p.action = StepAction::ReviewRun;
      p.summary = "The last run " + std::string(run.status == model::RunStatus::NotConverged ? "did not converge" : "failed") +
                  ": " + run.message;
      return p;
    }
    std::vector<std::string> reasons;
    const auto issues = engine.run_issues(run, verify_datasets, &reasons);
    if (std::find(issues.begin(), issues.end(), SlotIssue::StaleUpstream) != issues.end()) {
      p.state = StepState::RunOutdated;
      p.action = StepAction::Rerun;
      p.summary = "The last run used an upstream result that is no longer Active; run it again.";
      p.details = reasons;
      return p;
    }
    std::size_t exploratory = 0;
    for (const auto& v : validations) exploratory += v.run_id == run.id && v.mode == model::ValidationMode::Exploratory ? 1 : 0;
    if (exploratory) p.details.push_back(std::to_string(exploratory) + " exploratory validation(s); they cannot be adopted.");
    const auto* acc = acceptance_of(run, task);
    if (!acc) {
      p.state = StepState::NeedsValidation;
      p.action = StepAction::Validate;
      p.summary = "The last run succeeded (" + run.message + "); validate it.";
      if (judgement_of(validations, run)) p.details.push_back("Acceptance settings changed since its last validation.");
      return p;
    }
    p.validation_id = acc->id;
    if (acc->outcome == model::Outcome::Passed) {
      p.state = StepState::ReadyToAdopt;
      p.action = StepAction::Adopt;
      p.summary = "The acceptance validation passed; adopt the result to make it Active (you confirm in a dialog).";
      return p;
    }
    p.state = StepState::ValidationFailed;
    p.action = StepAction::ReviewValidation;
    p.summary = "The acceptance validation " +
                std::string(acc->outcome == model::Outcome::Inconclusive ? "was inconclusive" : "failed") +
                ": look at the failed checks, then record better data or adjust the task and run again.";
    for (const auto& c : acc->checks) {
      if (c.enabled && c.check_class != model::CheckClass::Advisory && c.status != model::CheckStatus::Passed) {
        p.details.push_back(c.title + ": " + model::to_string(c.status) + (c.reason.empty() ? "" : " (" + c.reason + ")"));
      }
    }
    return p;
  };
  auto run_label = [](StepState s, const model::Run* run, const model::Validation* acc) -> std::string {
    switch (s) {
      case StepState::NeedsData: return "Needs data";
      case StepState::WaitingForUpstream: return "Waiting for an earlier step";
      case StepState::NoTask: return "Not started — create a task";
      case StepState::NotRun: return "Not started — run the task";
      case StepState::Running: return "Running";
      case StepState::RunFailed: return "Run failed";
      case StepState::RunCancelled: return run && run->status == model::RunStatus::Aborted ? "Run aborted" : "Run cancelled";
      case StepState::RunOutdated: return "Outdated — upstream result changed";
      case StepState::NeedsValidation: return "Not validated";
      case StepState::ValidationFailed:
        return acc && acc->outcome == model::Outcome::Inconclusive ? "Validation inconclusive" : "Validation failed";
      case StepState::ReadyToAdopt: return "Validated — ready to adopt";
      case StepState::Active: return "Adopted";
      case StepState::ActiveNotValid: return "Outdated";
    }
    return "";
  };

  for (auto& c : cands) {
    auto& s = c.step;
    s.deferred = std::find(deferred.begin(), deferred.end(), s.slot_key) != deferred.end();
    const auto ts = tasks_by_slot.count(s.slot_key) ? tasks_by_slot[s.slot_key] : std::vector<const model::Task*>{};
    for (const auto* t : ts) s.tasks.push_back(t->id);
    const model::Run* newest = nullptr;
    std::vector<const model::Run*> slot_runs;
    for (const auto& r : runs) {
      if (model::slot_key(r.kind, r.sensors) != s.slot_key) continue;
      newest = &r;
      slot_runs.push_back(&r);
    }
    const model::Task* task = newest ? find_task(newest->task_id) : (ts.empty() ? nullptr : ts.back());
    if (task) s.task_id = task->id;
    // What the step says is about the result it shows, which a method other than the kind's default may have made.
    auto method_of = [&](const std::string& algorithm_id) {
      const auto a = engine.registry().algorithm(algorithm_id);
      return a && a->info().kind == s.kind ? a : nullptr;
    };
    if (task) {
      if (const auto a = method_of(task->algorithm_id)) c.info = &a->info();
    }
    if (newest) {
      const auto of = result_standing(engine, *newest, judgement_of(validations, *newest));
      if (method_of(newest->algorithm_id) || !of.method_known || !of.inputs_accepted) s.caution = of.caution;
    } else if (const auto a = method_of(task ? task->algorithm_id : "")) {
      s.caution = a->info().caution;
    }
    if (ts.size() > 1) s.details.push_back(std::to_string(ts.size()) + " tasks for this calibration; the newest run decides the state.");

    // Recordings: suitable ones, and the bound ones that cannot serve with the reason.
    std::string task_data_problem;
    for (const auto& id : c.bound) {
      const model::Dataset* d = nullptr;
      for (const auto& x : datasets) {
        if (x.id == id) d = &x;
      }
      const std::string why = c.info && d ? unsuitable_reason(*c.info, s.sensors, *d, task, name) : "";
      if (why.empty()) {
        s.datasets.push_back(id);
      } else {
        s.unsuitable.push_back(why);
        if (task && std::find(task->dataset_ids.begin(), task->dataset_ids.end(), id) != task->dataset_ids.end()) {
          task_data_problem = why;
        }
      }
    }
    if (!task_data_problem.empty()) s.details.push_back("The task's recording is not suitable: " + task_data_problem + ".");

    for (const auto& [input, key] : c.inputs) {
      if (task && task->input_sources.count(input)) continue;  // bound to an external parameter set
      if (!valid_active(key)) s.upstream_missing.push_back(key);
    }
    auto upstream_text = [&] {
      std::vector<std::string> parts;
      for (const auto& key : s.upstream_missing) {
        const auto colon = key.find(':');
        const std::string kind = key.substr(0, colon);
        const std::string title = kind_titles.count(kind) ? kind_titles[kind] : kind;
        parts.push_back(title + " of " + names({key.substr(colon + 1)}));
      }
      return join(parts, ", ");
    };
    // An older run that passed validation and could still be adopted when the newest one failed.
    auto older_adoptable = [&]() -> std::string {
      for (auto it = slot_runs.rbegin(); it != slot_runs.rend(); ++it) {
        const model::Run* r = *it;
        if (r == newest || r->status != model::RunStatus::Succeeded) continue;
        const auto* acc = acceptance_of(*r, find_task(r->task_id));
        if (!acc || acc->outcome != model::Outcome::Passed) continue;
        const auto issues = engine.run_issues(*r, false);
        if (std::find(issues.begin(), issues.end(), SlotIssue::StaleUpstream) != issues.end()) continue;
        if (active.count(s.slot_key) && active[s.slot_key]->active.run_id == r->id) continue;
        return r->id;
      }
      return "";
    };

    if (const auto it = active.find(s.slot_key); it != active.end()) {
      const SlotStatus& a = *it->second;
      const auto label = describe_slot(engine, a);
      s.label = label.label;
      const auto of = result_standing(engine, a.run, &a.validation);
      if (method_of(a.run.algorithm_id) || !of.method_known || !of.inputs_accepted) s.caution = label.caution;
      s.run_id = a.active.run_id;
      s.validation_id = a.active.validation_id;
      if (!a.task_id.empty()) s.task_id = a.task_id;
      s.details.insert(s.details.end(), a.notices.begin(), a.notices.end());
      if (a.reasons.empty()) {
        s.state = StepState::Active;
        s.action = StepAction::None;
        s.summary = "Adopted on " + a.active.at + ".";
        if (newest && newest->id != a.active.run_id) {
          const auto p = progress(*newest, find_task(newest->task_id));
          s.details.push_back("Newer run " + newest->id + ": " + p.summary);
          // A recalibration in progress: continue it (the adopted result stays until the new one is adopted).
          if (p.state == StepState::NeedsValidation || p.state == StepState::ReadyToAdopt || p.state == StepState::Running) {
            s.action = p.action;
            s.run_id = newest->id;
            s.validation_id = p.validation_id;
            s.summary += " A newer run is waiting: " + p.summary;
          }
        }
        continue;
      }
      s.state = StepState::ActiveNotValid;
      auto has = [&](SlotIssue i) { return std::find(a.issues.begin(), a.issues.end(), i) != a.issues.end(); };
      s.summary = (has(SlotIssue::Changed) ? "The adopted result is not valid: " : "The adopted result is outdated: ") +
                  a.reasons.front();
      s.details.insert(s.details.end(), a.reasons.begin(), a.reasons.end());
      if (newest && newest->id != a.active.run_id) {  // a newer attempt exists: continue from it
        const auto p = progress(*newest, find_task(newest->task_id));
        s.action = p.action;
        s.run_id = newest->id;
        s.validation_id = p.validation_id;
        s.details.push_back("Newer run " + newest->id + ": " + p.summary);
      } else if (has(SlotIssue::BlockedByUpstream)) {
        s.action = StepAction::DoUpstream;
      } else if (has(SlotIssue::DatasetMissing) || has(SlotIssue::DatasetChanged)) {
        s.action = StepAction::CheckData;
      } else if (has(SlotIssue::NotReevaluated)) {
        s.action = StepAction::Revalidate;
      } else {
        s.action = StepAction::Rerun;  // stale upstream, failed re-evaluation, unreadable records
      }
      continue;
    }

    if (!s.upstream_missing.empty()) {
      s.state = StepState::WaitingForUpstream;
      s.action = StepAction::DoUpstream;
      s.summary = "Needs the adopted " + upstream_text() + " first.";
      if (newest) s.run_id = newest->id;
      continue;
    }
    if (ts.empty() && !newest) {
      if (s.datasets.empty()) {
        s.state = StepState::NeedsData;
        s.action = StepAction::ImportData;
        if (!s.unsuitable.empty()) {
          s.summary = "No suitable recording yet. " + join(s.unsuitable, "; ") +
                      ". Record data as described under Recording and import it.";
        } else {
          s.summary = s.sensors.size() > 1 ? "No dataset has streams of " + names(s.sensors) + " together; import a recording of them."
                                           : "No dataset has data of " + names(s.sensors) + " yet; import a recording.";
        }
      } else {
        std::vector<std::string> dn;
        for (const auto& id : s.datasets) dn.push_back(dataset_name(id));
        s.state = StepState::NoTask;
        s.action = StepAction::CreateTask;
        s.summary = "Suitable data is available (" + join(dn, ", ") + "); create a task.";
      }
      continue;
    }
    if (!newest) {
      s.state = StepState::NotRun;
      s.action = StepAction::RunTask;
      s.summary = "Task \"" + task->name + "\" is ready; run it.";
      continue;
    }
    const auto p = progress(*newest, task);
    s.state = p.state;
    s.action = p.action;
    s.summary = p.summary;
    s.run_id = newest->id;
    s.validation_id = p.validation_id;
    s.details.insert(s.details.end(), p.details.begin(), p.details.end());
    if (s.state == StepState::RunFailed || s.state == StepState::ValidationFailed) {
      if (!task_data_problem.empty()) {  // the way out is other data, not another look at the same result
        s.action = StepAction::ImportData;
        s.summary += " The task's recording is not suitable; import a better one.";
      }
      if (const auto older = older_adoptable(); !older.empty()) {
        s.details.push_back("Run " + older + " passed its acceptance validation earlier and can still be adopted (History).");
      }
      s.details.push_back("Ways forward: record and import better data, adjust the task and run again, or set this step to "
                          "\"not now\" to continue with the other steps.");
    }
  }

  for (auto& c : cands) plan.steps.push_back(std::move(c.step));
  // Labels: the user-facing state of every step (waiting steps name the steps they wait for).
  for (auto& s : plan.steps) {
    s.phase = phase_of(s.state);
    if (!s.label.empty()) continue;  // adopted slots: describe_slot
    const model::Run* run = nullptr;
    for (const auto& r : runs) {
      if (r.id == s.run_id) run = &r;
    }
    const model::Validation* acc = nullptr;
    for (const auto& v : validations) {
      if (v.id == s.validation_id) acc = &v;
    }
    s.label = run_label(s.state, run, acc);
    if (s.state == StepState::ReadyToAdopt) s.label = ready_label(s.caution, !run || result_standing(engine, *run, acc).method_known);
    if (s.state == StepState::NeedsData && !s.unsuitable.empty()) s.label = "Needs suitable data";
    if (s.state == StepState::WaitingForUpstream) {
      std::vector<std::string> nums;
      for (const auto& u : s.upstream_missing) {
        for (std::size_t k = 0; k < plan.steps.size(); ++k) {
          if (plan.steps[k].slot_key == u) nums.push_back(std::to_string(k + 1));
        }
      }
      if (!nums.empty()) s.label = "Waiting for step " + join(nums, ", ");
    }
  }

  // Next step: started work, then new work with data, then failed steps, then steps needing data.
  auto in_progress = [](const WorkflowStep& s) {
    switch (s.state) {
      case StepState::Running:
      case StepState::NotRun:
      case StepState::RunCancelled:
      case StepState::RunOutdated:
      case StepState::NeedsValidation:
      case StepState::ReadyToAdopt:
      case StepState::ActiveNotValid: return true;
      case StepState::Active: return s.action != StepAction::None;  // recalibration in progress
      default: return false;
    }
  };
  const std::vector<std::function<bool(const WorkflowStep&)>> passes = {
      in_progress, [](const WorkflowStep& s) { return s.state == StepState::NoTask; },
      [](const WorkflowStep& s) { return s.state == StepState::RunFailed || s.state == StepState::ValidationFailed; },
      [](const WorkflowStep& s) { return s.state == StepState::NeedsData; }};
  for (const auto& pass : passes) {
    for (std::size_t i = 0; i < plan.steps.size() && plan.next < 0; ++i) {
      const auto& s = plan.steps[i];
      const bool doable = s.action != StepAction::None || s.state == StepState::Running;
      if (s.suggested && !s.deferred && doable && pass(s)) plan.next = static_cast<int>(i);
    }
  }
  const auto n_deferred = std::count_if(plan.steps.begin(), plan.steps.end(), [](const WorkflowStep& s) { return s.deferred; });
  if (n_deferred > 0) {
    plan.notes.push_back(std::to_string(n_deferred) + " step(s) set to \"not now\": shown with their state, skipped when "
                         "choosing the next step.");
  }

  std::set<model::SensorRole> roles;
  for (const auto& a : engine.registry().algorithms()) {
    for (const auto& spec : a->info().sensors) roles.insert(spec.role);
  }
  for (const auto& sensor : ws.sensors) {
    SensorOverview o;
    o.id = sensor.id;
    o.name = sensor.name;
    o.role = sensor.role;
    o.model = sensor.model;
    o.calibratable = roles.count(sensor.role) > 0;
    for (const auto& d : datasets) {
      for (const auto& b : d.streams) o.streams += b.sensor_id == sensor.id ? 1 : 0;
    }
    for (const auto& s : plan.steps) {
      if (!s.suggested || std::find(s.sensors.begin(), s.sensors.end(), sensor.id) == s.sensors.end()) continue;
      ++o.steps;
      if (s.state == StepState::Active) ++o.active;
    }
    if (!o.calibratable) {
      plan.notes.push_back(sensor.name + " (" + model::to_string(sensor.role) + "): no calibration for this sensor type in this build.");
    }
    plan.sensors.push_back(o);
  }
  if (ws.sensors.empty()) plan.notes.insert(plan.notes.begin(), "Add the rig's sensors first (Sensors & datasets).");
  // Records the workspace holds but this build could not read are missing from everything above, so
  // the plan says so rather than letting a step look simply absent (KI-9). The lists this plan was
  // built from were all read above, so the store's account of them is current.
  for (const auto& why : engine.store().unreadable_records()) {
    plan.notes.insert(plan.notes.begin(), "A record in this workspace could not be read, so it is missing from the "
                                          "steps above: " + why);
  }
  return plan;
}

TaskSpec suggest_task(Engine& engine, const WorkflowStep& step) {
  TaskSpec spec;
  spec.kind = step.kind;
  spec.algorithm_id = step.algorithm_id;
  spec.sensors = step.sensors;
  // Recording: a suitable one that no task of another calibration kind uses (e.g. camera-IMU takes the IMU
  // recording, not the camera-calibration one that also holds IMU data); else the first suitable one.
  const auto all_tasks = engine.store().tasks();
  for (const auto& id : step.datasets) {
    const bool used_elsewhere = std::any_of(all_tasks.begin(), all_tasks.end(), [&](const model::Task& t) {
      return t.kind != step.kind && std::find(t.dataset_ids.begin(), t.dataset_ids.end(), id) != t.dataset_ids.end();
    });
    if (!used_elsewhere) {
      spec.dataset_ids = {id};
      break;
    }
  }
  if (spec.dataset_ids.empty() && !step.datasets.empty()) spec.dataset_ids = {step.datasets.front()};
  std::vector<std::string> names;
  for (const auto& id : step.sensors) {
    auto s = engine.find_sensor(id);
    names.push_back(s.ok() ? s.value().name : id);
  }
  std::string kind = step.kind;
  std::replace(kind.begin(), kind.end(), '_', ' ');
  spec.name = join(names, " + ") + " " + kind;
  auto algo = engine.registry().algorithm(step.algorithm_id);
  const bool wants_target = algo && std::any_of(algo->info().settings.begin(), algo->info().settings.end(),
                                                [](const algorithms::SettingSpec& s) { return s.key == "target"; });
  if (!wants_target) return spec;
  const model::Task* best = nullptr;
  int best_score = 0;
  const auto tasks = engine.store().tasks();
  for (const auto& t : tasks) {
    if (!t.settings.contains("target") || t.settings["target"].is_null()) continue;
    auto shares = [](const std::vector<std::string>& a, const std::vector<std::string>& b) {
      return std::any_of(a.begin(), a.end(), [&](const std::string& x) { return std::find(b.begin(), b.end(), x) != b.end(); });
    };
    const int score = (shares(t.dataset_ids, spec.dataset_ids) ? 2 : 0) + (shares(t.sensors, spec.sensors) ? 1 : 0);
    if (score > 0 && score >= best_score) {
      best = &t;
      best_score = score;
    }
  }
  if (best) spec.settings["target"] = targets::as_stated(best->settings["target"]);
  return spec;
}

model::Json to_json(const WorkflowPlan& plan) {
  Json j = {{"next", plan.next}, {"notes", plan.notes}, {"sensors", Json::array()}, {"steps", Json::array()}};
  for (const auto& s : plan.sensors) {
    j["sensors"].push_back({{"id", s.id}, {"name", s.name}, {"role", model::to_string(s.role)}, {"model", s.model},
                            {"streams", s.streams}, {"steps", s.steps}, {"active", s.active}, {"calibratable", s.calibratable}});
  }
  for (const auto& s : plan.steps) {
    j["steps"].push_back({{"slot_key", s.slot_key}, {"kind", s.kind}, {"algorithm_id", s.algorithm_id}, {"title", s.title},
                          {"sensors", s.sensors}, {"stage", s.stage}, {"upstream", s.upstream},
                          {"upstream_missing", s.upstream_missing}, {"datasets", s.datasets}, {"unsuitable", s.unsuitable},
                          {"tasks", s.tasks}, {"task_id", s.task_id}, {"run_id", s.run_id}, {"validation_id", s.validation_id},
                          {"state", to_string(s.state)}, {"phase", to_string(s.phase)}, {"label", s.label},
                          {"action", to_string(s.action)}, {"summary", s.summary}, {"details", s.details},
                          {"caution", s.caution}, {"recording", s.recording}, {"suggested", s.suggested},
                          {"deferred", s.deferred}});
  }
  return j;
}

}  // namespace mscal::engine
