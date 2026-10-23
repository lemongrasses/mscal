#include "mscal/engine/workflow.hpp"

#include <algorithm>
#include <functional>
#include <map>
#include <set>

#include "mscal/engine/engine.hpp"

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

bool binds(const model::Dataset& d, const std::string& sensor) {
  return std::any_of(d.streams.begin(), d.streams.end(), [&](const model::StreamBinding& b) { return b.sensor_id == sensor; });
}

std::string join(const std::vector<std::string>& v, const std::string& sep) {
  std::string out;
  for (std::size_t i = 0; i < v.size(); ++i) out += (i ? sep : "") + v[i];
  return out;
}

struct Progress {
  StepState state = StepState::NotRun;
  StepAction action = StepAction::RunTask;
  std::string summary;
  std::vector<std::string> details;
  std::string validation_id;
};

}  // namespace

std::string to_string(StepState s) {
  switch (s) {
    case StepState::NeedsData: return "needs_data";
    case StepState::WaitingForUpstream: return "waiting_for_upstream";
    case StepState::NoTask: return "no_task";
    case StepState::NotRun: return "not_run";
    case StepState::Running: return "running";
    case StepState::RunFailed: return "run_failed";
    case StepState::RunOutdated: return "run_outdated";
    case StepState::NeedsValidation: return "needs_validation";
    case StepState::ValidationFailed: return "validation_failed";
    case StepState::ReadyToAdopt: return "ready_to_adopt";
    case StepState::Active: return "active";
    case StepState::ActiveNotValid: return "active_not_valid";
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

WorkflowPlan plan_workflow(Engine& engine, bool verify_datasets) {
  auto& st = engine.store();
  const auto ws = st.workspace();
  const auto datasets = st.datasets();
  const auto tasks = st.tasks();
  const auto runs = st.runs();  // oldest first
  const auto validations = st.validations();
  const auto slots = engine.active_slots(verify_datasets);

  std::map<std::string, const SlotStatus*> active;
  for (const auto& s : slots) active[s.slot_key] = &s;
  std::map<std::string, std::size_t> sensor_order;
  std::map<std::string, std::string> sensor_names;
  for (std::size_t i = 0; i < ws.sensors.size(); ++i) {
    sensor_order[ws.sensors[i].id] = i;
    sensor_names[ws.sensors[i].id] = ws.sensors[i].name;
  }
  auto names = [&](const std::vector<std::string>& ids) {
    std::vector<std::string> n;
    for (const auto& id : ids) n.push_back(sensor_names.count(id) ? sensor_names[id] : id);
    return join(n, " + ");
  };
  std::map<std::string, std::vector<const model::Task*>> tasks_by_slot;
  for (const auto& t : tasks) tasks_by_slot[model::slot_key(t.kind, t.sensors)].push_back(&t);
  auto valid_active = [&](const std::string& key) {
    const auto it = active.find(key);
    return it != active.end() && it->second->reasons.empty();
  };

  // One algorithm per kind (the first registered), in registry order.
  std::vector<std::shared_ptr<algorithms::Algorithm>> primary;
  std::map<std::string, std::string> kind_titles;
  for (const auto& a : engine.registry().algorithms()) {
    if (kind_titles.emplace(a->info().kind, a->info().title).second) primary.push_back(a);
  }

  WorkflowPlan plan;
  struct Candidate {
    WorkflowStep step;
    std::size_t kind_index = 0;
    std::vector<std::pair<std::string, std::string>> inputs;  // input name, upstream slot key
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
      std::vector<std::string> data;
      for (const auto& d : datasets) {
        if (std::all_of(combo.begin(), combo.end(), [&](const std::string& id) { return binds(d, id); })) data.push_back(d.id);
      }
      bool include = true;
      if (covered) include = has_records;
      else if (info.sensors.size() > 1) include = !data.empty() || has_records || combos.size() == 1;
      if (!include) {
        if (!covered) plan.notes.push_back(info.title + " for " + names(combo) + ": no dataset has streams of all these "
                                           "sensors; import one to add this step.");
        continue;
      }
      Candidate c;
      c.kind_index = k;
      c.step.slot_key = key;
      c.step.kind = info.kind;
      c.step.algorithm_id = info.id;
      c.step.title = info.title;
      c.step.sensors = combo;
      c.step.datasets = data;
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

  // Progress of a run that is not (yet) the Active one.
  auto progress = [&](const model::Run& run, const model::Task* task) {
    Progress p;
    if (run.status == model::RunStatus::Pending || run.status == model::RunStatus::Running) {
      p.state = StepState::Running;
      p.action = StepAction::None;
      p.summary = "A run is in progress.";
      return p;
    }
    if (run.status != model::RunStatus::Succeeded) {
      p.state = StepState::RunFailed;
      p.action = StepAction::ReviewRun;
      p.summary = "The last run ended " + model::to_string(run.status) + ": " + run.message;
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
    const model::Validation* acc = nullptr;
    std::size_t exploratory = 0;
    for (const auto& v : validations) {
      if (v.run_id != run.id) continue;
      if (v.mode == model::ValidationMode::Acceptance) acc = &v;
      else ++exploratory;
    }
    if (exploratory) p.details.push_back(std::to_string(exploratory) + " exploratory validation(s); they cannot be adopted.");
    const int revision = task ? task->acceptance.revision : 0;
    if (!acc || (task && acc->acceptance_revision != revision)) {
      p.state = StepState::NeedsValidation;
      p.action = StepAction::Validate;
      p.summary = "The last run succeeded (" + run.message + "); validate it.";
      if (acc) p.details.push_back("Acceptance settings changed since its last validation.");
      return p;
    }
    p.validation_id = acc->id;
    if (acc->outcome == model::Outcome::Passed) {
      p.state = StepState::ReadyToAdopt;
      p.action = StepAction::Adopt;
      p.summary = "The acceptance validation passed; adopt the result to make it Active.";
      return p;
    }
    p.state = StepState::ValidationFailed;
    p.action = StepAction::ReviewValidation;
    p.summary = "The acceptance validation did not pass (" + model::to_string(acc->outcome) +
                "); review the checks (better data or settings may be needed).";
    for (const auto& c : acc->checks) {
      if (c.enabled && c.check_class != model::CheckClass::Advisory && c.status != model::CheckStatus::Passed) {
        p.details.push_back(c.title + ": " + model::to_string(c.status) + (c.reason.empty() ? "" : " (" + c.reason + ")"));
      }
    }
    return p;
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

  for (auto& c : cands) {
    auto& s = c.step;
    const auto ts = tasks_by_slot.count(s.slot_key) ? tasks_by_slot[s.slot_key] : std::vector<const model::Task*>{};
    for (const auto* t : ts) s.tasks.push_back(t->id);
    const model::Run* newest = nullptr;
    for (const auto& r : runs) {
      if (model::slot_key(r.kind, r.sensors) == s.slot_key) newest = &r;
    }
    const model::Task* task = newest ? find_task(newest->task_id) : (ts.empty() ? nullptr : ts.back());
    if (task) s.task_id = task->id;
    if (ts.size() > 1) s.details.push_back(std::to_string(ts.size()) + " tasks for this calibration; the newest run decides the state.");
    for (const auto& [name, key] : c.inputs) {
      if (task && task->input_sources.count(name)) continue;  // bound to an external parameter set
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

    if (const auto it = active.find(s.slot_key); it != active.end()) {
      const SlotStatus& a = *it->second;
      s.run_id = a.active.run_id;
      s.validation_id = a.active.validation_id;
      if (!a.task_id.empty()) s.task_id = a.task_id;
      if (a.reasons.empty()) {
        s.state = StepState::Active;
        s.action = StepAction::None;
        s.summary = "Active since " + a.active.at + ".";
        if (newest && newest->id != a.active.run_id) {
          const auto p = progress(*newest, find_task(newest->task_id));
          s.details.push_back("Newer run " + newest->id + ": " + p.summary);
        }
        continue;
      }
      s.state = StepState::ActiveNotValid;
      s.summary = "The Active result is not valid: " + a.reasons.front();
      s.details.insert(s.details.end(), a.reasons.begin(), a.reasons.end());
      auto has = [&](SlotIssue i) { return std::find(a.issues.begin(), a.issues.end(), i) != a.issues.end(); };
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
      s.summary = "Needs the Active " + upstream_text() + " first.";
      if (newest) s.run_id = newest->id;
      continue;
    }
    if (ts.empty()) {
      if (s.datasets.empty()) {
        s.state = StepState::NeedsData;
        s.action = StepAction::ImportData;
        s.summary = s.sensors.size() > 1 ? "No dataset has streams of " + names(s.sensors) + " together; import a recording of them."
                                         : "No dataset has data of " + names(s.sensors) + " yet; import a recording.";
      } else {
        std::vector<std::string> dn;
        for (const auto& id : s.datasets) dn.push_back(dataset_name(id));
        s.state = StepState::NoTask;
        s.action = StepAction::CreateTask;
        s.summary = "Data is available (" + join(dn, ", ") + "); create a task.";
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
  }

  for (auto& c : cands) plan.steps.push_back(std::move(c.step));
  // Next: finish what was started (in plan order), then start a step with data, then ask for data.
  auto started = [](const WorkflowStep& s) {
    return s.state != StepState::Active && s.state != StepState::WaitingForUpstream && s.state != StepState::NeedsData &&
           s.state != StepState::NoTask;
  };
  const std::vector<std::function<bool(const WorkflowStep&)>> passes = {
      started, [](const WorkflowStep& s) { return s.state == StepState::NoTask; },
      [](const WorkflowStep& s) { return s.state == StepState::NeedsData; }};
  for (const auto& pass : passes) {
    for (std::size_t i = 0; i < plan.steps.size() && plan.next < 0; ++i) {
      if (plan.steps[i].suggested && pass(plan.steps[i])) plan.next = static_cast<int>(i);
    }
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
  return plan;
}

TaskSpec suggest_task(Engine& engine, const WorkflowStep& step) {
  TaskSpec spec;
  spec.kind = step.kind;
  spec.algorithm_id = step.algorithm_id;
  spec.sensors = step.sensors;
  if (!step.datasets.empty()) spec.dataset_ids = {step.datasets.front()};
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
  if (best) spec.settings["target"] = best->settings["target"];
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
                          {"upstream_missing", s.upstream_missing}, {"datasets", s.datasets}, {"tasks", s.tasks},
                          {"task_id", s.task_id}, {"run_id", s.run_id}, {"validation_id", s.validation_id},
                          {"state", to_string(s.state)}, {"action", to_string(s.action)}, {"summary", s.summary},
                          {"details", s.details}, {"caution", s.caution}, {"recording", s.recording},
                          {"suggested", s.suggested}});
  }
  return j;
}

}  // namespace mscal::engine
