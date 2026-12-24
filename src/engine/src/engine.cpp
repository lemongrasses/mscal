#include "mscal/engine/engine.hpp"

#include "mscal/devices/recording_check.hpp"
#include "mscal/engine/workflow.hpp"

#include <algorithm>
#include <cmath>

#include "mscal/core/hash.hpp"
#include "mscal/core/ids.hpp"
#include "mscal/core/time.hpp"
#include "mscal/core/version.hpp"
#include "mscal/data/dataset_reader.hpp"
#include "mscal/targets/target.hpp"
#include "param_formats.hpp"

namespace mscal::engine {
namespace {

using model::RunStatus;

std::string short_reason_stale(const std::string& slot) { return "stale: upstream " + slot + " changed"; }

// Flattens numeric leaves of a JSON object into dotted paths.
void flatten(const Json& j, const std::string& prefix, std::map<std::string, Json>& out) {
  if (j.is_object()) {
    for (auto it = j.begin(); it != j.end(); ++it) flatten(it.value(), prefix.empty() ? it.key() : prefix + "." + it.key(), out);
  } else if (j.is_array() && !j.empty() && j.front().is_number()) {
    for (std::size_t i = 0; i < j.size(); ++i) out[prefix + "[" + std::to_string(i) + "]"] = j[i];
  } else if (j.is_number()) {
    out[prefix] = j;
  }
}

}  // namespace

// ---------------------------------------------------------------- free helpers

Result<DatasetPreview> inspect_dataset(const fs::path& path, const std::string& reader) {
  auto r = data::open_reader(reader, path);
  if (!r.ok()) return r.error();
  DatasetPreview p;
  p.reader = r.value()->reader_id();
  p.root = r.value()->root();
  for (const auto& s : r.value()->streams()) p.streams.push_back({s.name, s.kind, s.count, s.details});
  return p;
}

Result<Json> target_settings_from_kalibr_yaml(const fs::path& path) {
  auto t = targets::load_kalibr_yaml(path);
  if (!t.ok()) return t.error();
  return targets::to_json(t.value());
}

// ---------------------------------------------------------------- RunHandle

algorithms::Progress RunHandle::progress() const {
  std::lock_guard<std::mutex> g(mu_);
  return progress_;
}

Result<model::Run> RunHandle::wait() {
  std::unique_lock<std::mutex> lk(mu_);
  cv_.wait(lk, [&] { return outcome_ != nullptr; });
  return *outcome_;
}

RunHandle::~RunHandle() {
  if (thread_.joinable()) thread_.join();
}

// ---------------------------------------------------------------- Engine

Engine::Engine(std::unique_ptr<store::WorkspaceStore> store)
    : store_(std::move(store)), registry_(&algorithms::Registry::builtin()) {}

Engine::~Engine() {
  std::shared_ptr<RunHandle> h;
  {
    std::lock_guard<std::mutex> g(run_mu_);
    h = current_run_;
  }
  if (h && !h->finished()) {
    h->cancel();
    (void)h->wait();
  }
  if (h && h->thread_.joinable()) h->thread_.join();
}

Result<std::unique_ptr<Engine>> Engine::create_workspace(const fs::path& root, const std::string& name,
                                                         model::WorkspaceKind kind) {
  model::Workspace ws;
  ws.name = name;
  ws.kind = kind;
  auto s = store::WorkspaceStore::create(root, ws);
  if (!s.ok()) return s.error();
  return std::unique_ptr<Engine>(new Engine(std::move(s).value()));
}

Result<std::unique_ptr<Engine>> Engine::open_workspace(const fs::path& root) {
  auto s = store::WorkspaceStore::open(root);
  if (!s.ok()) return s.error();
  return std::unique_ptr<Engine>(new Engine(std::move(s).value()));
}

Result<std::unique_ptr<Engine>> Engine::create_standalone(const std::string& name) {
  const std::string id = new_id("ws");
  return create_workspace(store::WorkspaceStore::default_standalone_dir() / id,
                          name.empty() ? "Standalone " + utc_now_iso8601().substr(0, 16) : name,
                          model::WorkspaceKind::Standalone);
}

// ---- sensors

Result<model::Sensor> Engine::add_sensor(const std::string& name, model::SensorRole role,
                                         const std::string& frame_id, const std::string& model_name) {
  auto ws = store_->workspace();
  for (const auto& s : ws.sensors) {
    if (s.name == name) return make_error("sensor.exists", "a sensor named '" + name + "' already exists");
  }
  model::Sensor s;
  s.id = new_id("snr");
  s.name = name;
  s.role = role;
  s.frame_id = frame_id.empty() ? name : frame_id;
  s.model = model_name;
  ws.sensors.push_back(s);
  MSCAL_TRY(store_->save_workspace(ws));
  return s;
}

Result<model::Sensor> Engine::find_sensor(const std::string& key) const {
  for (const auto& s : store_->workspace().sensors) {
    if (s.id == key || s.name == key) return s;
  }
  return make_error("sensor.not_found", "no sensor '" + key + "'");
}

// ---- datasets

Result<model::Dataset> Engine::import_dataset(const DatasetImport& spec) {
  auto reader = data::open_reader(spec.reader, spec.path);
  if (!reader.ok()) return reader.error();
  const auto& r = *reader.value();
  // A recording made by mscal states whether it finished; an interrupted one is recovered first (its last
  // rows may be cut, and recovering changes the files the fingerprint covers).
  const std::string capture = devices::capture_state(r.root());
  if (devices::recording_in_progress(r.root())) {
    return make_error("dataset.recording", r.root().string() + " is being recorded now: import it when the recording has finished");
  }
  if (capture == "unreadable") {
    return make_error("dataset.capture", r.root().string() + "/capture.json exists but is not a readable mscal manifest: the time base "
                                         "and the recording's state are unknown (see `mscal record check`)");
  }
  if (devices::needs_recovery(r.root())) {
    return make_error("dataset.interrupted", r.root().string() + " is a recording that did not finish (capture.json state \"" + capture +
                                                 "\"): run `mscal record recover " + r.root().string() + "` first");
  }
  model::Dataset d;
  d.id = new_id("dat");
  d.name = spec.name.empty() ? r.root().filename().string() : spec.name;
  d.reader = r.reader_id();
  d.path = r.root().string();
  d.time_base = r.time_base();
  d.created_at = utc_now_iso8601();
  Json streams = Json::array();
  for (const auto& si : r.streams()) {
    streams.push_back({{"name", si.name}, {"kind", si.kind}, {"count", si.count}, {"details", si.details}});
  }
  d.metadata["streams"] = streams;
  if (!capture.empty()) d.metadata["capture_state"] = capture;  // complete | stopped | failed | interrupted
  const auto all = r.streams();
  for (const auto& [stream, sensor_key] : spec.bindings) {
    auto sensor = find_sensor(sensor_key);
    if (!sensor.ok()) return sensor.error();
    const auto found = std::find_if(all.begin(), all.end(), [&](const data::StreamInfo& si) { return si.name == stream; });
    if (found == all.end()) return make_error("dataset.stream", "dataset has no stream '" + stream + "'");
    d.streams.push_back({stream, sensor.value().id, found->kind});
  }
  d.fingerprint = data::compute_fingerprint(r.root(), r.files());
  MSCAL_TRY(store_->add_dataset(d));
  return d;
}

Result<DatasetCheck> Engine::check_dataset(const std::string& dataset_id) {
  auto d = store_->dataset(dataset_id);
  if (!d.ok()) return d.error();
  DatasetCheck c;
  const fs::path p = store_->resolve_dataset_path(d.value());
  c.path_exists = fs::exists(p);
  if (!c.path_exists) return c;
  auto reader = data::open_reader(d.value().reader, p);
  if (!reader.ok()) return c;
  c.current = data::compute_fingerprint(reader.value()->root(), reader.value()->files());
  c.unchanged = c.current.manifest_sha256 == d.value().fingerprint.manifest_sha256;
  return c;
}

Result<std::vector<algorithms::ResolvedDataset>> Engine::resolve(const std::vector<std::string>& ids) {
  std::vector<algorithms::ResolvedDataset> out;
  for (const auto& id : ids) {
    auto d = store_->dataset(id);
    if (!d.ok()) return d.error();
    out.push_back({d.value(), store_->resolve_dataset_path(d.value())});
  }
  return out;
}

// ---- tasks

Result<model::Task> Engine::create_task(const TaskSpec& spec) {
  std::shared_ptr<algorithms::Algorithm> algo;
  if (!spec.algorithm_id.empty()) {
    algo = registry_->algorithm(spec.algorithm_id);
  } else {
    algo = registry_->default_for(spec.kind);
    if (!algo && !registry_->algorithms_for(spec.kind).empty()) {
      return make_error("task.algorithm", "kind '" + spec.kind + "' has several algorithms and no default: name one");
    }
  }
  if (!algo) return make_error("task.algorithm", "no algorithm '" + spec.algorithm_id + "' for kind '" + spec.kind + "'");
  if (!spec.kind.empty() && algo->info().kind != spec.kind) {
    return make_error("task.algorithm", "algorithm " + algo->info().id + " is for kind " + algo->info().kind);
  }
  if (spec.sensors.empty()) return make_error("task.sensors", "a task needs at least one sensor");
  model::Task t;
  t.id = new_id("tsk");
  t.kind = algo->info().kind;
  t.name = spec.name.empty() ? t.kind : spec.name;
  const auto& slots_spec = algo->info().sensors;
  if (!slots_spec.empty() && spec.sensors.size() != slots_spec.size()) {
    return make_error("task.sensors", algo->info().id + " needs " + std::to_string(slots_spec.size()) +
                                          " sensor(s), got " + std::to_string(spec.sensors.size()));
  }
  for (std::size_t i = 0; i < spec.sensors.size(); ++i) {
    auto s = find_sensor(spec.sensors[i]);
    if (!s.ok()) return s.error();
    if (i < slots_spec.size() && s.value().role != slots_spec[i].role) {
      return make_error("task.sensors", "sensor '" + s.value().name + "' is a " + model::to_string(s.value().role) +
                                            "; slot '" + slots_spec[i].name + "' needs a " +
                                            model::to_string(slots_spec[i].role));
    }
    t.sensors.push_back(s.value().id);
  }
  t.algorithm_id = algo->info().id;
  t.settings = algo->info().default_settings();
  for (auto it = spec.settings.begin(); it != spec.settings.end(); ++it) t.settings[it.key()] = it.value();
  for (const auto& id : spec.dataset_ids) {
    auto d = store_->dataset(id);
    if (!d.ok()) return d.error();
  }
  t.dataset_ids = spec.dataset_ids;
  t.validation_data = spec.validation_data;
  for (const auto& [input, set] : spec.input_sources) {
    auto id = check_input_source(*algo, t.sensors, input, set);
    if (!id.ok()) return id.error();
    t.input_sources[input] = id.value();
  }
  for (const auto& c : algo->info().checks) {
    if (!c.default_threshold.is_null()) t.acceptance.thresholds[c.id] = c.default_threshold;
    if (c.check_class != model::CheckClass::Optional) continue;
    const auto& asked = spec.enabled_optional_checks;
    if (asked ? std::find(asked->begin(), asked->end(), c.id) != asked->end() : c.enabled_by_default) {
      t.acceptance.enabled_optional_checks.push_back(c.id);
    }
  }
  for (auto it = spec.thresholds.begin(); it != spec.thresholds.end(); ++it) t.acceptance.thresholds[it.key()] = it.value();
  t.acceptance.applied_at = t.created_at = t.updated_at = utc_now_iso8601();
  MSCAL_TRY(algo->check_settings(t.settings));
  MSCAL_TRY(store_->save_task(t));
  return t;
}

// ---- external parameter sets

const std::vector<std::string>& parameter_formats() { return detail::parameter_formats(); }

// Sensor roles of a kind's subject sensors (as the algorithms of that kind declare them).
const std::map<std::string, std::vector<model::SensorRole>>& parameter_kinds() {
  static const std::map<std::string, std::vector<model::SensorRole>> kinds = {
      {"camera_intrinsics", {model::SensorRole::Camera}},
      {"camera_imu", {model::SensorRole::Camera, model::SensorRole::Imu}},
      {"lidar_camera", {model::SensorRole::Camera, model::SensorRole::Lidar}},
      {"lidar_imu", {model::SensorRole::Lidar, model::SensorRole::Imu}},
      {"imu_noise", {model::SensorRole::Imu}}};
  return kinds;
}

namespace {

Result<std::string> file_sha256(const fs::path& p) {
  auto text = read_file(p);
  if (!text.ok()) return text.error();
  return sha256_hex(text.value());
}

}  // namespace

Result<model::ExternalParameterSet> Engine::import_parameters(const ParameterImport& spec) {
  const auto& kinds = parameter_kinds();
  const auto k = kinds.find(spec.kind);
  if (k == kinds.end()) return make_error("params.kind", "external parameters of kind '" + spec.kind + "' are not supported");
  static const std::vector<std::string> source_types = {"vendor_certificate", "datasheet", "document",
                                                        "prior_system", "reference_dataset", "manual"};
  if (std::find(source_types.begin(), source_types.end(), spec.source_type) == source_types.end()) {
    return make_error("params.source", "source type must be one of vendor_certificate, datasheet, document, "
                                       "prior_system, reference_dataset, manual");
  }
  if (spec.sensors.size() != k->second.size()) {
    return make_error("params.sensors", spec.kind + " needs " + std::to_string(k->second.size()) + " sensor(s)");
  }
  model::ExternalParameterSet p;
  for (std::size_t i = 0; i < spec.sensors.size(); ++i) {
    auto s = find_sensor(spec.sensors[i]);
    if (!s.ok()) return s.error();
    if (s.value().role != k->second[i]) {
      return make_error("params.sensors", "sensor '" + s.value().name + "' is a " + model::to_string(s.value().role) +
                                              "; position " + std::to_string(i + 1) + " needs a " +
                                              model::to_string(k->second[i]));
    }
    p.sensors.push_back(s.value().id);
  }
  std::error_code ec;
  const fs::path file = fs::absolute(spec.file, ec);
  auto parsed = detail::parse_parameter_file(spec.format, file, spec.kind, spec.selector);
  if (!parsed.ok()) return parsed.error();
  MSCAL_TRY(algorithms::check_result_values(spec.kind, parsed.value().values));
  auto sha = file_sha256(file);
  if (!sha.ok()) return sha.error();
  p.id = new_id("par");
  p.kind = spec.kind;
  p.name = spec.name.empty() ? spec.kind + " from " + file.filename().string() : spec.name;
  p.values = parsed.value().values;
  p.frames = parsed.value().frames;
  p.source.type = spec.source_type;
  p.source.description = spec.description;
  p.source.file = file.string();
  p.source.file_sha256 = sha.value();
  p.source.format = parsed.value().format;  // "auto" resolved
  p.source.selector = parsed.value().selector;
  p.notes = spec.notes;
  p.created_at = utc_now_iso8601();
  return store_->add_parameters(p);
}

std::vector<model::ExternalParameterSet> Engine::parameter_sets() const { return store_->parameter_sets(); }

Result<model::ExternalParameterSet> Engine::find_parameters(const std::string& id_or_prefix) const {
  std::vector<model::ExternalParameterSet> hits;
  for (auto& p : store_->parameter_sets()) {
    if (p.id == id_or_prefix) return p;
    if (!id_or_prefix.empty() && p.id.rfind(id_or_prefix, 0) == 0) hits.push_back(p);
  }
  if (hits.size() == 1) return hits.front();
  return make_error("params.not_found", hits.empty() ? "no parameter set '" + id_or_prefix + "'"
                                                      : "parameter set prefix '" + id_or_prefix + "' is ambiguous");
}

Result<std::string> Engine::check_input_source(const algorithms::Algorithm& algo, const std::vector<std::string>& sensors,
                                               const std::string& input, const std::string& parameter_set) const {
  const auto& inputs = algo.info().inputs;
  const auto in = std::find_if(inputs.begin(), inputs.end(), [&](const algorithms::InputSpec& i) { return i.name == input; });
  if (in == inputs.end()) return make_error("task.input", algo.info().id + " has no input '" + input + "'");
  auto p = find_parameters(parameter_set);
  if (!p.ok()) return p.error();
  if (p.value().kind != in->kind) {
    return make_error("task.input", "input '" + input + "' needs " + in->kind + ", parameter set is " + p.value().kind);
  }
  if (in->sensor_index >= sensors.size() || p.value().sensors != std::vector<std::string>{sensors[in->sensor_index]}) {
    return make_error("task.input", "parameter set " + p.value().id + " belongs to other sensors than input '" + input + "'");
  }
  return p.value().id;
}

Result<model::Task> Engine::set_task_input_source(const std::string& task_id, const std::string& input,
                                                  const std::string& parameter_set_id) {
  auto t = store_->task(task_id);
  if (!t.ok()) return t.error();
  model::Task task = t.value();
  auto algo = registry_->algorithm(task.algorithm_id);
  if (!algo) return make_error("task.algorithm", "algorithm " + task.algorithm_id + " is not available");
  if (parameter_set_id.empty()) {
    task.input_sources.erase(input);
  } else {
    auto id = check_input_source(*algo, task.sensors, input, parameter_set_id);
    if (!id.ok()) return id.error();
    task.input_sources[input] = id.value();
  }
  ++task.revision;
  task.updated_at = utc_now_iso8601();
  MSCAL_TRY(store_->save_task(task));
  return task;
}

Result<model::Task> Engine::update_task_settings(const std::string& task_id, const Json& patch) {
  auto t = store_->task(task_id);
  if (!t.ok()) return t.error();
  model::Task task = t.value();
  for (auto it = patch.begin(); it != patch.end(); ++it) task.settings[it.key()] = it.value();
  auto algo = registry_->algorithm(task.algorithm_id);
  if (!algo) return make_error("task.algorithm", "algorithm " + task.algorithm_id + " is not available");
  MSCAL_TRY(algo->check_settings(task.settings));
  ++task.revision;
  task.updated_at = utc_now_iso8601();
  MSCAL_TRY(store_->save_task(task));
  return task;
}

Result<model::Task> Engine::apply_acceptance(const std::string& task_id, const Json& thresholds,
                                             const std::vector<std::string>& enabled_optional) {
  auto t = store_->task(task_id);
  if (!t.ok()) return t.error();
  model::Task task = t.value();
  auto algo = registry_->algorithm(task.algorithm_id);
  if (!algo) return make_error("task.algorithm", "algorithm " + task.algorithm_id + " is not available");
  // Mandatory and required checks cannot be disabled; thresholds only where the algorithm allows.
  for (auto it = thresholds.begin(); it != thresholds.end(); ++it) {
    const auto* c = algorithms::find_check(algo->info(), it.key());
    if (!c) return make_error("acceptance.unknown_check", "no check '" + it.key() + "'");
    if (!c->threshold_adjustable) return make_error("acceptance.fixed", "threshold of '" + it.key() + "' is fixed by the algorithm");
    task.acceptance.thresholds[it.key()] = it.value();
  }
  for (const auto& id : enabled_optional) {
    const auto* c = algorithms::find_check(algo->info(), id);
    if (!c || c->check_class != model::CheckClass::Optional) {
      return make_error("acceptance.not_optional", "'" + id + "' is not an optional check");
    }
  }
  task.acceptance.enabled_optional_checks = enabled_optional;
  ++task.acceptance.revision;
  task.acceptance.applied_at = task.updated_at = utc_now_iso8601();

  // Write re-evaluations first, then the task (the commit point of this operation).
  const std::string key = model::slot_key(task.kind, task.sensors);
  for (const auto& s : active_slots()) {
    if (s.slot_key != key) continue;
    if (s.run.task_id != task.id) continue;  // another task's result has its own limits (KI-27)
    auto v = validate_locked(s.run, task, model::ValidationMode::Acceptance);
    if (!v.ok()) return v.error();
  }
  MSCAL_TRY(store_->save_task(task));
  return task;
}

// ---- runs

std::shared_ptr<RunHandle> Engine::current_run() const {
  std::lock_guard<std::mutex> g(run_mu_);
  return current_run_;
}

Result<std::shared_ptr<RunHandle>> Engine::start_run(const std::string& task_id) {
  std::lock_guard<std::mutex> g(run_mu_);
  if (current_run_ && !current_run_->finished()) {
    return make_error("engine.busy", "a solver is already running (" + current_run_->run_id() + ")");
  }
  auto t = store_->task(task_id);
  if (!t.ok()) return t.error();
  const model::Task task = t.value();
  auto algo = registry_->algorithm(task.algorithm_id);
  if (!algo) return make_error("task.algorithm", "algorithm " + task.algorithm_id + " is not available");
  MSCAL_TRY(algo->check_settings(task.settings));
  if (task.dataset_ids.empty()) return make_error("run.preflight", "task has no dataset");
  auto datasets = resolve(task.dataset_ids);
  if (!datasets.ok()) return datasets.error();

  model::Run run;
  run.id = new_id("run");
  run.task_id = task.id;
  run.task_revision = task.revision;
  run.kind = task.kind;
  run.sensors = task.sensors;
  run.algorithm_id = algo->info().id;
  run.algorithm_version = algo->info().version;
  run.software_version = kVersion;
  run.settings = task.settings;
  run.constraints = task.constraints;
  run.validation_data = task.validation_data;
  run.status = RunStatus::Running;
  run.started_at = utc_now_iso8601();
  // Preflight: data must be present and unchanged since import.
  for (const auto& d : datasets.value()) {
    auto chk = check_dataset(d.record.id);
    if (!chk.ok()) return chk.error();
    if (!chk.value().path_exists) return make_error("run.preflight", "dataset path missing: " + d.path.string());
    if (!chk.value().unchanged) {
      return make_error("run.preflight", "dataset '" + d.record.name +
                                             "' changed on disk since import (fingerprint mismatch); re-import it");
    }
    run.datasets.push_back({d.record.id, chk.value().current.manifest_sha256});
  }
  // Inputs: bind each declared upstream calibration to the current Active result, or to the
  // external parameter set the task names for it (identity and values are copied into the Run).
  // A missing or not-valid required input stops the run.
  if (!algo->info().inputs.empty()) {
    const auto active = active_slots(false);
    for (const auto& in : algo->info().inputs) {
      if (in.sensor_index >= task.sensors.size()) return make_error("run.preflight", "input " + in.name + ": no such sensor");
      if (const auto ext = task.input_sources.find(in.name); ext != task.input_sources.end()) {
        auto id = check_input_source(*algo, task.sensors, in.name, ext->second);
        if (!id.ok()) return id.error();
        auto p = store_->parameters(id.value());
        if (!p.ok()) return p.error();
        model::InputBinding b;
        b.name = in.name;
        b.source = "external";
        b.external_id = p.value().id;
        b.external_revision = p.value().revision;
        b.values = p.value().values;
        b.values_sha256 = sha256_hex(b.values.dump());
        run.inputs.push_back(std::move(b));
        continue;
      }
      const std::string key = model::slot_key(in.kind, {task.sensors[in.sensor_index]});
      const auto it = std::find_if(active.begin(), active.end(), [&](const SlotStatus& st) { return st.slot_key == key; });
      std::string problem;
      if (it == active.end()) problem = "no Active " + in.kind + " result for this sensor";
      else if (!usable_as_input(*it)) problem = "the Active " + in.kind + " result is not valid (" + it->reasons.front() + ")";
      if (!problem.empty()) {
        if (in.required) return make_error("run.missing_input", "missing input '" + in.name + "': " + problem);
        continue;  // optional input: run without it (the algorithm sees no binding)
      }
      model::InputBinding b;
      b.name = in.name;
      b.source = "active";
      b.slot_key = key;
      b.run_id = it->run.id;
      b.validation_id = it->validation.id;
      b.values = it->run.result;
      b.values_sha256 = sha256_hex(b.values.dump());
      // Where the input was validated for use (intrinsics validator >= 1.2), with that validator's identity.
      if (it->validation.data.contains("area_of_use") && it->validation.data["area_of_use"].is_object()) {
        b.area_of_use = it->validation.data["area_of_use"];
        b.area_of_use["validator"] = it->validation.validator_id + " " + it->validation.validator_version;
      }
      run.inputs.push_back(std::move(b));
    }
  }
  MSCAL_TRY(store_->begin_run(run));

  auto handle = std::shared_ptr<RunHandle>(new RunHandle());
  handle->run_id_ = run.id;
  RunHandle* h = handle.get();
  store::WorkspaceStore* st = store_.get();
  h->thread_ = std::thread([h, st, algo, run, ds = datasets.value()]() mutable {
    algorithms::RunOutput out;
    try {
      const algorithms::RunContext ctx{run, ds, st->run_dir(run.id),
                                       [h](const algorithms::Progress& p) {
                                         std::lock_guard<std::mutex> lk(h->mu_);
                                         h->progress_ = algorithms::checked(p);
                                       },
                                       h->cancel_};
      out = algo->run(ctx);
    } catch (const std::exception& e) {
      out.status = RunStatus::Failed;
      out.message = std::string("algorithm error: ") + e.what();
    }
    if (h->cancel_.requested() && out.status == RunStatus::Succeeded) {
      out.status = RunStatus::Cancelled;
      out.message = "cancelled after the solver finished; result discarded";
      out.result = Json::object();
    }
    run.status = out.status;
    run.message = out.message;
    run.result = out.result;
    run.diagnostics = out.diagnostics;
    run.selection = out.selection;
    run.artifacts = out.artifacts;
    run.finished_at = utc_now_iso8601();
    auto sealed = st->seal_run(run);
    {
      std::lock_guard<std::mutex> lk(h->mu_);
      h->outcome_ = std::make_unique<Result<model::Run>>(std::move(sealed));
      h->progress_ = {"done", model::to_string(run.status) + ": " + run.message, 1.0};
    }
    h->finished_ = true;
    h->cv_.notify_all();
  });
  current_run_ = handle;
  return handle;
}

// ---- validations

std::vector<std::string> Engine::seal_problems(const model::Run& run, const model::Validation* val) const {
  std::vector<std::string> out;
  const auto describe = [](const char* what, const std::string& id, const store::WorkspaceStore::SealCheck& c) {
    using Seal = store::WorkspaceStore::Seal;
    if (c.state == Seal::Modified) {
      return std::string(what) + " " + id + " has been changed since it was sealed (it holds content hash " +
             c.stored.substr(0, 12) + "..., its content hashes to " + c.computed.substr(0, 12) + "...)";
    }
    return std::string(what) + " " + id + " cannot be read: " + c.detail;
  };
  // A run is sealed as soon as it stops running -- succeeded, failed or aborted alike -- and a
  // validation is sealed when it is written. So a record of either kind that carries no content hash
  // is a problem in its own right: blanking the field is the one edit a content hash cannot catch,
  // and none of the 755 runs and 1949 validations checked on the development PC is without one.
  if (run.status != model::RunStatus::Running) {
    if (run.content_sha256.empty()) {
      out.push_back("run " + run.id + " carries no content hash, so what it holds cannot be checked");
    } else if (const auto c = store_->verify_run(run.id); !c.ok()) {
      out.push_back(describe("run", run.id, c));
    }
    for (const auto& a : store_->modified_artifacts(run)) out.push_back("artifact " + a + " of run " + run.id);
  }
  if (val) {
    if (val->content_sha256.empty()) {
      out.push_back("validation " + val->id + " carries no content hash, so what it holds cannot be checked");
    } else if (const auto c = store_->verify_validation(val->id); !c.ok()) {
      out.push_back(describe("validation", val->id, c));
    }
  }
  return out;
}

Result<model::Validation> Engine::validate(const std::string& run_id, model::ValidationMode mode) {
  auto r = store_->run(run_id);
  if (!r.ok()) return r.error();
  if (r.value().content_sha256.empty()) return make_error("validate.running", "run " + run_id + " is not sealed yet");
  // An acceptance validation vouches for the run, so it must be the run that was sealed. An
  // exploratory one is a look, not a statement, and stays possible on a damaged run.
  if (mode == model::ValidationMode::Acceptance) {
    const auto problems = seal_problems(r.value(), nullptr);
    if (!problems.empty()) {
      std::string why;
      for (const auto& p : problems) why += (why.empty() ? "" : "; ") + p;
      return make_error("store.seal", why + ". Run the task again; a sealed record is never repaired");
    }
  }
  auto t = store_->task(r.value().task_id);
  if (!t.ok()) return t.error();
  return validate_locked(r.value(), t.value(), mode);
}

// The device stamps a run timed its streams by are not in the dataset's fingerprint (KI-14); the run keeps their
// checksum itself. Those of `dataset_id` that are not the same any more.
std::vector<std::string> Engine::changed_device_stamps(const model::Run& run, const std::string& dataset_id) const {
  std::vector<std::string> changed;
  const Json list = run.diagnostics.is_object() ? run.diagnostics.value("stream_times", Json::array()) : Json::array();
  if (!list.is_array()) return changed;
  auto d = store_->dataset(dataset_id);
  if (!d.ok()) return changed;
  for (const auto& e : list) {
    if (!e.is_object() || e.value("dataset_id", std::string()) != dataset_id || !e.contains("sha256")) continue;
    const std::string file = e.value("file", std::string());
    const auto now = file_sha256(store_->resolve_dataset_path(d.value()) / file);
    if (!now.ok() || now.value() != e.value("sha256", std::string())) changed.push_back(file);
  }
  return changed;
}

Result<model::Validation> Engine::validate_locked(const model::Run& run, const model::Task& task,
                                                  model::ValidationMode mode) {
  auto algo = registry_->algorithm(run.algorithm_id);
  const std::string vid = algo ? algo->info().validator_id : "";
  auto validator = registry_->validator(vid);
  if (!validator) return make_error("validate.validator", "no validator for algorithm " + run.algorithm_id);
  std::vector<algorithms::ResolvedDataset> extra;
  Json validation_dataset = nullptr;
  if (task.validation_data.mode == "dataset" && !task.validation_data.dataset_id.empty()) {
    auto d = resolve({task.validation_data.dataset_id});
    if (!d.ok()) return d.error();
    auto chk = check_dataset(task.validation_data.dataset_id);
    if (!chk.ok()) return chk.error();
    if (!chk.value().path_exists || !chk.value().unchanged) {
      if (mode == model::ValidationMode::Acceptance) {
        return make_error("validate.dataset_changed", "validation dataset '" + d.value().front().record.name +
                                                          "' is missing or changed since import; re-import it");
      }
    }
    validation_dataset = {{"dataset_id", task.validation_data.dataset_id},
                          {"fingerprint", chk.value().current.manifest_sha256},
                          {"unchanged_since_import", chk.value().unchanged}};
    extra = d.value();
  }
  // Source data identity: a formal validation must not treat changed data as the run's data.
  // Missing data (e.g. moved offline) is recorded as unverifiable, not as changed.
  Json source = Json::array();
  bool source_changed = false;
  for (const auto& rd : run.datasets) {
    auto chk = check_dataset(rd.dataset_id);
    const bool exists = chk.ok() && chk.value().path_exists;
    const bool same = exists && chk.value().current.manifest_sha256 == rd.fingerprint;
    source.push_back({{"dataset_id", rd.dataset_id}, {"fingerprint_at_run", rd.fingerprint},
                      {"state", !exists ? "missing (not verifiable)" : same ? "unchanged" : "CHANGED"}});
    source_changed = source_changed || (exists && !same);
    if (!exists) continue;
    if (const auto stamps = changed_device_stamps(run, rd.dataset_id); !stamps.empty()) {
      source.back()["state"] = "CHANGED";
      source.back()["changed_device_stamps"] = stamps;
      source_changed = true;
    }
  }
  std::vector<std::string> source_ids;
  for (const auto& rd : run.datasets) source_ids.push_back(rd.dataset_id);
  auto own = resolve(source_ids);  // the validator may read the run's data (e.g. the valid image area)
  algorithms::CancelToken never;
  const algorithms::ValidationContext ctx{run, store_->run_dir(run.id), task, mode, extra,
                                          own.ok() ? own.value() : std::vector<algorithms::ResolvedDataset>{}, never};
  algorithms::ValidationOutput out;
  try {
    out = validator->validate(ctx);
  } catch (const std::exception& e) {  // e.g. an unexpected diagnostics value in an old run
    return make_error("validation.error", "validator " + validator->id() + " failed: " + e.what());
  }
  model::Validation v;
  v.run_id = run.id;
  v.task_id = task.id;
  v.validator_id = validator->id();
  v.validator_version = validator->version();
  v.mode = mode;
  v.acceptance_revision = task.acceptance.revision;
  v.thresholds = task.acceptance.thresholds;
  v.data = out.data;
  v.data["validation_data"] = Json(task.validation_data);
  v.data["source_datasets"] = source;
  if (!validation_dataset.is_null()) v.data["validation_dataset"] = validation_dataset;
  v.checks = out.checks;
  v.outcome = model::compute_outcome(v.checks);
  v.compatibility = out.compatibility;
  if (source_changed && v.compatibility == "compatible") {
    v.compatibility = "source dataset changed since the run (fingerprint mismatch)";
  }
  v.metrics = out.metrics;
  if (algo) {
    if (auto acc = accuracy_acceptance(algo->info()); !acc.is_null()) v.data["accuracy_acceptance"] = acc;
  }
  return store_->add_validation(v);
}

Json accuracy_acceptance(const algorithms::AlgorithmInfo& info) {
  if (info.caution.empty()) return nullptr;
  return {{"status", "not_accepted"},
          {"result_class", "candidate"},  // for research and comparison; not a formally accepted calibration
          {"reasons", {info.caution}},
          {"basis", "the validation checks of this kind cannot detect its known accuracy problems; a passed validation "
                    "means the checks passed, not that the accuracy is accepted (independent accuracy evidence needed)"}};
}

ResultStanding result_standing(const algorithms::Registry& registry, const model::Run& run, const model::Validation* validation) {
  ResultStanding s;
  if (const auto algo = registry.algorithm(run.algorithm_id)) {
    s.caution = algo->info().caution;
    s.accuracy_acceptance = accuracy_acceptance(algo->info());
    return s;
  }
  if (run.algorithm_id.empty()) return s;
  s.method_known = false;
  s.caution = "The method " + run.algorithm_id + " is not known to this version of mscal: the accuracy of its result is not accepted.";
  const std::string own = s.caution;
  Json recorded;
  if (validation && validation->data.is_object()) recorded = validation->data.value("accuracy_acceptance", Json());
  const bool not_accepted = recorded.is_object() && recorded.contains("status") && recorded["status"] == "not_accepted";
  if (not_accepted && recorded.contains("reasons") && recorded["reasons"].is_array()) {
    std::string said;
    for (const auto& r : recorded["reasons"]) {
      if (r.is_string()) said += " " + r.get<std::string>();
    }
    if (!said.empty()) s.caution += " Recorded with its checks:" + said;
  }
  // Written as a comment line into text exports too, so a line break of a record must not end the comment.
  std::replace_if(s.caution.begin(), s.caution.end(), [](char c) { return c == '\n' || c == '\r'; }, ' ');
  s.accuracy_acceptance = not_accepted ? recorded
                                       : Json{{"status", "not_accepted"},
                                              {"result_class", "candidate"},
                                              {"reasons", Json::array({own})},
                                              {"basis", "a program that does not have the method cannot say what its passed checks establish"}};
  return s;
}

namespace {
// An imported set repeats what the mscal export it came from said (param_formats.cpp); other formats say nothing.
bool said_not_accepted(const Json& frames) {
  if (!frames.is_object()) return false;
  const Json caution = frames.value("caution", Json()), acceptance = frames.value("accuracy_acceptance", Json());
  return (caution.is_string() && !caution.get<std::string>().empty()) || (acceptance.is_object() && acceptance.value("status", Json()) == "not_accepted");
}

ResultStanding standing_with_inputs(Engine& engine, const model::Run& run, const model::Validation* validation, int depth) {
  auto s = result_standing(engine.registry(), run, validation);
  const auto add = [](std::string& to, std::string text) {
    std::replace_if(text.begin(), text.end(), [](char c) { return c == '\n' || c == '\r'; }, ' ');  // a comment line in text exports
    to += (to.empty() ? "" : " ") + text;
    return text;
  };
  Json reasons = Json::array();
  for (const auto& in : run.inputs) {
    const std::string what = in.name == "intrinsics" ? "a camera calibration" : "an earlier result (" + in.name + ")";
    std::string which, problem;
    if (in.source == "external") {
      const auto p = engine.store().parameters(in.external_id);
      which = p.ok() ? "the imported parameter set \"" + p.value().name + "\"" : "parameter set " + in.external_id;
      if (!p.ok()) problem = "whose record cannot be read, so its accuracy is not accepted";
      else if (said_not_accepted(p.value().frames)) problem = "whose accuracy is not accepted";
      else add(s.input_note, "Uses " + what + " from outside this workspace (" + which + "); this workspace holds no check of its accuracy.");
    } else {
      const auto r = engine.store().run(in.run_id);
      const auto v = engine.store().validation(in.validation_id);
      which = "run " + in.run_id + (r.ok() ? ", method " + r.value().algorithm_id : "");
      if (!r.ok() || !v.ok()) problem = "whose record cannot be read, so its accuracy is not accepted";
      // Records are written after those they name, so the chain ends; the limit is for records that are not what was written.
      else if (depth >= 8 || !standing_with_inputs(engine, r.value(), &v.value(), depth + 1).caution.empty()) problem = "whose accuracy is not accepted";
    }
    if (!problem.empty()) reasons.push_back(add(s.caution, "Uses " + what + " " + problem + ": " + which + "."));
  }
  if (reasons.empty()) return s;
  s.inputs_accepted = false;
  if (s.accuracy_acceptance.is_null()) {
    s.accuracy_acceptance = {{"status", "not_accepted"}, {"result_class", "candidate"}, {"reasons", reasons},
                             {"basis", "a result is at most as accepted as the calibrations it was computed with"}};
  } else {
    Json all = s.accuracy_acceptance.value("reasons", Json::array());
    if (!all.is_array()) all = Json::array({all});
    all.insert(all.end(), reasons.begin(), reasons.end());
    s.accuracy_acceptance["reasons"] = all;
  }
  return s;
}
}  // namespace

ResultStanding result_standing(Engine& engine, const model::Run& run, const model::Validation* validation) {
  return standing_with_inputs(engine, run, validation, 0);
}

// ---- status

std::vector<std::string> Engine::run_reasons(const model::Run& run, bool verify_datasets) {
  std::vector<std::string> reasons;
  run_issues(run, verify_datasets, &reasons);
  return reasons;
}

std::vector<SlotIssue> Engine::run_issues(const model::Run& run, bool verify_datasets, std::vector<std::string>* reasons,
                                          std::vector<std::string>* upstream) {
  std::vector<SlotIssue> issues;
  auto add = [&](SlotIssue code, std::string text, const std::string& slot = {}) {
    issues.push_back(code);
    if (upstream) upstream->push_back(slot);
    if (reasons) reasons->push_back(std::move(text));
  };
  std::map<std::string, model::AdoptionEvent> active;
  for (const auto& e : store_->events()) active[e.slot_key] = e;
  for (const auto& in : run.inputs) {
    if (in.source != "active") continue;
    const auto it = active.find(in.slot_key);
    if (it == active.end() || it->second.run_id != in.run_id) {
      add(SlotIssue::StaleUpstream, short_reason_stale(in.slot_key), in.slot_key);
    } else if (it->second.validation_id != in.validation_id) {
      // Same upstream run, adopted through another validation: stale when the area of use the run was
      // bound with differs from the one now Active (e.g. re-validated within a smaller declared radius).
      // Bindings without a copy (run schema v1) compare the area recorded by the validation they were bound with.
      const auto area = [&](const std::string& validation_id) {
        auto v = store_->validation(validation_id);
        return v.ok() && v.value().data.contains("area_of_use") ? v.value().data["area_of_use"] : Json();
      };
      const Json bound = in.area_of_use.is_object() ? in.area_of_use : area(in.validation_id);
      const auto radius = [](const Json& a) { return a.is_object() ? a.value("radius_px", -1.0) : -1.0; };
      if (std::abs(radius(area(it->second.validation_id)) - radius(bound)) > 0.5) {
        add(SlotIssue::StaleUpstream, "stale: upstream " + in.slot_key + " area of use changed", in.slot_key);
      }
    }
  }
  if (verify_datasets) {
    for (const auto& d : run.datasets) {
      auto chk = check_dataset(d.dataset_id);
      if (!chk.ok() || !chk.value().path_exists) {
        add(SlotIssue::DatasetMissing, "dataset missing: " + d.dataset_id);
      } else if (chk.value().current.manifest_sha256 != d.fingerprint) {
        add(SlotIssue::DatasetChanged, "dataset changed: " + d.dataset_id);
      } else if (const auto stamps = changed_device_stamps(run, d.dataset_id); !stamps.empty()) {
        add(SlotIssue::DatasetChanged, "dataset changed: " + d.dataset_id + " (" + stamps.front() + ")");
      }
    }
  }
  return issues;
}

bool judged_by_own_task(const model::Validation& v, const model::Run& run) { return v.run_id == run.id && v.task_id == run.task_id; }

const model::Validation* judgement_of(const std::vector<model::Validation>& validations, const model::Run& run,
                                      model::ValidationMode mode, std::optional<int> revision) {
  const model::Validation* newest = nullptr;
  for (const auto& v : validations) {
    if (judged_by_own_task(v, run) && v.mode == mode && (!revision || v.acceptance_revision == *revision)) newest = &v;
  }
  return newest;
}

bool usable_as_input(const SlotStatus& s) { return s.reasons.empty(); }

std::vector<SlotStatus> Engine::active_slots(bool verify_datasets) {
  std::map<std::string, model::AdoptionEvent> latest;
  for (const auto& e : store_->events()) {
    if (e.type == "adopt") latest[e.slot_key] = e;
  }
  std::vector<SlotStatus> out;
  for (const auto& [key, ev] : latest) {
    SlotStatus s;
    s.slot_key = key;
    s.active = ev;
    auto r = store_->run(ev.run_id);
    auto v = store_->validation(ev.validation_id);
    if (!r.ok() || !v.ok()) {
      s.reasons.push_back("invalid: adopted records are unreadable");
      s.issues.push_back(SlotIssue::Unreadable);
      s.upstream.emplace_back();
      out.push_back(s);
      continue;
    }
    s.run = r.value();
    s.validation = v.value();
    s.task_id = s.run.task_id;
    auto t = store_->task(s.run.task_id);
    if (t.ok() && (t.value().acceptance.revision > s.validation.acceptance_revision || !judged_by_own_task(s.validation, s.run))) {
      // Formally applied newer acceptance settings, or adopted through another task's judgement (possible up to
      // 0.1.0, KI-27): use the newest acceptance validation that counts.
      const auto all = store_->validations();
      const auto* newest = judgement_of(all, s.run, model::ValidationMode::Acceptance, t.value().acceptance.revision);
      if (!newest) {
        s.reasons.push_back("invalid: not re-evaluated under acceptance revision " +
                            std::to_string(t.value().acceptance.revision));
        s.issues.push_back(SlotIssue::NotReevaluated);
      } else if (newest->outcome != model::Outcome::Passed) {
        s.reasons.push_back("invalid: " + model::to_string(newest->outcome) + " under acceptance revision " +
                            std::to_string(t.value().acceptance.revision));
        s.issues.push_back(SlotIssue::FailedReevaluation);
      }
    }
    // The statement itself: an Active result whose sealed records no longer match their content
    // hash is not valid, whatever its checks said. This re-hashes the two records and the run's
    // artifacts, which is bounded by the number of Active slots, not by the size of the workspace
    // (measured: `mscal status` 0.18 s on a workspace of 549 runs and 2.1 GB), so it is not behind
    // --verify, which re-fingerprints whole datasets.
    for (const auto& p : seal_problems(s.run, &s.validation)) {
      s.reasons.push_back("invalid: " + p);
      s.issues.push_back(SlotIssue::Changed);
    }
    s.upstream.resize(s.issues.size());  // those so far speak of the result itself
    std::vector<std::string> run_text;
    for (auto code : run_issues(s.run, verify_datasets, &run_text, &s.upstream)) s.issues.push_back(code);
    for (auto& reason : run_text) s.reasons.push_back(reason);
    if (auto val = registry_->validator(s.validation.validator_id); val && val->version() != s.validation.validator_version) {
      const auto algo = registry_->algorithm(s.run.algorithm_id);
      const bool newer_algorithm = algo && algo->info().version != s.run.algorithm_version;
      s.notices.push_back("validated with " + s.validation.validator_id + " " + s.validation.validator_version + "; this build has " +
                          val->version() + " (changed checks): " +
                          (newer_algorithm ? "run the task again to apply them (this run may not have recorded what they need)"
                                           : "validate again to apply them"));
    }
    out.push_back(std::move(s));
  }
  // Blocked by upstream: any input slot that itself has reasons.
  for (auto& s : out) {
    for (const auto& in : s.run.inputs) {
      for (const auto& up : out) {
        if (up.slot_key == in.slot_key && !up.reasons.empty()) {
          s.reasons.push_back("blocked by upstream: " + in.slot_key);
          s.issues.push_back(SlotIssue::BlockedByUpstream);
          s.upstream.push_back(in.slot_key);
        }
      }
    }
  }
  return out;
}

// ---- adoption

Result<AdoptPreview> Engine::preview_adopt(const std::string& validation_id) {
  auto with_caution = preview_adopt_impl(validation_id);
  if (with_caution.ok()) {
    if (auto run = store_->run(store_->validation(validation_id).value().run_id); run.ok()) {
      const auto v = store_->validation(validation_id);
      const auto standing = result_standing(*this, run.value(), v.ok() ? &v.value() : nullptr);
      with_caution.value().caution = standing.caution;
      with_caution.value().only_inputs = !standing.inputs_accepted && result_standing(*registry_, run.value(), nullptr).caution.empty();
    }
  }
  return with_caution;
}

Result<AdoptPreview> Engine::preview_adopt_impl(const std::string& validation_id) {
  auto v = store_->validation(validation_id);
  if (!v.ok()) return v.error();
  auto r = store_->run(v.value().run_id);
  if (!r.ok()) return r.error();
  auto t = store_->task(r.value().task_id);
  if (!t.ok()) return t.error();
  const auto& run = r.value();
  const auto& val = v.value();
  AdoptPreview p;
  p.slot_key = model::slot_key(run.kind, run.sensors);
  p.proposed = run.result;
  p.proposed_metrics = val.metrics;
  if (run.status != RunStatus::Succeeded) p.blockers.push_back("run status is " + model::to_string(run.status));
  if (val.mode != model::ValidationMode::Acceptance) p.blockers.push_back("validation is exploratory, not acceptance");
  if (val.outcome != model::Outcome::Passed) p.blockers.push_back("validation outcome is " + model::to_string(val.outcome));
  if (!judged_by_own_task(val, run)) p.blockers.push_back("validation used the limits of another task (" + val.task_id + ")");
  if (val.acceptance_revision != t.value().acceptance.revision) {
    p.blockers.push_back("validation used acceptance revision " + std::to_string(val.acceptance_revision) +
                         "; current is " + std::to_string(t.value().acceptance.revision));
  }
  if (val.compatibility != "compatible") p.blockers.push_back("validator incompatible: " + val.compatibility);
  // Adoption makes a result the Active one, so the run and the validation must still be what was sealed.
  for (const auto& problem : seal_problems(run, &val)) p.blockers.push_back(problem);
  for (const auto& reason : run_reasons(run, true)) p.blockers.push_back(reason);

  for (const auto& s : active_slots()) {
    if (s.slot_key != p.slot_key) continue;
    if (s.active.run_id == run.id) p.blockers.push_back("this run is already the Active result");
    p.current = s.run.result;
    p.current_metrics = s.validation.metrics;
    std::map<std::string, Json> a, b;
    flatten(s.run.result, "", a);
    flatten(run.result, "", b);
    for (const auto& [field, val_b] : b) {
      const auto it = a.find(field);
      Json row = {{"field", field}, {"proposed", val_b}, {"current", it == a.end() ? Json() : it->second}};
      if (it != a.end()) row["delta"] = val_b.get<double>() - it->second.get<double>();
      p.changes.push_back(row);
    }
  }
  p.allowed = p.blockers.empty();
  return p;
}

Result<model::AdoptionEvent> Engine::adopt(const std::string& validation_id, const std::string& actor,
                                           const std::string& note) {
  auto p = preview_adopt(validation_id);
  if (!p.ok()) return p.error();
  if (!p.value().allowed) {
    std::string why;
    for (const auto& b : p.value().blockers) why += (why.empty() ? "" : "; ") + b;
    return make_error("adopt.blocked", why);
  }
  auto v = store_->validation(validation_id).value();
  model::AdoptionEvent e;
  e.type = "adopt";
  e.slot_key = p.value().slot_key;
  e.run_id = v.run_id;
  e.validation_id = v.id;
  e.actor = actor;
  e.note = note;
  auto appended = store_->append_event(e);
  if (!appended.ok()) return appended;
  // An adopted step is back in the plan: a "not now" set earlier must not hide it once it becomes outdated.
  const auto ws = store_->workspace();
  if (ws.settings.contains("workflow") && ws.settings["workflow"].contains("deferred")) {
    for (const auto& s : ws.settings["workflow"]["deferred"]) {
      if (s == e.slot_key) MSCAL_TRY(set_deferred(*this, e.slot_key, false));
    }
  }
  return appended;
}

}  // namespace mscal::engine
