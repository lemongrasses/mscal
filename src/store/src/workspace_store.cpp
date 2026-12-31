#include "mscal/store/workspace_store.hpp"

#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <map>
#include <sstream>

#include "mscal/core/hash.hpp"
#include "mscal/core/parse.hpp"
#include "mscal/core/ids.hpp"
#include "mscal/core/time.hpp"

namespace mscal::store {
namespace {

using model::Json;

constexpr const char* kPartialSuffix = ".partial";
constexpr const char* kPageBoard = "page_board.json";

Result<Json> load_json(const fs::path& p) {
  auto text = read_file(p);
  if (!text.ok()) return text.error();
  try {
    return Json::parse(text.value());
  } catch (const std::exception& e) {
    return make_error("store.corrupt", "invalid JSON in '" + p.string() + "': " + e.what());
  }
}

// A record's schema is "<family>.v<n>". Saying which side is newer is the difference between a
// person updating mscal and a person hunting a corrupt file.
std::pair<std::string, long> split_schema(const std::string& schema) {
  const auto dot = schema.rfind(".v");
  if (dot == std::string::npos) return {schema, -1};
  const auto version = parse_int64(schema.substr(dot + 2));  // nothing if it is not a number that fits
  if (!version || *version < 0) return {schema, -1};
  return {schema.substr(0, dot), *version};
}

// `reads`: the versions this build reads, the newest first.
std::string schema_mismatch(const fs::path& p, const std::string& schema, const std::vector<std::string>& versions) {
  const std::string what = "'" + p.string() + "' has schema '" + (schema.empty() ? "(none)" : schema) + "'";
  const std::string& expected = versions.front();
  std::string reads;
  for (std::size_t i = 0; i < versions.size(); ++i) reads += (i == 0 ? "'" : i + 1 == versions.size() ? " and '" : ", '") + versions[i] + "'";
  const auto [family, version] = split_schema(schema);
  const auto [want_family, want_version] = split_schema(expected);
  if (family == want_family && version > want_version) {
    return what + ": it was written by a newer mscal; this build reads " + reads +
           ". Update mscal, or read this workspace with the version that wrote it";
  }
  if (family == want_family && version >= 0) {
    return what + ": it was written by an mscal too old for this build, which reads " + reads;
  }
  return what + ", expected " + reads;
}

// The versions of a record that this build reads, the newest first.
template <class T>
std::vector<std::string> versions_read() {
  std::vector<std::string> out;
  if constexpr (requires { T::kNewestSchema; }) out.push_back(T::kNewestSchema);
  out.push_back(T::kSchema);
  if constexpr (requires { T::kPreviousSchema; }) out.push_back(T::kPreviousSchema);
  return out;
}

// What a later program added to a board, in a record whose version this build reads. Such a record is refused, not read as another board.
std::string added_later(const fs::path& p, const std::vector<Json>& boards) {
  for (const auto& b : boards) {
    if (const auto field = model::unknown_board_field(b); !field.empty()) {
      return "'" + p.string() + "' describes its board with '" + field + "', which this build does not know: it was written by a newer mscal. " +
             "Update mscal, or read this workspace with the version that wrote it";
    }
  }
  return {};
}

template <class T>
bool written_by_a_newer(const fs::path& p) {
  const auto j = load_json(p);
  if (!j.ok() || !j.value().is_object()) return false;
  const auto [family, version] = split_schema(j.value().value("schema", ""));
  const auto [newest_family, newest] = split_schema(versions_read<T>().front());
  if (family != newest_family) return false;
  if (version != newest) return version > newest;
  try {
    return !added_later(p, boards_of(j.value().template get<T>())).empty();
  } catch (const std::exception&) {
    return false;
  }
}

template <class T>
Result<T> load_record(const fs::path& p) {
  auto j = load_json(p);
  if (!j.ok()) return j.error();
  if (!j.value().is_object()) return make_error("store.corrupt", "'" + p.string() + "' does not hold a record");
  const std::string schema = j.value().value("schema", "");
  const auto versions = versions_read<T>();
  if (std::find(versions.begin(), versions.end(), schema) == versions.end()) return make_error("store.schema", schema_mismatch(p, schema, versions));
  try {
    T record = j.value().template get<T>();
    if constexpr (requires { T::kNewestSchema; }) {
      if (schema == T::kNewestSchema) {
        if (const auto why = added_later(p, boards_of(record)); !why.empty()) return make_error("store.schema", why);
        return record;
      }
    }
    record.schema = T::kSchema;  // upgraded in memory; written in the current version when saved
    return record;
  } catch (const std::exception& e) {
    return make_error("store.corrupt", "cannot read '" + p.string() + "': " + e.what());
  }
}

std::string pretty(const Json& j) { return j.dump(2) + "\n"; }

std::vector<fs::path> sorted_entries(const fs::path& dir) {
  std::vector<fs::path> out;
  std::error_code ec;
  if (!fs::is_directory(dir, ec)) return out;
  for (const auto& e : fs::directory_iterator(dir, ec)) out.push_back(e.path());
  std::sort(out.begin(), out.end());
  return out;
}

// Records that could not be read are not quietly left out of the lists: unreadable_records() reads
// the record directories again and keeps the reason for each file it could not read (KI-9).
using LoadProblems = std::map<std::string, std::string>;

template <class T>
std::vector<T> load_all(const fs::path& dir, LoadProblems* problems = nullptr) {
  std::vector<T> out;
  for (const auto& p : sorted_entries(dir)) {
    if (p.extension() != ".json" || p.filename().string().front() == '.') continue;
    auto r = load_record<T>(p);
    if (r.ok()) out.push_back(std::move(r).value());
    else if (problems) (*problems)[p.string()] = r.error().message;
  }
  return out;
}

Result<std::pair<std::string, std::uint64_t>> hash_file(const fs::path& p) {
  std::ifstream in(p, std::ios::binary);
  if (!in) return make_error("store.artifact_missing", "artifact not found: '" + p.string() + "'");
  Sha256 sha;
  std::vector<char> buf(1 << 16);
  std::uint64_t total = 0;
  while (in) {
    in.read(buf.data(), static_cast<std::streamsize>(buf.size()));
    const auto n = static_cast<std::size_t>(in.gcount());
    sha.update(buf.data(), n);
    total += n;
  }
  return std::make_pair(sha.hex_digest(), total);
}

std::string crc_hex(const std::string& s) {
  char buf[16];
  std::snprintf(buf, sizeof(buf), "%08x", crc32(s));
  return buf;
}

}  // namespace

std::string WorkspaceStore::content_hash(Json j) {
  j.erase("content_sha256");
  return sha256_hex(j.dump());
}

WorkspaceStore::SealCheck WorkspaceStore::verify_seal(const fs::path& record_file) {
  SealCheck out;
  auto j = load_json(record_file);
  if (!j.ok()) {
    out.detail = j.error().message;
    return out;
  }
  if (!j.value().is_object()) {
    out.detail = "'" + record_file.string() + "' does not hold a record";
    return out;
  }
  out.stored = j.value().value("content_sha256", std::string());
  if (out.stored.empty()) {  // still running, or a record kind that is not sealed
    out.state = Seal::NotSealed;
    return out;
  }
  out.computed = content_hash(j.value());
  out.state = out.computed == out.stored ? Seal::Verified : Seal::Modified;
  return out;
}

fs::path WorkspaceStore::default_standalone_dir() {
  if (const char* xdg = std::getenv("XDG_DATA_HOME"); xdg && *xdg) {
    return fs::path(xdg) / "mscal" / "workspaces";
  }
  const char* home = std::getenv("HOME");
  return fs::path(home ? home : ".") / ".local" / "share" / "mscal" / "workspaces";
}

Result<std::unique_ptr<WorkspaceStore>> WorkspaceStore::create(const fs::path& root,
                                                                model::Workspace ws) {
  std::error_code ec;
  if (fs::exists(root, ec) && !fs::is_empty(root, ec)) {
    return make_error("store.exists", "directory is not empty: '" + root.string() + "'");
  }
  for (const char* sub : {"datasets", "tasks", "runs", "validations", "active", "exports", "params"}) {
    fs::create_directories(root / sub, ec);
    if (ec) return make_error("io.error", "cannot create '" + (root / sub).string() + "'");
  }
  if (ws.id.empty()) ws.id = new_id("ws");
  if (ws.created_at.empty()) ws.created_at = utc_now_iso8601();
  ws.schema = model::Workspace::kSchema;
  MSCAL_TRY(write_file_new(root / "workspace.json", pretty(Json(ws))));
  return open(root);
}

Result<std::unique_ptr<WorkspaceStore>> WorkspaceStore::open(const fs::path& root_in) {
  const fs::path root = fs::absolute(root_in).lexically_normal();
  auto ws = load_record<model::Workspace>(root / "workspace.json");
  if (!ws.ok()) {
    if (!fs::exists(root / "workspace.json")) {
      return make_error("store.not_workspace", "no workspace at '" + root.string() + "'");
    }
    return ws.error();
  }
  auto lock = FileLock::acquire(root / ".lock");
  if (!lock.ok()) return lock.error();
  std::unique_ptr<WorkspaceStore> store(new WorkspaceStore(root, std::move(lock).value()));
  std::error_code ec;
  for (const char* sub : {"datasets", "tasks", "runs", "validations", "active", "exports", "params"}) {
    fs::create_directories(root / sub, ec);
  }
  MSCAL_TRY(store->recover());
  return store;
}

Status WorkspaceStore::recover() {
  std::lock_guard<std::mutex> g(mu_);
  MSCAL_TRY(load_events_locked());
  for (const auto& p : sorted_entries(root_ / "runs")) {
    const std::string name = p.filename().string();
    if (name.size() <= std::string(kPartialSuffix).size() ||
        name.compare(name.size() - 8, 8, kPartialSuffix) != 0) {
      continue;
    }
    if (written_by_a_newer<model::Run>(p / "run.json")) continue;  // left as it is, and named by unreadable_records()
    model::Run r;
    auto loaded = load_record<model::Run>(p / "run.json");
    if (loaded.ok()) {
      r = std::move(loaded).value();
    } else {
      r.id = name.substr(0, name.size() - 8);
    }
    r.status = model::RunStatus::Aborted;
    r.message = "interrupted: found unsealed when the workspace was opened";
    r.finished_at = utc_now_iso8601();
    // Keep only artifacts that actually exist.
    std::vector<model::ArtifactRef> kept;
    for (const auto& a : r.artifacts) {
      if (fs::exists(p / a.path)) kept.push_back(a);
    }
    r.artifacts = std::move(kept);
    auto sealed = seal_run_locked(std::move(r));
    if (!sealed.ok()) return sealed.error();
    open_report_.aborted_runs.push_back(sealed.value().id);
  }
  return ok_status();
}

Status WorkspaceStore::load_events_locked() {
  events_.clear();
  const fs::path log = root_ / "active" / "events.jsonl";
  if (!fs::exists(log)) return ok_status();
  auto text = read_file(log);
  if (!text.ok()) return text.error();
  const std::string& all = text.value();

  std::vector<std::string> lines;
  std::size_t pos = 0;
  while (pos < all.size()) {
    const std::size_t nl = all.find('\n', pos);
    if (nl == std::string::npos) {
      lines.push_back(all.substr(pos));  // no trailing newline: possibly torn
      break;
    }
    lines.push_back(all.substr(pos, nl - pos));
    pos = nl + 1;
  }

  std::vector<std::string> good;
  for (std::size_t i = 0; i < lines.size(); ++i) {
    const bool last = (i + 1 == lines.size());
    std::string why;
    try {
      const Json j = Json::parse(lines[i]);
      const Json& ev = j.at("event");
      if (j.at("crc").get<std::string>() != crc_hex(ev.dump())) {
        why = "crc mismatch";
      } else {
        auto e = ev.get<model::AdoptionEvent>();
        const std::uint64_t expect = events_.empty() ? 1 : events_.back().seq + 1;
        if (j.at("seq").get<std::uint64_t>() != expect || e.seq != expect) {
          why = "sequence gap";
        } else {
          events_.push_back(std::move(e));
          good.push_back(lines[i]);
          continue;
        }
      }
    } catch (const std::exception& ex) {
      why = ex.what();
    }
    if (!last) {
      return make_error("store.corrupt", "adoption log line " + std::to_string(i + 1) +
                                             " is damaged (" + why + "); refusing to open");
    }
    // A damaged final line is what an interrupted append looks like: move it aside.
    MSCAL_TRY(append_line_durable(root_ / "active" / "events.quarantine.jsonl", lines[i]));
    std::string rewritten;
    for (const auto& l : good) rewritten += l + "\n";
    MSCAL_TRY(write_file_atomic(log, rewritten));
    open_report_.quarantined_event_line = lines[i];
  }
  return ok_status();
}

model::Workspace WorkspaceStore::workspace() const {
  std::lock_guard<std::mutex> g(mu_);
  auto r = load_record<model::Workspace>(root_ / "workspace.json");
  return r.ok() ? r.value() : model::Workspace{};
}

Status WorkspaceStore::save_workspace(const model::Workspace& ws) {
  std::lock_guard<std::mutex> g(mu_);
  return write_file_atomic(root_ / "workspace.json", pretty(Json(ws)));
}

Result<std::optional<Json>> WorkspaceStore::page_board_locked() const {
  const fs::path p = root_ / kPageBoard;
  std::error_code ec;
  if (!fs::exists(p, ec) && !ec) return std::optional<Json>();
  auto r = load_record<model::PageBoard>(p);
  if (!r.ok()) return r.error();
  if (const auto why = added_later(p, {r.value().target}); !why.empty()) return make_error("store.schema", why);
  return std::optional<Json>(std::move(r).value().target);
}

Result<std::optional<Json>> WorkspaceStore::page_board() const {
  std::lock_guard<std::mutex> g(mu_);
  return page_board_locked();
}

Status WorkspaceStore::save_page_board(const Json& target) {
  std::lock_guard<std::mutex> g(mu_);
  model::PageBoard b;
  b.target = target;
  return write_file_atomic(root_ / kPageBoard, pretty(Json(b)));
}

Status WorkspaceStore::remove_page_board() {
  std::lock_guard<std::mutex> g(mu_);
  std::error_code ec;
  fs::remove(root_ / kPageBoard, ec);
  if (ec) return make_error("io.error", "cannot remove '" + (root_ / kPageBoard).string() + "': " + ec.message());
  return fsync_dir(root_);
}

Status WorkspaceStore::add_dataset(const model::Dataset& d) {
  std::lock_guard<std::mutex> g(mu_);
  return write_file_new(root_ / "datasets" / (d.id + ".json"), pretty(Json(d)));
}

Result<model::Dataset> WorkspaceStore::dataset(const std::string& id) const {
  std::lock_guard<std::mutex> g(mu_);
  return load_record<model::Dataset>(root_ / "datasets" / (id + ".json"));
}

std::vector<model::Dataset> WorkspaceStore::datasets() const {
  std::lock_guard<std::mutex> g(mu_);
  return load_all<model::Dataset>(root_ / "datasets");
}

fs::path WorkspaceStore::resolve_dataset_path(const model::Dataset& d) const {
  const fs::path p(d.path);
  return p.is_absolute() ? p : (root_ / p).lexically_normal();
}

Result<model::ExternalParameterSet> WorkspaceStore::add_parameters(model::ExternalParameterSet p) {
  std::lock_guard<std::mutex> g(mu_);
  p.schema = model::ExternalParameterSet::kSchema;
  p.content_sha256 = content_hash(Json(p));
  MSCAL_TRY(write_file_new(root_ / "params" / (p.id + ".json"), pretty(Json(p))));
  return p;
}

Result<model::ExternalParameterSet> WorkspaceStore::parameters(const std::string& id) const {
  std::lock_guard<std::mutex> g(mu_);
  return load_record<model::ExternalParameterSet>(root_ / "params" / (id + ".json"));
}

std::vector<model::ExternalParameterSet> WorkspaceStore::parameter_sets() const {
  std::lock_guard<std::mutex> g(mu_);
  return load_all<model::ExternalParameterSet>(root_ / "params");
}

Status WorkspaceStore::save_task(const model::Task& t) {
  std::lock_guard<std::mutex> g(mu_);
  model::Task written = t;
  written.schema = schema_for(t);
  return write_file_atomic(root_ / "tasks" / (t.id + ".json"), pretty(Json(written)));
}

Result<model::Task> WorkspaceStore::task(const std::string& id) const {
  std::lock_guard<std::mutex> g(mu_);
  return load_record<model::Task>(root_ / "tasks" / (id + ".json"));
}

std::vector<model::Task> WorkspaceStore::tasks() const {
  std::lock_guard<std::mutex> g(mu_);
  return load_all<model::Task>(root_ / "tasks");
}

fs::path WorkspaceStore::run_dir(const std::string& run_id) const {
  const fs::path partial = root_ / "runs" / (run_id + kPartialSuffix);
  if (fs::exists(partial)) return partial;
  return root_ / "runs" / run_id;
}

Status WorkspaceStore::begin_run(const model::Run& run) {
  std::lock_guard<std::mutex> g(mu_);
  const fs::path partial = root_ / "runs" / (run.id + kPartialSuffix);
  if (fs::exists(partial) || fs::exists(root_ / "runs" / run.id)) {
    return make_error("store.exists", "run already exists: " + run.id);
  }
  std::error_code ec;
  fs::create_directories(partial / "artifacts", ec);
  if (ec) return make_error("io.error", "cannot create '" + partial.string() + "'");
  model::Run written = run;
  written.schema = schema_for(run);
  return write_file_atomic(partial / "run.json", pretty(Json(written)));
}

Status WorkspaceStore::update_running(const model::Run& run) {
  std::lock_guard<std::mutex> g(mu_);
  const fs::path partial = root_ / "runs" / (run.id + kPartialSuffix);
  if (!fs::exists(partial)) {
    return make_error("store.immutable", "run is sealed or unknown: " + run.id);
  }
  model::Run written = run;
  written.schema = schema_for(run);
  return write_file_atomic(partial / "run.json", pretty(Json(written)));
}

Result<model::Run> WorkspaceStore::seal_run(model::Run run) {
  std::lock_guard<std::mutex> g(mu_);
  return seal_run_locked(std::move(run));
}

Result<model::Run> WorkspaceStore::seal_run_locked(model::Run run) {
  const fs::path partial = root_ / "runs" / (run.id + kPartialSuffix);
  const fs::path sealed = root_ / "runs" / run.id;
  if (!fs::exists(partial)) {
    return make_error("store.immutable", "run is sealed or unknown: " + run.id);
  }
  for (auto& a : run.artifacts) {
    auto h = hash_file(partial / a.path);
    if (!h.ok()) return h.error();
    a.sha256 = h.value().first;
    a.bytes = h.value().second;
  }
  if (run.finished_at.empty()) run.finished_at = utc_now_iso8601();
  run.schema = schema_for(run);  // before the checksum: it is part of what is sealed
  run.content_sha256 = content_hash(Json(run));
  MSCAL_TRY(write_file_atomic(partial / "run.json", pretty(Json(run))));
  std::error_code ec;
  fs::rename(partial, sealed, ec);
  if (ec) return make_error("io.error", "cannot seal run " + run.id + ": " + ec.message());
  MSCAL_TRY(fsync_dir(root_ / "runs"));
  return run;
}

Result<model::Run> WorkspaceStore::run(const std::string& id) const {
  std::lock_guard<std::mutex> g(mu_);
  return load_record<model::Run>(run_dir(id) / "run.json");
}

WorkspaceStore::SealCheck WorkspaceStore::verify_run(const std::string& run_id) const {
  std::lock_guard<std::mutex> g(mu_);
  return verify_seal(root_ / "runs" / run_id / "run.json");
}

WorkspaceStore::SealCheck WorkspaceStore::verify_validation(const std::string& validation_id) const {
  std::lock_guard<std::mutex> g(mu_);
  return verify_seal(root_ / "validations" / (validation_id + ".json"));
}

std::vector<std::string> WorkspaceStore::modified_artifacts(const model::Run& run) const {
  std::lock_guard<std::mutex> g(mu_);
  std::vector<std::string> out;
  const fs::path dir = root_ / "runs" / run.id;
  for (const auto& a : run.artifacts) {
    if (a.sha256.empty()) continue;
    auto h = hash_file(dir / a.path);
    if (!h.ok()) out.push_back(a.path + " (" + h.error().message + ")");
    else if (h.value().first != a.sha256) out.push_back(a.path + " (content changed since the run was sealed)");
  }
  return out;
}

std::vector<model::Run> WorkspaceStore::runs() const {
  std::lock_guard<std::mutex> g(mu_);
  std::vector<model::Run> out;
  for (const auto& p : sorted_entries(root_ / "runs")) {
    if (!fs::is_directory(p)) continue;
    auto r = load_record<model::Run>(p / "run.json");
    if (r.ok()) out.push_back(std::move(r).value());
  }
  return out;
}

std::vector<std::string> WorkspaceStore::unreadable_records() const {
  std::lock_guard<std::mutex> g(mu_);
  LoadProblems problems;  // by file, so the order is the same from one call to the next
  load_all<model::Dataset>(root_ / "datasets", &problems);
  load_all<model::ExternalParameterSet>(root_ / "params", &problems);
  load_all<model::Task>(root_ / "tasks", &problems);
  load_all<model::Validation>(root_ / "validations", &problems);
  if (const auto board = page_board_locked(); !board.ok()) problems[(root_ / kPageBoard).string()] = board.error().message;
  for (const auto& p : sorted_entries(root_ / "runs")) {
    if (!fs::is_directory(p)) continue;
    const fs::path file = p / "run.json";
    if (auto r = load_record<model::Run>(file); !r.ok()) problems[file.string()] = r.error().message;
  }
  std::vector<std::string> out;
  out.reserve(problems.size());
  for (const auto& [file, why] : problems) out.push_back(why);
  return out;
}

Result<model::Validation> WorkspaceStore::add_validation(model::Validation v) {
  std::lock_guard<std::mutex> g(mu_);
  if (v.id.empty()) v.id = new_id("val");
  if (v.created_at.empty()) v.created_at = utc_now_iso8601();
  v.schema = model::Validation::kSchema;
  v.content_sha256 = content_hash(Json(v));
  MSCAL_TRY(write_file_new(root_ / "validations" / (v.id + ".json"), pretty(Json(v))));
  return v;
}

Result<model::Validation> WorkspaceStore::validation(const std::string& id) const {
  std::lock_guard<std::mutex> g(mu_);
  return load_record<model::Validation>(root_ / "validations" / (id + ".json"));
}

std::vector<model::Validation> WorkspaceStore::validations() const {
  std::lock_guard<std::mutex> g(mu_);
  return load_all<model::Validation>(root_ / "validations");
}

Result<model::AdoptionEvent> WorkspaceStore::append_event(model::AdoptionEvent e) {
  std::lock_guard<std::mutex> g(mu_);
  e.seq = events_.empty() ? 1 : events_.back().seq + 1;
  if (e.at.empty()) e.at = utc_now_iso8601();
  const Json ev = e;
  const Json line = {{"seq", e.seq}, {"crc", crc_hex(ev.dump())}, {"event", ev}};
  MSCAL_TRY(append_line_durable(root_ / "active" / "events.jsonl", line.dump()));
  events_.push_back(e);
  return e;
}

std::vector<model::AdoptionEvent> WorkspaceStore::events() const {
  std::lock_guard<std::mutex> g(mu_);
  return events_;
}

}  // namespace mscal::store
