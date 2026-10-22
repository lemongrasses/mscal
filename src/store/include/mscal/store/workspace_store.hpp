#pragma once

// The only code that reads or writes workspace files (ADR-0004).
//
// Layout:
//   <root>/workspace.json            mutable (atomic replace)
//   <root>/datasets/<id>.json        immutable
//   <root>/tasks/<id>.json           mutable (atomic replace, revision counter)
//   <root>/runs/<id>.partial/        a running Run (writable)
//   <root>/runs/<id>/run.json        a sealed Run (immutable) + artifacts/
//   <root>/validations/<id>.json     immutable
//   <root>/params/<id>.json          immutable external parameter sets (not Runs, never Active)
//   <root>/active/events.jsonl       append-only adoption log: {"seq","crc","event"}
//   <root>/exports/                  user exports
//   <root>/.lock                     exclusive lock while open
//
// Thread-safe: all public methods serialize on an internal mutex.

#include <filesystem>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include "mscal/core/fs.hpp"
#include "mscal/core/result.hpp"
#include "mscal/model/records.hpp"

namespace mscal::store {

struct OpenReport {
  std::vector<std::string> aborted_runs;  // unsealed runs found and sealed as Aborted
  std::string quarantined_event_line;     // torn last log line moved aside (empty if none)
};

class WorkspaceStore {
 public:
  // Creates a new workspace directory (must be empty or absent) and opens it.
  static Result<std::unique_ptr<WorkspaceStore>> create(const fs::path& root,
                                                         model::Workspace workspace);
  // Opens an existing workspace: takes the lock, recovers unsealed runs, verifies the log.
  static Result<std::unique_ptr<WorkspaceStore>> open(const fs::path& root);

  // Default location for implicit (standalone) workspaces:
  // $XDG_DATA_HOME/mscal/workspaces (or ~/.local/share/mscal/workspaces).
  static fs::path default_standalone_dir();

  const fs::path& root() const { return root_; }
  const OpenReport& open_report() const { return open_report_; }

  // Workspace document
  model::Workspace workspace() const;
  Status save_workspace(const model::Workspace& ws);

  // Datasets (immutable)
  Status add_dataset(const model::Dataset& d);
  Result<model::Dataset> dataset(const std::string& id) const;
  std::vector<model::Dataset> datasets() const;
  fs::path resolve_dataset_path(const model::Dataset& d) const;

  // External parameter sets (immutable; content hash set on add)
  Result<model::ExternalParameterSet> add_parameters(model::ExternalParameterSet p);
  Result<model::ExternalParameterSet> parameters(const std::string& id) const;
  std::vector<model::ExternalParameterSet> parameter_sets() const;

  // Tasks (mutable; caller bumps revision)
  Status save_task(const model::Task& t);
  Result<model::Task> task(const std::string& id) const;
  std::vector<model::Task> tasks() const;

  // Runs
  Status begin_run(const model::Run& run);           // creates runs/<id>.partial/
  fs::path run_dir(const std::string& run_id) const;  // partial or sealed directory
  Status update_running(const model::Run& run);       // only while partial
  // Hashes artifacts, sets content_sha256, writes run.json, renames .partial -> sealed.
  Result<model::Run> seal_run(model::Run run);
  Result<model::Run> run(const std::string& id) const;
  std::vector<model::Run> runs() const;  // sealed and running, oldest first

  // Validations (immutable)
  Result<model::Validation> add_validation(model::Validation v);
  Result<model::Validation> validation(const std::string& id) const;
  std::vector<model::Validation> validations() const;

  // Adoption log
  Result<model::AdoptionEvent> append_event(model::AdoptionEvent e);
  std::vector<model::AdoptionEvent> events() const;

  fs::path exports_dir() const { return root_ / "exports"; }

  // sha256 of the canonical JSON of a record with its content hash field cleared.
  static std::string content_hash(model::Json j);

 private:
  WorkspaceStore(fs::path root, FileLock lock) : root_(std::move(root)), lock_(std::move(lock)) {}
  Status recover();
  Status load_events_locked();
  Result<model::Run> seal_run_locked(model::Run run);

  fs::path root_;
  FileLock lock_;
  mutable std::mutex mu_;
  OpenReport open_report_;
  std::vector<model::AdoptionEvent> events_;
};

}  // namespace mscal::store
