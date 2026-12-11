#pragma once

// Checking and recovering a recording folder made by the Recorder (docs/devices.md, "Reliability").
//
// check_recording reads capture.json and every stream: data.csv rows parse and their times increase, each
// image / scan row has a complete file (PNG ends with IEND, JPEG with EOI, scans a whole number of points),
// device_stamps.csv has a row per data.csv row, and a finished manifest's counts match the files. It changes
// nothing.
//
// recover_recording is for a folder whose manifest still says state "recording" (the process died) or
// "failed" (a write error: rows counted while buffered may not have reached the disk, the last may be cut):
// it keeps the rows that are complete in data.csv and device_stamps.csv, in time order and whose file is
// complete, rewrites both files with them, recounts and writes the manifest with state "interrupted" and what it
// dropped ("recovered"); "recording" becomes "interrupted", "failed" stays. Files without a row are reported,
// never deleted. Anything else (complete, stopped, already recovered, a version-1 manifest) is refused. Run it before import: an imported
// dataset is fingerprinted, a later change shows as a mismatch.

#include <cstddef>
#include <map>
#include <string>
#include <vector>

#include "mscal/core/result.hpp"
#include "mscal/devices/device.hpp"

namespace mscal::devices {

struct StreamCheck {
  std::string kind;
  std::size_t rows = 0;               // complete, valid rows kept by recover
  std::size_t truncated_rows = 0;     // incomplete or unparsable rows (a cut last line)
  std::size_t out_of_order = 0;       // time not after the previous row
  std::size_t missing_files = 0;      // row whose file is missing or incomplete
  std::size_t files_without_row = 0;  // files in data/ no row names
  std::size_t stamp_rows = 0;         // device_stamps.csv rows
  long long manifest_written = -1;    // the manifest's count (-1: not stated)
};

struct RecordingCheck {
  fs::path dir;
  std::string schema, state;  // state: "complete" for a version-1 manifest
  std::map<std::string, StreamCheck> streams;
  std::vector<std::string> problems;  // empty: consistent
  bool ok() const { return problems.empty(); }
};

// The recording state the manifest states, "" when the folder has no mscal capture.json; version 1 counts as
// "complete"; "unreadable" when capture.json exists but is not a readable mscal manifest.
std::string capture_state(const fs::path& dir);
// True while a Recorder writes the folder (it holds a flock on mav0/; released when its process ends, also on a
// crash). A folder being recorded is neither checked as interrupted, nor recovered, nor imported.
bool recording_in_progress(const fs::path& dir);
// True when the folder must be recovered before import: state "recording" (and no longer being recorded), or
// "failed" not yet recovered.
bool needs_recovery(const fs::path& dir);

Result<RecordingCheck> check_recording(const fs::path& dir);
// Returns the check after recovery.
Result<RecordingCheck> recover_recording(const fs::path& dir);

}  // namespace mscal::devices
