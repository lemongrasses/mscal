#pragma once

#include <filesystem>
#include <string>
#include <string_view>

#include "mscal/core/result.hpp"

namespace mscal {

namespace fs = std::filesystem;

// Crash-safe replace: write to a temp file in the same directory, fsync it,
// rename over `path`, then fsync the directory. Readers see the old or the new
// content, never a partial file.
Status write_file_atomic(const fs::path& path, std::string_view content);

// Write only if `path` does not exist yet (used for immutable records).
Status write_file_new(const fs::path& path, std::string_view content);

// Append one line (a trailing '\n' is added) and fsync.
Status append_line_durable(const fs::path& path, std::string_view line);

Result<std::string> read_file(const fs::path& path);

Status fsync_dir(const fs::path& dir);

// Exclusive advisory lock (flock) on a lock file; released on destruction or
// automatically by the kernel if the process dies.
class FileLock {
 public:
  static Result<FileLock> acquire(const fs::path& lock_path);
  FileLock(FileLock&& other) noexcept;
  FileLock& operator=(FileLock&& other) noexcept;
  FileLock(const FileLock&) = delete;
  FileLock& operator=(const FileLock&) = delete;
  ~FileLock();

 private:
  explicit FileLock(int fd) : fd_(fd) {}
  int fd_ = -1;
};

}  // namespace mscal
