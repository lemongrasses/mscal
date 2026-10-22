#include "mscal/core/fs.hpp"

#include <fcntl.h>
#include <sys/file.h>
#include <unistd.h>

#include <cerrno>
#include <cstring>
#include <fstream>
#include <sstream>

#include "mscal/core/ids.hpp"

namespace mscal {
namespace {

Error io_error(const std::string& what, const fs::path& p) {
  return make_error("io.error", what + " '" + p.string() + "': " + std::strerror(errno));
}

Status write_all(int fd, std::string_view content, const fs::path& p) {
  const char* data = content.data();
  std::size_t left = content.size();
  while (left > 0) {
    const ssize_t n = ::write(fd, data, left);
    if (n < 0) {
      if (errno == EINTR) continue;
      return io_error("write failed", p);
    }
    data += n;
    left -= static_cast<std::size_t>(n);
  }
  return ok_status();
}

}  // namespace

Status fsync_dir(const fs::path& dir) {
  const int fd = ::open(dir.c_str(), O_RDONLY | O_DIRECTORY | O_CLOEXEC);
  if (fd < 0) return io_error("open dir failed", dir);
  const int rc = ::fsync(fd);
  ::close(fd);
  if (rc != 0) return io_error("fsync dir failed", dir);
  return ok_status();
}

Status write_file_atomic(const fs::path& path, std::string_view content) {
  const fs::path dir = path.parent_path().empty() ? fs::path(".") : path.parent_path();
  std::error_code ec;
  fs::create_directories(dir, ec);
  const fs::path tmp = dir / ("." + path.filename().string() + "." + new_id("tmp") + ".tmp");
  const int fd = ::open(tmp.c_str(), O_WRONLY | O_CREAT | O_EXCL | O_CLOEXEC, 0644);
  if (fd < 0) return io_error("create temp failed", tmp);
  Status w = write_all(fd, content, tmp);
  if (w.ok() && ::fsync(fd) != 0) w = io_error("fsync failed", tmp);
  ::close(fd);
  if (!w.ok()) {
    ::unlink(tmp.c_str());
    return w;
  }
  if (::rename(tmp.c_str(), path.c_str()) != 0) {
    const Error e = io_error("rename failed", path);
    ::unlink(tmp.c_str());
    return e;
  }
  return fsync_dir(dir);
}

Status write_file_new(const fs::path& path, std::string_view content) {
  if (fs::exists(path)) {
    return make_error("store.immutable", "refusing to overwrite '" + path.string() + "'");
  }
  return write_file_atomic(path, content);
}

Status append_line_durable(const fs::path& path, std::string_view line) {
  std::error_code ec;
  fs::create_directories(path.parent_path(), ec);
  const int fd = ::open(path.c_str(), O_WRONLY | O_CREAT | O_APPEND | O_CLOEXEC, 0644);
  if (fd < 0) return io_error("open for append failed", path);
  std::string buf(line);
  buf.push_back('\n');
  Status w = write_all(fd, buf, path);
  if (w.ok() && ::fsync(fd) != 0) w = io_error("fsync failed", path);
  ::close(fd);
  return w;
}

Result<std::string> read_file(const fs::path& path) {
  std::ifstream in(path, std::ios::binary);
  if (!in) return make_error("io.not_found", "cannot read '" + path.string() + "'");
  std::ostringstream ss;
  ss << in.rdbuf();
  return ss.str();
}

Result<FileLock> FileLock::acquire(const fs::path& lock_path) {
  const int fd = ::open(lock_path.c_str(), O_RDWR | O_CREAT | O_CLOEXEC, 0644);
  if (fd < 0) return io_error("open lock failed", lock_path);
  if (::flock(fd, LOCK_EX | LOCK_NB) != 0) {
    ::close(fd);
    return make_error("store.locked",
                      "workspace is in use by another mscal process ('" + lock_path.string() + "')");
  }
  const std::string pid = std::to_string(::getpid()) + "\n";
  if (::ftruncate(fd, 0) == 0) (void)!::write(fd, pid.data(), pid.size());
  return FileLock(fd);
}

FileLock::FileLock(FileLock&& other) noexcept : fd_(other.fd_) { other.fd_ = -1; }

FileLock& FileLock::operator=(FileLock&& other) noexcept {
  if (this != &other) {
    if (fd_ >= 0) ::close(fd_);
    fd_ = other.fd_;
    other.fd_ = -1;
  }
  return *this;
}

FileLock::~FileLock() {
  if (fd_ >= 0) ::close(fd_);  // closing releases the flock
}

}  // namespace mscal
