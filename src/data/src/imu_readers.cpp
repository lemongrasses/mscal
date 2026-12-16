#include "imu_readers.hpp"

#include <fcntl.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <unistd.h>

#include <algorithm>
#include <cmath>
#include <cstring>
#include <fstream>
#include <mutex>
#include <regex>
#include <sstream>

#include "mscal/core/parse.hpp"

namespace mscal::data::detail {
namespace {

// Rows of [t_s, wx, wy, wz, ax, ay, az] held in memory (small files).
using Row = std::array<double, 7>;

// `ns_per_unit`: nanoseconds per unit of the time column (1 for ns, 1e9 for s), exact for these, so
// the absolute origin of ns timestamps (~1.6e18) keeps every digit (a double scale of 1e-9 was ~100 ns off).
// `unusable`: rows after the header that are not a sample, counted so that what is left out can be named.
Result<std::vector<Row>> parse_rows(const fs::path& csv, long double ns_per_unit, std::size_t* unusable,
                                    std::int64_t* origin_ns = nullptr) {
  std::ifstream in(csv);
  if (!in) return make_error("data.not_found", "cannot read '" + csv.string() + "'");
  std::vector<Row> rows;
  std::vector<long double> raw_t;  // ns timestamps (~1e18) need more than double precision before subtraction
  std::string line;
  while (std::getline(in, line)) {
    if (line.find_first_not_of(" \t\r") == std::string::npos || line[0] == '#') continue;
    // Column names come before the first sample; text after it (e.g. "nan" as the time) is a bad row.
    if (rows.empty() && *unusable == 0 && std::isalpha(static_cast<unsigned char>(line[0]))) continue;
    std::replace(line.begin(), line.end(), ',', ' ');
    std::istringstream ss(line);
    Row r{};
    long double t = 0;
    bool ok = static_cast<bool>(ss >> t);
    for (std::size_t k = 1; k < 7; ++k) ok = ok && static_cast<bool>(ss >> r[k]) && std::isfinite(r[k]);
    if (!ok) {
      ++*unusable;
      continue;
    }
    raw_t.push_back(t);
    rows.push_back(r);
  }
  if (rows.empty()) return make_error("data.format", "no IMU rows in '" + csv.string() + "'");
  for (std::size_t i = 0; i < rows.size(); ++i) {
    rows[i][0] = static_cast<double>((raw_t[i] - raw_t.front()) * ns_per_unit / 1e9L);
  }
  if (origin_ns) *origin_ns = static_cast<std::int64_t>(std::llround(raw_t.front() * ns_per_unit));
  return rows;
}

ImuColumns from_rows(const std::vector<Row>& rows, const std::vector<int>& axes, double a, double b) {
  return build_columns(rows.size(), [&](std::size_t i, int c) { return rows[i][static_cast<std::size_t>(c)]; },
                       axes, a, b);
}

// ---------------------------------------------------------------- TUM-VI .npy

class TumViNpyReader final : public DatasetReader {
 public:
  ~TumViNpyReader() override {
    if (map_ && map_ != MAP_FAILED) ::munmap(map_, size_);
  }

  static Result<std::unique_ptr<DatasetReader>> open(const fs::path& file) {
    std::unique_ptr<TumViNpyReader> r(new TumViNpyReader(file));
    MSCAL_TRY(r->map());
    return std::unique_ptr<DatasetReader>(std::move(r));
  }

  std::string reader_id() const override { return "tum_vi_npy"; }
  const fs::path& root() const override { return root_; }
  std::vector<StreamInfo> streams() const override {
    nlohmann::json details = {{"columns", {"t_s", "gyro_x", "gyro_y", "gyro_z", "accel_x", "accel_y", "accel_z", "temperature"}},
                              {"file", file_.filename().string()}};
    if (rows_ > 1) {
      const auto* d = reinterpret_cast<const double*>(static_cast<const char*>(map_) + offset_);
      details["duration_s"] = d[(rows_ - 1) * cols_] - d[0];
    }
    return {StreamInfo{"imu", "imu", rows_, details}};
  }
  Result<std::vector<ImageFrame>> image_frames(const std::string&) const override {
    return make_error("data.stream", "tum_vi_npy has no image streams");
  }
  std::vector<fs::path> files() const override { return {file_}; }
  nlohmann::json time_base() const override {
    return {{"unit", "s"}, {"clock_domain", "unknown"}, {"source", "first column of the .npy rows"}};
  }

  Result<ImuColumns> read_imu(const std::string& stream, const std::vector<int>& axes, double a,
                              double b) const override {
    if (stream != "imu") return make_error("data.stream", "tum_vi_npy has only stream 'imu'");
    const auto* d = reinterpret_cast<const double*>(static_cast<const char*>(map_) + offset_);
    const double t0 = d[0];
    ImuColumns out = build_columns(rows_, [&](std::size_t i, int c) {
      const double v = d[i * cols_ + static_cast<std::size_t>(c)];
      return c == 0 ? v - t0 : v;
    }, axes, a, b);
    if (cols_ >= 8) {  // temperature range (sampled) for the record
      double lo = 1e300, hi = -1e300;
      for (std::size_t i = 0; i < rows_; i += std::max<std::size_t>(1, rows_ / 10000)) {
        lo = std::min(lo, d[i * cols_ + 7]);
        hi = std::max(hi, d[i * cols_ + 7]);
      }
      out.extra["temperature_range"] = {lo, hi};
    }
    std::call_once(scanned_, [&] {  // once per reader: capture reviews read it chunk by chunk
      for (std::size_t i = 0; i < rows_; ++i) {
        const double* row = d + i * cols_;
        if (!std::all_of(row, row + 7, [](double v) { return std::isfinite(v); })) ++unusable_rows_;
      }
    });
    out.unusable_rows = unusable_rows_;
    return out;
  }

 private:
  explicit TumViNpyReader(fs::path file) : file_(std::move(file)), root_(file_) {}  // a dataset that is one file

  Status map() {
    const int fd = ::open(file_.c_str(), O_RDONLY | O_CLOEXEC);
    if (fd < 0) return make_error("data.not_found", "cannot open '" + file_.string() + "'");
    struct stat st {};
    ::fstat(fd, &st);
    size_ = static_cast<std::size_t>(st.st_size);
    map_ = ::mmap(nullptr, size_, PROT_READ, MAP_PRIVATE, fd, 0);
    ::close(fd);
    if (map_ == MAP_FAILED) return make_error("io.error", "mmap failed for '" + file_.string() + "'");
    ::madvise(map_, size_, MADV_SEQUENTIAL);
    const auto* p = static_cast<const unsigned char*>(map_);
    if (size_ < 16 || std::memcmp(p, "\x93NUMPY", 6) != 0) return make_error("data.format", "not a .npy file");
    const int major = p[6];
    std::size_t hlen = 0, hstart = 0;
    if (major == 1) {
      hlen = static_cast<std::size_t>(p[8] | (p[9] << 8));
      hstart = 10;
    } else {
      hlen = static_cast<std::size_t>(p[8] | (p[9] << 8) | (p[10] << 16) | (static_cast<std::size_t>(p[11]) << 24));
      hstart = 12;
    }
    const std::string header(reinterpret_cast<const char*>(p + hstart), hlen);
    offset_ = hstart + hlen;
    if (header.find("'<f8'") == std::string::npos) return make_error("data.format", "npy dtype must be little-endian float64");
    if (header.find("'fortran_order': False") == std::string::npos) return make_error("data.format", "npy must be C order");
    std::smatch m;
    if (!std::regex_search(header, m, std::regex(R"('shape':\s*\((\d+),\s*(\d+)\))"))) {
      return make_error("data.format", "npy shape must be 2-D");
    }
    const auto rows = parse_uint64(m[1].str()), cols = parse_uint64(m[2].str());
    if (!rows || !cols) return make_error("data.format", "npy shape is not a size this build can hold");
    rows_ = *rows;
    cols_ = *cols;
    if (cols_ < 7) return make_error("data.format", "npy needs >= 7 columns (t, gyro xyz, accel xyz)");
    if (offset_ + rows_ * cols_ * sizeof(double) > size_) return make_error("data.format", "npy file is truncated");
    return ok_status();
  }

  fs::path file_, root_;
  mutable std::once_flag scanned_;
  mutable std::size_t unusable_rows_ = 0;
  void* map_ = nullptr;
  std::size_t size_ = 0, offset_ = 0, rows_ = 0, cols_ = 0;
};

// ---------------------------------------------------------------- simple IMU CSV

class ImuCsvReader final : public DatasetReader {
 public:
  static Result<std::unique_ptr<DatasetReader>> open(const fs::path& file) {
    std::size_t unusable = 0;
    auto rows = parse_rows(file, 1e9L, &unusable);
    if (!rows.ok()) return rows.error();
    std::unique_ptr<ImuCsvReader> r(new ImuCsvReader(file));
    r->rows_ = std::move(rows).value();
    r->unusable_rows_ = unusable;
    return std::unique_ptr<DatasetReader>(std::move(r));
  }
  std::string reader_id() const override { return "imu_csv"; }
  const fs::path& root() const override { return root_; }
  std::vector<StreamInfo> streams() const override {
    nlohmann::json details = nlohmann::json::object();
    if (rows_.size() > 1) details["duration_s"] = rows_.back()[0] - rows_.front()[0];
    return {StreamInfo{"imu", "imu", rows_.size(), details}};
  }
  Result<std::vector<ImageFrame>> image_frames(const std::string&) const override {
    return make_error("data.stream", "imu_csv has no image streams");
  }
  std::vector<fs::path> files() const override { return {file_}; }
  nlohmann::json time_base() const override { return {{"unit", "s"}, {"clock_domain", "unknown"}}; }
  Result<ImuColumns> read_imu(const std::string& stream, const std::vector<int>& axes, double a,
                              double b) const override {
    if (stream != "imu") return make_error("data.stream", "imu_csv has only stream 'imu'");
    ImuColumns out = from_rows(rows_, axes, a, b);
    out.unusable_rows = unusable_rows_;
    return out;
  }

 private:
  explicit ImuCsvReader(fs::path file) : file_(std::move(file)), root_(file_) {}  // a dataset that is one file
  fs::path file_, root_;
  std::vector<Row> rows_;
  std::size_t unusable_rows_ = 0;
};

}  // namespace

ImuColumns build_columns(std::size_t n, const std::function<double(std::size_t, int)>& get,
                         const std::vector<int>& axes, double t_start_s, double t_end_s) {
  ImuColumns out;
  out.axes = axes;
  // Sample range [i0, i1) by time (timestamps are expected to increase; checked below).
  std::size_t i0 = 0, i1 = n;
  if (t_start_s > 0) {
    std::size_t lo = 0, hi = n;
    while (lo < hi) {
      const std::size_t mid = (lo + hi) / 2;
      if (get(mid, 0) < t_start_s) lo = mid + 1; else hi = mid;
    }
    i0 = lo;
  }
  if (t_end_s > 0) {
    std::size_t lo = i0, hi = n;
    while (lo < hi) {
      const std::size_t mid = (lo + hi) / 2;
      if (get(mid, 0) <= t_end_s) lo = mid + 1; else hi = mid;
    }
    i1 = lo;
  }
  out.count = i1 > i0 ? i1 - i0 : 0;
  if (out.count < 2) return out;
  out.t_first_s = get(i0, 0);
  out.t_last_s = get(i1 - 1, 0);
  out.dt_mean_s = (out.t_last_s - out.t_first_s) / static_cast<double>(out.count - 1);
  double prev = out.t_first_s, worst = 0;
  for (std::size_t i = i0 + 1; i < i1; ++i) {
    const double t = get(i, 0);
    const double dt = t - prev;
    if (!(dt > 0)) ++out.non_increasing;
    if (dt > 3 * out.dt_mean_s) ++out.gaps;
    out.dt_max_s = std::max(out.dt_max_s, dt);
    worst = std::max(worst, std::abs(dt - out.dt_mean_s));
    prev = t;
  }
  out.dt_max_dev_ratio = out.dt_mean_s > 0 ? worst / out.dt_mean_s : 0;
  out.columns.resize(axes.size());
  for (std::size_t k = 0; k < axes.size(); ++k) {
    auto& col = out.columns[k];
    col.resize(out.count);
    const int c = axes[k] + 1;
    for (std::size_t i = 0; i < out.count; ++i) col[i] = get(i0 + i, c);
  }
  return out;
}

Result<ImuColumns> read_asl_imu_csv(const fs::path& csv, const std::vector<int>& axes, double a, double b) {
  std::int64_t origin = 0;
  std::size_t unusable = 0;
  auto rows = parse_rows(csv, 1.0L, &unusable, &origin);
  if (!rows.ok()) return rows.error();
  ImuColumns out = from_rows(rows.value(), axes, a, b);
  out.origin_ns = origin;
  out.unusable_rows = unusable;
  return out;
}

Result<std::unique_ptr<DatasetReader>> open_tum_vi_npy(const fs::path& file) { return TumViNpyReader::open(file); }
Result<std::unique_ptr<DatasetReader>> open_imu_csv(const fs::path& file) { return ImuCsvReader::open(file); }

}  // namespace mscal::data::detail
