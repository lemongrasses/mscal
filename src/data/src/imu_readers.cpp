#include "imu_readers.hpp"

#include <fcntl.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <unistd.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <deque>
#include <fstream>
#include <mutex>
#include <regex>
#include <sstream>
#include <unordered_map>

#include "mscal/core/parse.hpp"

namespace mscal::data::detail {
namespace {

// Rows of [t_s, wx, wy, wz, ax, ay, az] held in memory (small files).
using Row = std::array<double, 7>;

// `ns_per_unit`: nanoseconds per unit of the time column (1 for ns, 1e9 for s), exact for these, so
// the absolute origin of ns timestamps (~1.6e18) keeps every digit (a double scale of 1e-9 was ~100 ns off).
// `unusable`: rows after the header that are not a sample, as build_columns takes them.
Result<std::vector<Row>> parse_rows(const fs::path& csv, long double ns_per_unit, std::vector<std::size_t>* unusable,
                                    std::int64_t* origin_ns = nullptr, std::vector<std::int64_t>* times_ns = nullptr) {
  std::ifstream in(csv);
  if (!in) return make_error("data.not_found", "cannot read '" + csv.string() + "'");
  std::vector<Row> rows;
  std::vector<long double> raw_t;  // ns timestamps (~1e18) need more than double precision before subtraction
  std::string line;
  while (std::getline(in, line)) {
    if (line.find_first_not_of(" \t\r") == std::string::npos || line[0] == '#') continue;
    // Column names come before the first sample; text after it (e.g. "nan" as the time) is a bad row.
    if (rows.empty() && unusable->empty() && std::isalpha(static_cast<unsigned char>(line[0]))) continue;
    std::replace(line.begin(), line.end(), ',', ' ');
    std::istringstream ss(line);
    Row r{};
    long double t = 0;
    bool ok = static_cast<bool>(ss >> t);
    for (std::size_t k = 1; k < 7; ++k) ok = ok && static_cast<bool>(ss >> r[k]) && std::isfinite(r[k]);
    if (!ok) {
      unusable->push_back(rows.size());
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
  if (times_ns) {
    for (const long double t : raw_t) times_ns->push_back(static_cast<std::int64_t>(std::llround(t * ns_per_unit)));
  }
  return rows;
}

ImuColumns from_rows(const std::vector<Row>& rows, const std::vector<std::size_t>& unusable, const std::vector<int>& axes,
                     double a, double b, const std::vector<double>& device = {}) {
  std::function<double(std::size_t)> device_t;
  if (!device.empty()) device_t = [&](std::size_t i) { return device[i]; };
  return build_columns(rows.size(), [&](std::size_t i, int c) { return rows[i][static_cast<std::size_t>(c)]; },
                       axes, a, b, unusable, device_t);
}

double quantile(std::vector<double>& v, double q) {
  const auto at = v.begin() + static_cast<std::ptrdiff_t>(q * static_cast<double>(v.size()));
  std::nth_element(v.begin(), at, v.end());
  return *at;
}

// Whether the device's clock can say what was lost: it runs, at the pace of the host's, and does not step. The rig's IMU
// repeats one stamp until it has satellite time, and its time jumps when it gets it: neither is a loss.
bool clock_runs(const std::vector<Row>& rows, const std::vector<double>& device) {
  const std::size_t n = device.size();
  if (n < 10) return false;
  std::vector<double> dt;
  for (std::size_t i = 1; i < n; ++i) {
    if (!(device[i] > device[i - 1])) return false;
    dt.push_back(device[i] - device[i - 1]);
  }
  const double host_span = rows.back()[0] - rows.front()[0];
  if (std::abs(device.back() - device.front() - host_span) > 0.5 + 0.01 * host_span) return false;
  const double usual = quantile(dt, 0.5);
  // How late a sample came is known but for a constant. Where the host saw the pause too, samples were lost. Where it did
  // not, they were lost among samples that came late together, or the clock stepped: then the least late samples after
  // it differ from those before by the step. Long enough to outlast a queue that empties, short enough for the drift.
  constexpr double kAround = 10.0, kDrift = 0.002;
  const auto late = [&](std::size_t i) { return rows[i][0] - device[i]; };
  std::vector<double> before(n), after(n);
  std::deque<std::size_t> least;  // candidates for the least late sample within kAround, the least late first
  const auto slide = [&](std::size_t i, std::vector<double>& out) {
    while (!least.empty() && late(least.back()) >= late(i)) least.pop_back();
    least.push_back(i);
    while (std::abs(device[least.front()] - device[i]) > kAround) least.pop_front();
    out[i] = late(least.front());
  };
  for (std::size_t i = 0; i < n; ++i) slide(i, before);
  least.clear();
  for (std::size_t i = n; i-- > 0;) slide(i, after);
  for (std::size_t i = 0; i + 1 < n; ++i) {
    const double lost = device[i + 1] - device[i] - usual;
    if (!(lost > 0.5 * usual) || late(i) - late(i + 1) <= 0.5 * lost) continue;
    const double moved = before[i] - after[i + 1];
    if (moved > std::max(0.5 * lost, kDrift) && moved < 1.5 * lost + kDrift) return false;  // by more: a queue that empties
  }
  return true;
}

// The device's own time of each row [s after the first], from the device_stamps.csv of an mscal recording; empty when
// there is none for some row or its clock cannot be used.
std::vector<double> device_times(const fs::path& stamps, const std::vector<std::int64_t>& written, const std::vector<Row>& rows) {
  std::ifstream in(stamps);
  if (!in) return {};
  std::unordered_map<std::int64_t, std::int64_t> device;  // by the time in data.csv: rows without a usable sample are not in `rows`
  std::string line;
  while (std::getline(in, line)) {
    const auto a = line.find(','), b = a == std::string::npos ? a : line.find(',', a + 1);
    if (line.empty() || line[0] == '#' || b == std::string::npos) continue;
    const auto w = parse_int64(line.substr(0, a)), d = parse_int64(line.substr(a + 1, b - a - 1));
    if (w && d) device.emplace(*w, *d);
  }
  std::vector<double> out;
  std::int64_t first = 0;
  for (const std::int64_t t : written) {
    const auto it = device.find(t);
    if (it == device.end()) return {};
    if (out.empty()) first = it->second;
    out.push_back(static_cast<double>(it->second - first) * 1e-9);
  }
  if (!clock_runs(rows, out)) return {};
  return out;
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
      if (const double s = d[(rows_ - 1) * cols_] - d[0]; std::isfinite(s)) details["duration_s"] = s;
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
    std::call_once(scanned_, [&] {  // once per reader: capture reviews read it chunk by chunk
      for (std::size_t i = 0; i < rows_; ++i) {
        const double* row = d + i * cols_;
        if (!std::all_of(row, row + 7, [](double v) { return std::isfinite(v); })) bad_.push_back(i);
      }
      if (bad_.empty()) return;  // the usual case needs no index
      good_.reserve(rows_ - bad_.size());
      for (std::size_t i = 0, k = 0; i < rows_; ++i) {
        if (k < bad_.size() && bad_[k] == i) bad_[k++] = good_.size();  // from here: the usable rows before it
        else good_.push_back(i);
      }
    });
    const std::size_t n = bad_.empty() ? rows_ : good_.size();
    if (n == 0) return make_error("data.format", "no usable IMU rows in '" + file_.string() + "'");
    const auto at = [&](std::size_t i) { return d + (bad_.empty() ? i : good_[i]) * cols_; };
    const double t0 = at(0)[0];
    ImuColumns out = build_columns(n, [&](std::size_t i, int c) {
      const double v = at(i)[c];
      return c == 0 ? v - t0 : v;
    }, axes, a, b, bad_);
    if (cols_ >= 8) {  // temperature range (sampled) for the record
      double lo = 1e300, hi = -1e300;
      for (std::size_t i = 0; i < rows_; i += std::max<std::size_t>(1, rows_ / 10000)) {
        lo = std::min(lo, d[i * cols_ + 7]);
        hi = std::max(hi, d[i * cols_ + 7]);
      }
      out.extra["temperature_range"] = {lo, hi};
    }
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
  mutable std::vector<std::size_t> bad_, good_;  // rows without a usable sample; the others, if there are any
  void* map_ = nullptr;
  std::size_t size_ = 0, offset_ = 0, rows_ = 0, cols_ = 0;
};

// ---------------------------------------------------------------- simple IMU CSV

class ImuCsvReader final : public DatasetReader {
 public:
  static Result<std::unique_ptr<DatasetReader>> open(const fs::path& file) {
    std::vector<std::size_t> unusable;
    auto rows = parse_rows(file, 1e9L, &unusable);
    if (!rows.ok()) return rows.error();
    std::unique_ptr<ImuCsvReader> r(new ImuCsvReader(file));
    r->rows_ = std::move(rows).value();
    r->unusable_ = std::move(unusable);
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
    return from_rows(rows_, unusable_, axes, a, b);
  }

 private:
  explicit ImuCsvReader(fs::path file) : file_(std::move(file)), root_(file_) {}  // a dataset that is one file
  fs::path file_, root_;
  std::vector<Row> rows_;
  std::vector<std::size_t> unusable_;
};

// nominal_dt_s, loss_interval_s, missing_samples and lost_gaps of `out` (count and unusable_rows set). `t(i)`: the
// sample's time, on the clock that tells what was lost. `row(i)`: its place among all rows, the unusable ones included.
// `lost(i)`: samples are missing between i and i + 1.
void measure_loss(const std::function<double(std::size_t)>& t, const std::function<std::size_t(std::size_t)>& row, ImuColumns& out,
                  const std::function<void(std::size_t)>& lost = {}) {
  const std::size_t intervals = out.count - 1;
  const double mean = (t(intervals) - t(0)) / static_cast<double>(intervals);
  if (!(mean > 0)) return;
  const std::size_t step = intervals / 1000000 + 1;  // recordings reach 80 million rows: an even sample of them
  std::vector<double> dt;
  for (std::size_t i = 0; i < intervals; i += step) dt.push_back((t(i + 1) - t(i)) / static_cast<double>(row(i + 1) - row(i)));
  // The sample interval is the one the others are multiples of: the median, or the shortest tenth when so many
  // samples are lost that the median is already two of them.
  double nominal = 0;
  bool regular = false;
  const auto share = [&](const std::function<bool(double)>& is) {
    return static_cast<double>(std::count_if(dt.begin(), dt.end(), is)) / static_cast<double>(dt.size());
  };
  for (const double q : {0.5, 0.1}) {
    nominal = quantile(dt, q);
    regular = nominal > 0 && share([&](double d) {
                const double k = std::round(d / nominal);
                return k >= 1 && std::abs(d / nominal - k) <= 0.35;
              }) >= 0.9;
    if (regular) break;
  }
  // The interval between the gaps, for gaps that come in every second. The time right after a gap, as long as the
  // gap, is left out: samples that were only late arrive then. Counted in blocks of fixed length, because spans from
  // one sample to another would count one end too many. 0: the gaps leave too little, as with bursts.
  const auto between_gaps = [&] {
    double time = 0;
    std::size_t n = 0;
    const auto add = [&](double from, std::size_t first, std::size_t last) {
      const double blocks = std::floor((t(last) - from) / kImuGapS);
      if (blocks < 1) return;
      time += blocks * kImuGapS;
      for (std::size_t k = first; k <= last && t(k) < from + blocks * kImuGapS; ++k) n += t(k) >= from ? 1 : 0;
    };
    std::size_t first = 0;
    double from = t(0);
    for (std::size_t i = 0; i < intervals; ++i) {
      const double d = t(i + 1) - t(i);
      if (d <= kImuGapS) continue;
      add(from, first, i);
      first = i + 1, from = t(i + 1) + d;
    }
    add(from, first, intervals);
    return n > 0 && time >= std::max(1.0, 0.1 * (t(intervals) - t(0))) ? time / static_cast<double>(n) : 0.0;
  };
  // The median interval at the rate over 1 s, so that a long pause does not count into it.
  const auto by_rate = [&] {
    std::vector<double> means;
    std::size_t with_gap = 0;
    bool gap = false;
    for (std::size_t i = 0, j = 0; j < out.count; ++j) {
      gap = gap || (j > 0 && t(j) - t(j - 1) > kImuGapS);
      if (t(j) - t(i) < 1.0) continue;
      means.push_back((t(j) - t(i)) / static_cast<double>(row(j) - row(i)));
      with_gap += gap ? 1 : 0;
      gap = false;
      i = j;
    }
    const double rate = means.empty() ? mean : quantile(means, 0.5);
    if (2 * with_gap <= means.size()) return rate;
    const double between = between_gaps();
    return between > 0 ? std::min(rate, between) : rate;
  };
  if (!regular) {
    nominal = by_rate();
  } else if (mean > 3 * nominal) {
    // Two thirds lost, or samples handed over in bursts: then the short interval is the transport's, it is the same
    // in every second, and intervals of two or three samples, which random loss would leave, hardly occur.
    const double rate = by_rate();
    if (rate > 3 * nominal && share([&](double d) { return d > 1.5 * nominal && d < 3.5 * nominal; }) < 0.01) {
      nominal = rate;
      regular = false;
    }
  }
  out.nominal_dt_s = nominal;
  out.loss_interval_s = regular ? 1.5 * nominal : std::max(3 * nominal, kImuGapS);
  double missing = 0;
  std::size_t counted = 0;  // samples before this one are accounted for
  for (std::size_t i = 0; i < intervals; ++i) {
    const double d = t(i + 1) - t(i);
    if (d > kImuGapS) ++out.lost_gaps, out.lost_gap_max_s = std::max(out.lost_gap_max_s, d);
    if (d > out.loss_interval_s && lost) lost(i);
    if (d <= out.loss_interval_s || i < counted) continue;
    if (regular) {
      missing += std::round(d / nominal) - 1;
      continue;
    }
    // In bursts a long interval may only be late: what is lost is what the second after it did not bring either.
    // The second ends where a burst does (the next long interval, if one comes within another second), as it began.
    std::size_t j = i + 1;
    while (j + 1 < out.count && t(j) - t(i + 1) < 1.0) ++j;
    std::size_t e = j;
    while (e + 1 < out.count && t(e + 1) - t(e) <= out.loss_interval_s && t(e) - t(j) < 1.0) ++e;
    if (e + 1 == out.count || t(e + 1) - t(e) > out.loss_interval_s) j = e;
    missing += std::max(0.0, std::round((t(j) - t(i)) / nominal - static_cast<double>(j - i)));
    counted = j;
  }
  out.missing_samples = std::max(out.unusable_rows, static_cast<std::size_t>(std::max(0.0, missing)));
}

}  // namespace

ImuColumns build_columns(std::size_t n, const std::function<double(std::size_t, int)>& get,
                         const std::vector<int>& axes, double t_start_s, double t_end_s,
                         const std::vector<std::size_t>& unusable, const std::function<double(std::size_t)>& device_t) {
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
  // A row between two ranges counts in the later one, so the counts of adjoining ranges add up.
  for (const std::size_t p : unusable) out.unusable_rows += (p >= i0 && p < i1) || (p == n && i1 == n) ? 1 : 0;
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
    if (dt > kImuGapS) ++out.long_gaps;
    out.dt_max_s = std::max(out.dt_max_s, dt);
    worst = std::max(worst, std::abs(dt - out.dt_mean_s));
    prev = t;
  }
  out.dt_max_dev_ratio = out.dt_mean_s > 0 ? worst / out.dt_mean_s : 0;
  const auto row = [&](std::size_t i) {
    return unusable.empty() ? i : i + static_cast<std::size_t>(std::upper_bound(unusable.begin(), unusable.end(), i0 + i) - unusable.begin());
  };
  out.device_clock = static_cast<bool>(device_t);
  if (out.device_clock) {
    measure_loss([&](std::size_t i) { return device_t(i0 + i); }, row, out,
                 [&](std::size_t i) { out.lost_between.emplace_back(get(i0 + i, 0), get(i0 + i + 1, 0)); });
  } else {
    measure_loss([&](std::size_t i) { return get(i0 + i, 0); }, row, out);
  }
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
  std::vector<std::size_t> unusable;
  std::vector<std::int64_t> written;
  auto rows = parse_rows(csv, 1.0L, &unusable, &origin, &written);
  if (!rows.ok()) return rows.error();
  ImuColumns out = from_rows(rows.value(), unusable, axes, a, b, device_times(csv.parent_path() / "device_stamps.csv", written, rows.value()));
  out.origin_ns = origin;
  return out;
}

Result<std::unique_ptr<DatasetReader>> open_tum_vi_npy(const fs::path& file) { return TumViNpyReader::open(file); }
Result<std::unique_ptr<DatasetReader>> open_imu_csv(const fs::path& file) { return ImuCsvReader::open(file); }

}  // namespace mscal::data::detail

namespace mscal::data {

std::string ImuColumns::loss_note() const {
  std::string s;
  char b[160];
  const auto add = [&] { s += (s.empty() ? "" : "; ") + std::string(b); };
  if (unusable_rows) {
    std::snprintf(b, sizeof(b), "%zu IMU rows hold no usable sample (missing or non-finite values)", unusable_rows);
    add();
  }
  if (missing_samples > unusable_rows) {
    std::snprintf(b, sizeof(b), "about %zu of %zu IMU samples are missing (%.2g %%)", missing_samples, count + missing_samples,
                  100 * missing_ratio());
    add();
  }
  if (lost_gaps) {
    std::snprintf(b, sizeof(b), "%zu IMU gaps over %.0f ms, the longest %.2f s", lost_gaps, kImuGapS * 1e3, lost_gap_max_s);
    add();
  }
  return s;
}

}  // namespace mscal::data
