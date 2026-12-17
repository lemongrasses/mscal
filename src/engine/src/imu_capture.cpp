#include "mscal/engine/imu_capture.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>

#include "mscal/data/dataset_reader.hpp"
#include "mscal/engine/engine.hpp"

namespace mscal::engine {
namespace {

using model::Json;

constexpr double kWindowS = 1.0;
constexpr double kChunkS = 600.0;  // read in chunks: static recordings can be hours long

double percentile(std::vector<double> v, double q) {
  if (v.empty()) return 0;
  const auto k = static_cast<std::size_t>(q * static_cast<double>(v.size() - 1));
  std::nth_element(v.begin(), v.begin() + static_cast<std::ptrdiff_t>(k), v.end());
  return v[k];
}

std::string human(double s) {
  char b[48];
  if (s < 600) std::snprintf(b, sizeof(b), "%.0f s", s);
  else if (s < 7200) std::snprintf(b, sizeof(b), "%.0f min", s / 60);
  else std::snprintf(b, sizeof(b), "%.1f h", s / 3600);
  return b;
}

}  // namespace

struct ImuCaptureSession::Impl {
  std::string dataset_id, stream;
  std::vector<ImuWindow> windows;
  std::string loss_note;  // what the stream lost
  double length_s = 0, rate_hz = 0, jitter = 0, gravity = 0;
  double required_s = 7200, jitter_limit = 0.2, gravity_limit = 0.3;
};

ImuCaptureSession::ImuCaptureSession(std::unique_ptr<Impl> impl) : impl_(std::move(impl)) {}
ImuCaptureSession::~ImuCaptureSession() = default;

Result<std::unique_ptr<ImuCaptureSession>> ImuCaptureSession::open(Engine& engine, const std::string& dataset_id,
                                                                   const std::string& stream, const model::Task* task) {
  auto impl = std::make_unique<Impl>();
  auto d = engine.store().dataset(dataset_id);
  if (!d.ok()) return d.error();
  impl->dataset_id = dataset_id;
  auto reader = data::open_reader(d.value().reader, engine.store().resolve_dataset_path(d.value()));
  if (!reader.ok()) return reader.error();
  impl->stream = stream;
  if (impl->stream.empty()) {
    for (const auto& s : reader.value()->streams()) {
      if (s.kind == "imu") {
        impl->stream = s.name;
        break;
      }
    }
  }
  if (impl->stream.empty()) return make_error("capture.input", "the dataset has no IMU stream");
  // Thresholds of the existing checks: the task's acceptance settings, else the defaults.
  if (auto algo = engine.registry().algorithm("imu_noise.allan")) {
    auto thr = [&](const char* id, double fallback) {
      if (task && task->acceptance.thresholds.contains(id) && task->acceptance.thresholds[id].is_number()) {
        return task->acceptance.thresholds[id].get<double>();
      }
      const auto* c = algorithms::find_check(algo->info(), id);
      return c && c->default_threshold.is_number() ? c->default_threshold.get<double>() : fallback;
    };
    impl->required_s = thr("duration_s", 7200);
    impl->jitter_limit = thr("rate_jitter", 0.2);
    impl->gravity_limit = thr("static_gravity_deviation", 0.3);
  }
  // The timing of the whole stream: an interval over loss_interval_s lost samples (KI-11).
  auto whole = reader.value()->read_imu(impl->stream, {});
  if (!whole.ok()) return whole.error();
  const double end_s = whole.value().t_last_s, loss_s = whole.value().loss_interval_s;
  impl->loss_note = whole.value().loss_note();
  // 1 s windows over the whole recording, chunk by chunk.
  std::vector<double> norms_sample;  // |a| of a subsample, for the median
  std::vector<std::pair<double, double>> lost;  // intervals with missing samples
  double prev = -1;
  std::size_t samples = 0;
  for (double t = 0; t <= end_s; t += kChunkS) {
    auto cols = reader.value()->read_imu(impl->stream, {-1, 0, 1, 2, 3, 4, 5}, t, t + kChunkS);
    if (!cols.ok()) return cols.error();
    const auto& c = cols.value();
    if (c.columns.empty()) continue;  // a pause as long as a chunk
    samples += c.count;
    impl->jitter = std::max(impl->jitter, c.dt_max_dev_ratio);
    impl->length_s = std::max(impl->length_s, c.t_last_s);
    const auto& ts = c.columns[0];
    for (const double v : ts) {
      if (prev >= 0 && loss_s > 0 && v - prev > loss_s) lost.emplace_back(prev, v);
      prev = v;
    }
    std::size_t i = 0;
    while (i < c.count) {
      const double w0 = std::floor(ts[i] / kWindowS) * kWindowS;
      double sum[6] = {}, sq[6] = {}, n = 0, an = 0, an2 = 0;
      std::size_t j = i;
      for (; j < c.count && ts[j] < w0 + kWindowS; ++j) {
        for (int a = 0; a < 6; ++a) {
          const double v = c.columns[static_cast<std::size_t>(a + 1)][j];
          sum[a] += v, sq[a] += v * v;
        }
        const double norm = std::sqrt(c.columns[4][j] * c.columns[4][j] + c.columns[5][j] * c.columns[5][j] +
                                      c.columns[6][j] * c.columns[6][j]);
        an += norm, an2 += norm * norm, n += 1;
        if (j % 50 == 0) norms_sample.push_back(norm);
      }
      if (n >= 3) {
        ImuWindow w;
        w.t0_s = w0;
        w.t1_s = w0 + kWindowS;
        for (int a = 0; a < 3; ++a) w.gyro_spread = std::max(w.gyro_spread, std::sqrt(std::max(0.0, sq[a] / n - sum[a] * sum[a] / (n * n))));
        w.accel_spread = std::sqrt(std::max(0.0, an2 / n - an * an / (n * n)));
        w.accel_offset = an / n;  // mean |a| for now; offset from the median below
        impl->windows.push_back(w);
      }
      i = j;
    }
  }
  if (impl->windows.empty()) return make_error("capture.input", "stream '" + impl->stream + "' has too few IMU samples");
  impl->rate_hz = impl->length_s > 0 ? static_cast<double>(samples - 1) / impl->length_s : 0;
  impl->gravity = percentile(norms_sample, 0.5);
  // At rest: |a| near the median, and spreads near the quietest level of this sensor (its noise floor).
  std::vector<double> gs, as;
  for (const auto& w : impl->windows) gs.push_back(w.gyro_spread), as.push_back(w.accel_spread);
  const double g_floor = percentile(gs, 0.1), a_floor = percentile(as, 0.1);
  for (auto& w : impl->windows) {
    w.accel_offset = std::abs(w.accel_offset - impl->gravity);
    w.still = w.accel_offset <= impl->gravity_limit && w.gyro_spread <= std::max(4 * g_floor, g_floor + 0.002) &&
              w.accel_spread <= std::max(4 * a_floor, a_floor + 0.01);
  }
  for (std::size_t i = 0, k = 0; i < impl->windows.size(); ++i) {
    auto& w = impl->windows[i];
    while (k < lost.size() && lost[k].second <= w.t0_s) ++k;
    w.lossy = k < lost.size() && lost[k].first < w.t1_s;
  }
  return std::unique_ptr<ImuCaptureSession>(new ImuCaptureSession(std::move(impl)));
}

const std::string& ImuCaptureSession::dataset_id() const { return impl_->dataset_id; }
const std::string& ImuCaptureSession::stream() const { return impl_->stream; }
double ImuCaptureSession::length_s() const { return impl_->length_s; }
const std::vector<ImuWindow>& ImuCaptureSession::windows() const { return impl_->windows; }

ImuCaptureStatus ImuCaptureSession::status(double up_to_s) const {
  ImuCaptureStatus st;
  st.position_s = std::min(up_to_s, impl_->length_s);
  st.length_s = impl_->length_s;
  st.required_s = impl_->required_s;
  st.rate_hz = impl_->rate_hz;
  st.jitter_ratio = impl_->jitter;
  st.jitter_limit = impl_->jitter_limit;
  st.gravity_m_s2 = impl_->gravity;
  st.gravity_limit_m_s2 = impl_->gravity_limit;
  double run_start = -1, run_end = -1, moving_s = 0;
  for (const auto& w : impl_->windows) {
    if (w.t1_s > st.position_s + 1e-9) break;
    if (w.lossy) st.lossy_s += w.t1_s - w.t0_s;
    if (w.still) st.still_s += w.t1_s - w.t0_s;
    if (w.still && !w.lossy) {
      if (run_start < 0 || w.t0_s > run_end + 1e-9) run_start = w.t0_s;  // windows without samples are not listed
      run_end = w.t1_s;
      if (w.t1_s - run_start > st.longest_still_s) {
        st.longest_still_s = w.t1_s - run_start;
        st.longest_start_s = run_start;
        st.longest_end_s = w.t1_s;
      }
    } else {
      run_start = -1;
      if (!w.still) moving_s += w.t1_s - w.t0_s;
    }
  }
  st.enough = st.longest_still_s >= st.required_s;
  // What to do, in the user's terms.
  if (st.enough) {
    st.hints.push_back("The longest segment at rest (" + human(st.longest_still_s) + ") meets the " + human(st.required_s) +
                       " of the duration check: calibrate over it.");
  } else {
    st.hints.push_back("Longest segment at rest so far: " + human(st.longest_still_s) + " of the " + human(st.required_s) +
                       " needed; keep the IMU still and record longer.");
  }
  if (moving_s > 0) st.hints.push_back("Motion or vibration in " + human(moving_s) + " of the recording: those parts cannot be used.");
  if (!impl_->loss_note.empty()) {
    st.hints.push_back("IMU: " + impl_->loss_note + (st.lossy_s > 0 ? ". Samples are missing in " + human(st.lossy_s) +
                                                                          " of the recording: those parts cannot be used." : "."));
  }
  if (st.jitter_ratio > st.jitter_limit) {
    char b[160];
    std::snprintf(b, sizeof(b), "Sample timing is irregular (max deviation %.2f of the interval, limit %.2f): check the driver.",
                  st.jitter_ratio, st.jitter_limit);
    st.hints.push_back(b);
  }
  if (std::abs(st.gravity_m_s2 - 9.81) > st.gravity_limit_m_s2) {
    char b[160];
    std::snprintf(b, sizeof(b), "The accelerometer reads %.2f m/s^2 at rest (not ~9.81): check units and scale.", st.gravity_m_s2);
    st.hints.push_back(b);
  }
  return st;
}

Json ImuCaptureSession::task_settings(const Json& base) const {
  Json s = base.is_object() ? base : Json::object();
  const auto st = status();
  s["stream"] = impl_->stream;
  s["start_s"] = st.longest_start_s;
  s["end_s"] = st.longest_end_s;
  return s;
}

}  // namespace mscal::engine
