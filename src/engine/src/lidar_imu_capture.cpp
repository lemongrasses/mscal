#include "mscal/engine/lidar_imu_capture.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>

#include <opencv2/core.hpp>

#include "camera_imu/imu_support.hpp"      // PairSupport: the share of pairs the check looks at (private)
#include "camera_imu/rotation_offset.hpp"  // GyroSeries: the gyro means the run uses (private)
#include "mscal/data/dataset_reader.hpp"
#include "mscal/engine/engine.hpp"

namespace mscal::engine {
namespace {

constexpr double kAccStepS = 0.05;  // as lidar_imu's angular_acceleration_excitation
constexpr const char* kAlgorithm = "lidar_imu.odometry_alignment";

// sqrt of the eigenvalues of a second moment, smallest first.
std::array<double, 3> sqrt_eigen(const cv::Matx33d& M) {
  cv::Mat ev;
  cv::eigen(cv::Mat(M), ev);  // descending
  return {std::sqrt(std::max(0.0, ev.at<double>(2))), std::sqrt(std::max(0.0, ev.at<double>(1))),
          std::sqrt(std::max(0.0, ev.at<double>(0)))};
}

}  // namespace

struct LidarImuCaptureSession::Impl {
  std::string dataset_id;
  std::vector<data::CloudFrame> frames;
  std::vector<double> scan_t;  // seconds on the IMU stream's time base
  double min_range = 1.0, max_range = 60.0;
  bool clocks_known = true;
  double imu_first = 0, imu_last = 0;
  double required = 0.2, required_acc = 0.2, required_support = 0.5;
  std::string loss_note;  // what the IMU stream lost
  // Prefix sums: rot[k] over the scan pairs (j-1, j) for j <= k; acc[j] over the first j windows.
  std::vector<cv::Matx33d> rot;
  std::vector<std::size_t> rot_n, gap_n;
  std::vector<cv::Matx33d> acc;
  std::vector<double> acc_end;  // end time of each window
};

LidarImuCaptureSession::LidarImuCaptureSession(std::unique_ptr<Impl> impl) : impl_(std::move(impl)) {}
LidarImuCaptureSession::~LidarImuCaptureSession() = default;

Result<std::unique_ptr<LidarImuCaptureSession>> LidarImuCaptureSession::open(Engine& engine, const std::string& dataset_id,
                                                                             const std::string& lidar_stream,
                                                                             const std::string& imu_stream,
                                                                             const model::Json& settings, const model::Task* task) {
  auto impl = std::make_unique<Impl>();
  impl->dataset_id = dataset_id;
  auto d = engine.store().dataset(dataset_id);
  if (!d.ok()) return d.error();
  auto reader = data::open_reader(d.value().reader, engine.store().resolve_dataset_path(d.value()));
  if (!reader.ok()) return reader.error();
  auto frames = reader.value()->cloud_frames(lidar_stream);
  if (!frames.ok()) return frames.error();
  impl->frames = std::move(frames).value();
  const int max_scans = settings.is_object() ? settings.value("max_scans", 0) : 0;
  if (max_scans > 0 && impl->frames.size() > static_cast<std::size_t>(max_scans)) impl->frames.resize(static_cast<std::size_t>(max_scans));
  if (impl->frames.empty()) return make_error("capture.input", "LiDAR stream '" + lidar_stream + "' has no scans");
  if (settings.is_object()) {
    impl->min_range = settings.value("min_range_m", 1.0);
    impl->max_range = settings.value("max_range_m", 60.0);
  }
  auto cols = reader.value()->read_imu(imu_stream, {-1, 0, 1, 2});
  if (!cols.ok()) return cols.error();
  const auto& c = cols.value();
  if (c.count < 10) return make_error("capture.input", "IMU stream '" + imu_stream + "' has too few samples");
  impl->loss_note = c.loss_note();
  impl->clocks_known = c.origin_ns != 0 && impl->frames.front().timestamp_ns != 0;
  for (const auto& f : impl->frames) impl->scan_t.push_back(static_cast<double>(f.timestamp_ns - c.origin_ns) * 1e-9);
  const auto& t = c.columns[0];
  impl->imu_first = t.front(), impl->imu_last = t.back();
  std::vector<cv::Vec3d> w(c.count);
  for (std::size_t i = 0; i < c.count; ++i) w[i] = {c.columns[1][i], c.columns[2][i], c.columns[3][i]};
  const algorithms::camera_imu::GyroSeries gyro(t, std::move(w));
  const auto mean = [&](double a, double b) { return gyro.mean(a, b); };
  // Rotation: mean rate between consecutive scans the IMU covers.
  impl->rot.assign(impl->frames.size(), cv::Matx33d::zeros());
  impl->rot_n.assign(impl->frames.size(), 0);
  impl->gap_n.assign(impl->frames.size(), 0);
  for (std::size_t k = 1; k < impl->frames.size(); ++k) {
    impl->rot[k] = impl->rot[k - 1], impl->rot_n[k] = impl->rot_n[k - 1], impl->gap_n[k] = impl->gap_n[k - 1];
    const double a = impl->scan_t[k - 1], b = impl->scan_t[k];
    if (!impl->clocks_known || !(b > a)) continue;
    algorithms::camera_imu::PairSupport n;
    const bool used = n.add(gyro, a, b);  // as the run: motion across an IMU gap is left out
    impl->gap_n[k] += n.with_gap;
    if (!used) continue;
    const cv::Vec3d m = mean(a, b);
    impl->rot[k] += m * m.t();
    ++impl->rot_n[k];
  }
  // Angular acceleration: differences of gyro means over 0.05 s windows, over the whole IMU stream.
  impl->acc.push_back(cv::Matx33d::zeros());
  for (double a = t.front(); a + 2 * kAccStepS <= t.back(); a += kAccStepS) {
    if (!gyro.covers(a, a + 2 * kAccStepS)) continue;
    const cv::Vec3d v = (mean(a + kAccStepS, a + 2 * kAccStepS) - mean(a, a + kAccStepS)) * (1.0 / kAccStepS);
    impl->acc.push_back(impl->acc.back() + v * v.t());
    impl->acc_end.push_back(a + 2 * kAccStepS);
  }
  // Thresholds of the existing checks: the task's acceptance settings, else the defaults.
  if (auto algo = engine.registry().algorithm(kAlgorithm)) {
    auto thr = [&](const char* id, double fallback) {
      if (task && task->acceptance.thresholds.contains(id) && task->acceptance.thresholds[id].is_number()) {
        return task->acceptance.thresholds[id].get<double>();
      }
      const auto* chk = algorithms::find_check(algo->info(), id);
      return chk && chk->default_threshold.is_number() ? chk->default_threshold.get<double>() : fallback;
    };
    impl->required = thr("rotational_excitation", 0.2);
    impl->required_acc = thr("angular_acceleration_excitation", 0.2);
    impl->required_support = thr("imu_support", 0.5);
  }
  return std::unique_ptr<LidarImuCaptureSession>(new LidarImuCaptureSession(std::move(impl)));
}

const std::string& LidarImuCaptureSession::dataset_id() const { return impl_->dataset_id; }
std::size_t LidarImuCaptureSession::scan_count() const { return impl_->frames.size(); }

Result<LidarScanView> LidarImuCaptureSession::scan(std::size_t index) const {
  if (index >= impl_->frames.size()) return make_error("capture.index", "no scan " + std::to_string(index));
  auto c = data::read_cloud(impl_->frames[index].path);
  if (!c.ok()) return c.error();
  LidarScanView v;
  v.timestamp_ns = impl_->frames[index].timestamp_ns;
  v.points_total = c.value().points.size();
  for (const auto& p : c.value().points) {
    const double r = std::sqrt(static_cast<double>(p[0]) * p[0] + static_cast<double>(p[1]) * p[1] + static_cast<double>(p[2]) * p[2]);
    if (r >= impl_->min_range && r <= impl_->max_range) v.points.push_back({p[0], p[1], p[2]});
  }
  return v;
}

LidarImuCaptureStatus LidarImuCaptureSession::status(std::size_t index) const {
  const auto& im = *impl_;
  LidarImuCaptureStatus st;
  st.scans = im.frames.size();
  st.scan_index = std::min(index, st.scans - 1);
  const bool at_end = st.scan_index + 1 == st.scans;
  st.position_s = im.scan_t[st.scan_index] - im.scan_t.front();
  st.length_s = im.scan_t.back() - im.scan_t.front();
  st.scan_rate_hz = st.length_s > 0 ? static_cast<double>(st.scans - 1) / st.length_s : 0;
  st.required_rad_s = im.required;
  st.required_rad_s2 = im.required_acc;
  st.clocks_known = im.clocks_known;
  if (im.clocks_known) {
    st.overlap_s = std::max(0.0, std::min(im.scan_t.back(), im.imu_last) - std::max(im.scan_t.front(), im.imu_first));
  }
  st.pairs = im.rot_n[st.scan_index];
  st.gap_pairs = im.gap_n[st.scan_index];
  st.required_support = im.required_support;
  const double support = algorithms::camera_imu::PairSupport{st.pairs + st.gap_pairs, st.gap_pairs}.share();
  if (st.pairs > 0) {
    const cv::Matx33d M = im.rot[st.scan_index] * (1.0 / static_cast<double>(st.pairs));
    for (int a = 0; a < 3; ++a) st.rate_rms[static_cast<std::size_t>(a)] = std::sqrt(std::max(0.0, M(a, a)));
    st.excitation = sqrt_eigen(M);
  }
  // Windows that end by the replay position; at the last scan the whole IMU stream, as the run.
  std::size_t windows = im.acc_end.size();
  if (!at_end && im.clocks_known) {
    windows = static_cast<std::size_t>(std::upper_bound(im.acc_end.begin(), im.acc_end.end(), im.scan_t[st.scan_index]) -
                                       im.acc_end.begin());
  }
  if (windows > 0) st.angular_acceleration = sqrt_eigen(im.acc[windows] * (1.0 / static_cast<double>(windows)));
  st.enough = st.clocks_known && st.overlap_s > 0 && st.pairs >= st.required_pairs && support >= st.required_support &&
              st.excitation[0] >= st.required_rad_s &&
              st.angular_acceleration[0] >= st.required_rad_s2;
  // What to do, in the user's terms.
  char b[240];
  if (!st.clocks_known) {
    st.hints.push_back("The IMU or the scans have no absolute times: LiDAR and IMU cannot be matched in time.");
    return st;
  }
  if (st.overlap_s <= 0) st.hints.push_back("LiDAR and IMU timestamps do not overlap: they are on different clocks or from different recordings.");
  if (!im.loss_note.empty()) st.hints.push_back("IMU: " + im.loss_note + ".");
  if (st.gap_pairs > 0) {
    std::snprintf(b, sizeof(b), "The IMU has gaps within %zu of %zu scan pairs so far; the run leaves those out%s", st.gap_pairs,
                  st.pairs + st.gap_pairs, support < st.required_support ? ", and too little is left: check the IMU connection and record again." : ".");
    st.hints.push_back(b);
  }
  if (st.pairs < st.required_pairs) {
    std::snprintf(b, sizeof(b), "%zu scan pairs with IMU data so far; the run needs %zu registered pairs.", st.pairs, st.required_pairs);
    st.hints.push_back(b);
  }
  const char* axis[3] = {"x", "y", "z"};
  for (int a = 0; a < 3; ++a) {
    if (st.pairs > 0 && st.rate_rms[static_cast<std::size_t>(a)] < st.required_rad_s) {
      std::snprintf(b, sizeof(b), "Rotation about the IMU %s axis is %.2f rad/s (needs %.2f): rotate more about %s.", axis[a],
                    st.rate_rms[static_cast<std::size_t>(a)], st.required_rad_s, axis[a]);
      st.hints.push_back(b);
    }
  }
  if (st.pairs > 0 && st.excitation[0] < st.required_rad_s && st.rate_rms[0] >= st.required_rad_s && st.rate_rms[1] >= st.required_rad_s &&
      st.rate_rms[2] >= st.required_rad_s) {
    std::snprintf(b, sizeof(b), "Every axis rotates, but always together (weakest direction %.2f rad/s): rotate about each axis separately too.",
                  st.excitation[0]);
    st.hints.push_back(b);
  }
  if (st.angular_acceleration[0] < st.required_rad_s2) {
    std::snprintf(b, sizeof(b),
                  "Angular acceleration in the weakest direction is %.2f rad/s² (needs %.2f): change the rotation speed and "
                  "direction more often, for the lever arm.",
                  st.angular_acceleration[0], st.required_rad_s2);
    st.hints.push_back(b);
  }
  if (at_end && st.length_s < 30) {
    std::snprintf(b, sizeof(b), "The recording is %.0f s long; the guidance for this kind is 30 s or more.", st.length_s);
    st.hints.push_back(b);
  }
  st.hints.push_back("These indicators come from the IMU and the scan times. Whether the LiDAR odometry follows the scans "
                     "(walls and corners in view) shows only in the run.");
  return st;
}

}  // namespace mscal::engine
