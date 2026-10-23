#include "mscal/engine/camera_imu_capture.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <set>

#include <opencv2/core.hpp>

#include "camera_imu/rotation_offset.hpp"  // GyroSeries: the gyro means the run uses (private)
#include "mscal/data/dataset_reader.hpp"
#include "mscal/engine/engine.hpp"

namespace mscal::engine {

struct CameraImuCaptureSession::Impl {
  std::unique_ptr<CaptureSession> camera;
  std::vector<std::int64_t> imu_t;  // absolute ns
  std::vector<std::array<double, 3>> gyro, accel;
  std::unique_ptr<algorithms::camera_imu::GyroSeries> rate;  // seconds after the first IMU sample
  bool clocks_known = true;
  double gravity = 9.81;
  double required = 0.2;
  double frame_dt_ns = 5e7;
  std::set<std::size_t> seen;
  // Second moment of the mean angular rate over one frame interval around each frame in view (as the
  // camera_imu algorithms average the gyro between consecutive poses), and the accelerometer dynamics over
  // the samples around those frames.
  cv::Matx33d M = cv::Matx33d::zeros();
  double n = 0, acc_n = 0, acc_dyn2 = 0;
  std::set<std::size_t> used_samples;
  std::size_t detected = 0;
};

CameraImuCaptureSession::CameraImuCaptureSession(std::unique_ptr<Impl> impl) : impl_(std::move(impl)) {}
CameraImuCaptureSession::~CameraImuCaptureSession() = default;

Result<std::unique_ptr<CameraImuCaptureSession>> CameraImuCaptureSession::open(Engine& engine, const std::string& dataset_id,
                                                                               const std::string& camera_stream,
                                                                               const std::string& imu_stream,
                                                                               const model::Json& target, const model::Task* task) {
  auto impl = std::make_unique<Impl>();
  auto cam = CaptureSession::open(engine, dataset_id, camera_stream, target);
  if (!cam.ok()) return cam.error();
  impl->camera = std::move(cam).value();
  auto d = engine.store().dataset(dataset_id);
  if (!d.ok()) return d.error();
  auto reader = data::open_reader(d.value().reader, engine.store().resolve_dataset_path(d.value()));
  if (!reader.ok()) return reader.error();
  auto cols = reader.value()->read_imu(imu_stream, {-1, 0, 1, 2, 3, 4, 5});
  if (!cols.ok()) return cols.error();
  const auto& c = cols.value();
  if (c.count < 10) return make_error("capture.input", "IMU stream '" + imu_stream + "' has too few samples");
  impl->clocks_known = c.origin_ns != 0;
  std::vector<double> norms;
  for (std::size_t i = 0; i < c.count; ++i) {
    impl->imu_t.push_back(c.origin_ns + static_cast<std::int64_t>(std::llround(c.columns[0][i] * 1e9)));
    impl->gyro.push_back({c.columns[1][i], c.columns[2][i], c.columns[3][i]});
    impl->accel.push_back({c.columns[4][i], c.columns[5][i], c.columns[6][i]});
    if (i % 10 == 0) norms.push_back(std::sqrt(c.columns[4][i] * c.columns[4][i] + c.columns[5][i] * c.columns[5][i] + c.columns[6][i] * c.columns[6][i]));
  }
  {
    std::vector<double> ts(c.count);
    std::vector<cv::Vec3d> w(c.count);
    for (std::size_t i = 0; i < c.count; ++i) {
      ts[i] = static_cast<double>(impl->imu_t[i] - impl->imu_t[0]) * 1e-9;
      w[i] = {impl->gyro[i][0], impl->gyro[i][1], impl->gyro[i][2]};
    }
    impl->rate = std::make_unique<algorithms::camera_imu::GyroSeries>(std::move(ts), std::move(w));
  }
  std::nth_element(norms.begin(), norms.begin() + static_cast<std::ptrdiff_t>(norms.size() / 2), norms.end());
  impl->gravity = norms[norms.size() / 2];
  if (impl->camera->frame_count() > 1) {
    const auto first = impl->camera->frame(0), last = impl->camera->frame(impl->camera->frame_count() - 1);
    if (first.ok() && last.ok()) {
      impl->frame_dt_ns = static_cast<double>(last.value().timestamp_ns - first.value().timestamp_ns) /
                          static_cast<double>(impl->camera->frame_count() - 1);
    }
  }
  if (auto algo = engine.registry().algorithm("camera_imu.accel_lever_arm")) {
    const auto* chk = algorithms::find_check(algo->info(), "rotational_excitation");
    if (chk && chk->default_threshold.is_number()) impl->required = chk->default_threshold.get<double>();
    if (task && task->acceptance.thresholds.contains("rotational_excitation") && task->acceptance.thresholds["rotational_excitation"].is_number()) {
      impl->required = task->acceptance.thresholds["rotational_excitation"].get<double>();
    }
  }
  impl->seen.clear();
  return std::unique_ptr<CameraImuCaptureSession>(new CameraImuCaptureSession(std::move(impl)));
}

CaptureSession& CameraImuCaptureSession::camera() { return *impl_->camera; }
std::size_t CameraImuCaptureSession::frame_count() const { return impl_->camera->frame_count(); }

Result<CaptureFrame> CameraImuCaptureSession::frame(std::size_t index) {
  auto f = impl_->camera->frame(index);
  if (!f.ok()) return f.error();
  if (impl_->seen.insert(index).second && f.value().detected) {
    ++impl_->detected;
    const std::int64_t t = f.value().timestamp_ns, half = static_cast<std::int64_t>(impl_->frame_dt_ns / 2);
    // Mean rate over the frame interval around the frame, when the IMU covers it.
    if (t - half >= impl_->imu_t.front() && t + half <= impl_->imu_t.back()) {
      const double tc = static_cast<double>(t - impl_->imu_t.front()) * 1e-9, h = static_cast<double>(half) * 1e-9;
      const cv::Vec3d w = impl_->rate->mean(tc - h, tc + h);
      impl_->M += w * w.t();
      impl_->n += 1;
    }
    // Accelerometer samples within half a frame interval of the frame (each sample counted once).
    auto lo = std::lower_bound(impl_->imu_t.begin(), impl_->imu_t.end(), t - half);
    for (auto it = lo; it != impl_->imu_t.end() && *it <= t + half; ++it) {
      const auto k = static_cast<std::size_t>(it - impl_->imu_t.begin());
      if (!impl_->used_samples.insert(k).second) continue;
      const auto& a = impl_->accel[k];
      const double dyn = std::sqrt(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]) - impl_->gravity;
      impl_->acc_dyn2 += dyn * dyn;
      impl_->acc_n += 1;
    }
  }
  return f;
}

CameraImuCaptureStatus CameraImuCaptureSession::status() const {
  CameraImuCaptureStatus st;
  st.frames_seen = impl_->seen.size();
  st.frames_detected = impl_->detected;
  st.required_rad_s = impl_->required;
  st.clocks_known = impl_->clocks_known;
  // Overlap of the camera and IMU time spans.
  if (impl_->camera->frame_count() > 0 && !impl_->imu_t.empty()) {
    auto first = impl_->camera->frame(0), last = impl_->camera->frame(impl_->camera->frame_count() - 1);
    if (first.ok() && last.ok()) {
      const double lo = static_cast<double>(std::max(first.value().timestamp_ns, impl_->imu_t.front()));
      const double hi = static_cast<double>(std::min(last.value().timestamp_ns, impl_->imu_t.back()));
      st.overlap_s = std::max(0.0, (hi - lo) * 1e-9);
    }
  }
  if (impl_->n > 0) {
    const cv::Matx33d M = impl_->M * (1.0 / impl_->n);
    for (int a = 0; a < 3; ++a) st.rate_rms[static_cast<std::size_t>(a)] = std::sqrt(std::max(0.0, M(a, a)));
    cv::Mat ev;
    cv::eigen(cv::Mat(M), ev);  // descending
    for (int i = 0; i < 3; ++i) st.excitation[static_cast<std::size_t>(2 - i)] = std::sqrt(std::max(0.0, ev.at<double>(i)));
  }
  if (impl_->acc_n > 0) st.accel_dynamic_rms = std::sqrt(impl_->acc_dyn2 / impl_->acc_n);
  st.enough = st.excitation[0] >= st.required_rad_s && st.frames_detected >= 20 && st.overlap_s > 0;
  // What to do, in the user's terms.
  char b[200];
  if (st.frames_seen == 0) {
    st.hints.push_back("Play the recording: the target and the rotation are measured frame by frame.");
    return st;
  }
  if (!st.clocks_known) st.hints.push_back("The IMU file has no absolute times: camera and IMU cannot be matched in time.");
  else if (st.overlap_s <= 0) st.hints.push_back("Camera and IMU timestamps do not overlap: they are on different clocks or from different recordings.");
  const double visible = static_cast<double>(st.frames_detected) / static_cast<double>(st.frames_seen);
  if (visible < 0.5) {
    std::snprintf(b, sizeof(b), "The target is in view in %.0f %% of the frames: keep it in view (and sharp) while moving.", visible * 100);
    st.hints.push_back(b);
  }
  const char* axis[3] = {"x", "y", "z"};
  for (int a = 0; a < 3; ++a) {
    if (st.rate_rms[static_cast<std::size_t>(a)] < st.required_rad_s) {
      std::snprintf(b, sizeof(b), "Rotation about the IMU %s axis is %.2f rad/s (needs %.2f): rotate more about %s.", axis[a],
                    st.rate_rms[static_cast<std::size_t>(a)], st.required_rad_s, axis[a]);
      st.hints.push_back(b);
    }
  }
  if (st.excitation[0] >= st.required_rad_s) {
    std::snprintf(b, sizeof(b), "The weakest rotation direction has %.2f rad/s: meets the %.2f of the excitation check.", st.excitation[0],
                  st.required_rad_s);
    st.hints.push_back(b);
    if (st.excitation[0] < 1.15 * st.required_rad_s) {
      st.hints.push_back("Close to the check: the run leaves out frame pairs whose camera rotation disagrees with the gyro and "
                         "may measure less. More rotation in the weakest direction gives a margin.");
    }
  } else if (st.rate_rms[0] >= st.required_rad_s && st.rate_rms[1] >= st.required_rad_s && st.rate_rms[2] >= st.required_rad_s) {
    std::snprintf(b, sizeof(b), "Every axis rotates, but always together (weakest direction %.2f rad/s): rotate about each axis separately too.",
                  st.excitation[0]);
    st.hints.push_back(b);
  }
  if (st.accel_dynamic_rms < 0.2) {
    st.hints.push_back("Little translation (accelerometer barely changes): move the rig along every axis too, for the lever arm.");
  }
  return st;
}

model::Json CameraImuCaptureSession::task_settings(const model::Json& base) const {
  model::Json s = base.is_object() ? base : model::Json::object();
  s["target"] = impl_->camera->resolved_target();
  return s;
}

}  // namespace mscal::engine
