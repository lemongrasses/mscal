#include "mscal/engine/camera_imu_capture.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <deque>
#include <map>
#include <set>

#include <opencv2/core.hpp>

#include "camera_imu/imu_support.hpp"      // PairSupport: the share of pairs the check looks at (private)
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
  double required = 0.2, required_support = 0.5;
  algorithms::camera_imu::PairSupport support, stretches;
  std::int64_t stretch_ns = 1'000'000'000;  // two windows of the lever-arm fit
  double frame_dt_ns = 5e7;
  std::set<std::size_t> seen;
  data::StreamTimes camera_times;  // a recording: as the run times it. Live: arrival, the only times there are yet
  // Second moment of the mean angular rate over one frame interval around each frame in view (as the
  // camera_imu algorithms average the gyro between consecutive poses), and the accelerometer dynamics over
  // the samples around those frames.
  cv::Matx33d M = cv::Matx33d::zeros();
  double n = 0, acc_n = 0, acc_dyn2 = 0;
  std::set<std::size_t> used_samples;
  std::size_t detected = 0;
  // Area of use of the intrinsics (addendum 3).
  std::string area_source = "none";
  double area_r = 0, area_cx = 0, area_cy = 0;
  bool adopted = false, external = false, stale = false;
  std::size_t in_area = 0, corners_in = 0, corners_out = 0;
  // Live only: frames in view whose motion waits for the IMU samples after them.
  bool live = false;
  std::deque<std::int64_t> pending;
  std::vector<double> norms;

  std::int64_t half_ns() const { return static_cast<std::int64_t>(frame_dt_ns / 2); }

  // Mean rate and accelerometer dynamics over the frame interval around a frame in view at `t`.
  void add_motion(std::int64_t t) {
    if (imu_t.empty()) return;
    const std::int64_t half = half_ns();
    auto lo = std::lower_bound(imu_t.begin(), imu_t.end(), t - half);
    if (t - half >= imu_t.front() && t + half <= imu_t.back()) {
      const algorithms::camera_imu::GyroSeries* series = rate.get();
      std::int64_t origin = imu_t.front();
      std::unique_ptr<algorithms::camera_imu::GyroSeries> window;
      if (!series) {  // live: the samples around this frame only (the mean needs no others)
        const auto from = std::lower_bound(imu_t.begin(), lo, t - stretch_ns), hi = std::upper_bound(imu_t.begin(), imu_t.end(), t + half);
        const auto a = static_cast<std::size_t>(from - imu_t.begin()) - (from == imu_t.begin() ? 0 : 1);
        const auto b = std::min(imu_t.size() - 1, static_cast<std::size_t>(hi - imu_t.begin()));
        std::vector<double> ts;
        std::vector<cv::Vec3d> w;
        origin = imu_t[a];
        for (std::size_t i = a; i <= b; ++i) {
          ts.push_back(static_cast<double>(imu_t[i] - origin) * 1e-9);
          w.emplace_back(gyro[i][0], gyro[i][1], gyro[i][2]);
        }
        window = std::make_unique<algorithms::camera_imu::GyroSeries>(std::move(ts), std::move(w));
        series = window.get();
      }
      // Converted as the sample times are, so that an end that falls on the last sample is still inside.
      const auto at = [&](std::int64_t ns) { return static_cast<double>(ns - origin) * 1e-9; };
      const double t0 = at(t - half), t1 = at(t + half);
      stretches.add(*series, at(t - stretch_ns), at(t));
      if (!support.add(*series, t0, t1)) return;  // a straight line across a gap is not motion; the run leaves it out
      const cv::Vec3d w = series->mean(t0, t1);
      M += w * w.t();
      n += 1;
    }
    // Accelerometer samples within half a frame interval of the frame (each sample counted once).
    for (auto it = lo; it != imu_t.end() && *it <= t + half; ++it) {
      const auto k = static_cast<std::size_t>(it - imu_t.begin());
      if (!used_samples.insert(k).second) continue;
      const auto& a = accel[k];
      const double dyn = std::sqrt(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]) - gravity;
      acc_dyn2 += dyn * dyn;
      acc_n += 1;
    }
  }

  // Counts a frame that was looked at (once).
  void look(const CaptureFrame& f) {
    if (!seen.insert(f.index).second || !f.detected) return;
    ++detected;
    // As the run: a view is posed only with >= 12 corners inside the intrinsics' area of use.
    if (area_source != "none") {
      std::size_t in = 0;
      for (const auto& c : f.corners) in += std::hypot(c[0] - area_cx, c[1] - area_cy) <= area_r ? 1 : 0;
      corners_in += in;
      corners_out += f.corners.size() - in;
      if (in < 12) return;
    } else {
      corners_in += f.corners.size();
    }
    ++in_area;
    if (live) pending.push_back(f.timestamp_ns);
    else add_motion(camera_times.at(f.timestamp_ns));
  }

  void bind_threshold(Engine& engine, const model::Task* task) {
    auto algo = engine.registry().algorithm("camera_imu.accel_lever_arm");
    if (!algo) return;
    const auto info = algo->info();
    required = algorithms::check_limit(info, "rotational_excitation", task, required);
    required_support = algorithms::check_limit(info, "imu_support", task, required_support);
    model::Json settings = info.default_settings();
    if (task) settings.update(task->settings);
    if (settings.contains("window_s") && settings["window_s"].is_number()) stretch_ns = static_cast<std::int64_t>(2e9 * settings["window_s"].get<double>());
  }
  void bind_area(Engine& engine, const std::string& camera_sensor, const model::Task* task, const CameraImuReviewOptions& options);
};

// Area of use, as the run will bind it: the Active intrinsics' validation of the camera bound to the stream,
// unless the task binds external intrinsics; narrowed or declared by intrinsics_area_px.
void CameraImuCaptureSession::Impl::bind_area(Engine& engine, const std::string& camera_sensor, const model::Task* task,
                                              const CameraImuReviewOptions& options) {
  std::map<std::string, std::string> sources = options.input_sources;
  if (sources.empty() && task) sources = task->input_sources;
  double declared = options.intrinsics_area_px;
  if (declared <= 0 && task) declared = task->settings.value("intrinsics_area_px", 0.0);
  const auto ext = sources.find("intrinsics");
  external = ext != sources.end() && !ext->second.empty();  // as the engine binds: a set id, not empty
  if (external) {
    // The run centres the area on the bound intrinsics' principal point: the external set's.
    if (auto p = engine.store().parameters(ext->second); p.ok() && p.value().values.contains("intrinsics")) {
      area_cx = p.value().values["intrinsics"].value("cx", 0.0), area_cy = p.value().values["intrinsics"].value("cy", 0.0);
    }
  }
  double validated = 0;
  if (!external && !camera_sensor.empty()) {
    const std::string key = model::slot_key("camera_intrinsics", {camera_sensor});
    for (const auto& st : engine.active_slots(false)) {
      if (st.slot_key != key) continue;
      adopted = true;
      stale = !st.reasons.empty();
      if (st.reasons.empty() && st.validation.data.contains("area_of_use")) {
        const auto& a = st.validation.data["area_of_use"];
        validated = a.value("radius_px", 0.0);
        if (a.contains("principal_point") && a["principal_point"].is_array() && a["principal_point"].size() == 2) {
          area_cx = a["principal_point"][0].get<double>(), area_cy = a["principal_point"][1].get<double>();
        }
      }
      if (area_cx == 0 && st.run.result.contains("intrinsics")) {
        area_cx = st.run.result["intrinsics"].value("cx", 0.0), area_cy = st.run.result["intrinsics"].value("cy", 0.0);
      }
    }
  }
  if (validated > 0) {
    area_source = "validated", area_r = validated;
    if (declared > 0 && declared < validated) area_source = "validated, narrowed by the task", area_r = declared;
  } else if (declared > 0) {
    area_source = "declared", area_r = declared;
    if (area_cx == 0) area_cx = camera->width() / 2.0, area_cy = camera->height() / 2.0;  // estimate
  }
}

CameraImuCaptureSession::CameraImuCaptureSession(std::unique_ptr<Impl> impl) : impl_(std::move(impl)) {}
CameraImuCaptureSession::~CameraImuCaptureSession() = default;

Result<std::unique_ptr<CameraImuCaptureSession>> CameraImuCaptureSession::open(Engine& engine, const std::string& dataset_id,
                                                                               const std::string& camera_stream,
                                                                               const std::string& imu_stream,
                                                                               const model::Json& target, const model::Task* task,
                                                                               const CameraImuReviewOptions& options) {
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
  if (!task || task->settings.value("stream_times", std::string("auto")) == "auto") {
    impl->camera_times = reader.value()->stream_times(impl->camera->stream());
    reader.value()->stream_times(imu_stream).apply(cols.value());
  }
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
  impl->bind_threshold(engine, task);
  std::string camera_sensor;
  for (const auto& b : d.value().streams) {
    if (b.kind == "images" && b.stream == impl->camera->stream()) camera_sensor = b.sensor_id;
  }
  impl->bind_area(engine, camera_sensor, task, options);
  impl->seen.clear();
  return std::unique_ptr<CameraImuCaptureSession>(new CameraImuCaptureSession(std::move(impl)));
}

CaptureSession& CameraImuCaptureSession::camera() { return *impl_->camera; }
std::size_t CameraImuCaptureSession::frame_count() const { return impl_->camera->frame_count(); }

Result<CaptureFrame> CameraImuCaptureSession::frame(std::size_t index) {
  auto f = impl_->camera->frame(index);
  if (!f.ok()) return f.error();
  impl_->look(f.value());  // each frame counted once
  return f;
}

Result<std::unique_ptr<CameraImuCaptureSession>> CameraImuCaptureSession::live(Engine& engine, const std::string& camera_sensor,
                                                                               const model::Json& target, const model::Task* task,
                                                                               const CameraImuReviewOptions& options) {
  auto impl = std::make_unique<Impl>();
  auto cam = CaptureSession::live(target);
  if (!cam.ok()) return cam.error();
  impl->camera = std::move(cam).value();
  impl->live = true;
  impl->bind_threshold(engine, task);
  impl->bind_area(engine, camera_sensor, task, options);
  return std::unique_ptr<CameraImuCaptureSession>(new CameraImuCaptureSession(std::move(impl)));
}

void CameraImuCaptureSession::set_frame_interval(double seconds) {
  if (seconds > 0) impl_->frame_dt_ns = seconds * 1e9;
}

void CameraImuCaptureSession::push_imu(const devices::ImuSample& s) {
  if (!impl_->live) return;
  const auto finite = [](const std::array<double, 3>& v) { return std::isfinite(v[0]) && std::isfinite(v[1]) && std::isfinite(v[2]); };
  if (!finite(s.gyro) || !finite(s.accel)) return;  // one would spoil every mean after it; readers leave them out too
  if (!impl_->imu_t.empty() && s.stamp.host_ns <= impl_->imu_t.back()) return;  // the Recorder drops and counts it
  impl_->imu_t.push_back(s.stamp.host_ns);
  impl_->gyro.push_back(s.gyro);
  impl_->accel.push_back(s.accel);
  if (impl_->imu_t.size() % 10 == 1) {  // |a| at rest is mostly gravity: the median, as for a recording
    impl_->norms.push_back(std::sqrt(s.accel[0] * s.accel[0] + s.accel[1] * s.accel[1] + s.accel[2] * s.accel[2]));
    auto v = impl_->norms;
    std::nth_element(v.begin(), v.begin() + static_cast<std::ptrdiff_t>(v.size() / 2), v.end());
    impl_->gravity = v[v.size() / 2];
  }
  while (!impl_->pending.empty() && impl_->pending.front() + impl_->half_ns() <= s.stamp.host_ns) {
    impl_->add_motion(impl_->pending.front());
    impl_->pending.pop_front();
  }
}

Result<CaptureFrame> CameraImuCaptureSession::push_frame(const devices::ImageSample& image, const std::string& stated) {
  auto f = impl_->camera->push(image, stated);
  if (!f.ok()) return f.error();
  if (impl_->area_source == "declared" && impl_->area_cx == 0) {  // the image size is known from the first frame on
    impl_->area_cx = impl_->camera->width() / 2.0, impl_->area_cy = impl_->camera->height() / 2.0;
  }
  impl_->look(f.value());
  // The IMU may already be past this frame (detection takes time).
  while (!impl_->pending.empty() && !impl_->imu_t.empty() && impl_->pending.front() + impl_->half_ns() <= impl_->imu_t.back()) {
    impl_->add_motion(impl_->pending.front());
    impl_->pending.pop_front();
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
      const double lo = static_cast<double>(std::max(impl_->camera_times.at(first.value().timestamp_ns), impl_->imu_t.front()));
      const double hi = static_cast<double>(std::min(impl_->camera_times.at(last.value().timestamp_ns), impl_->imu_t.back()));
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
  st.area_source = impl_->area_source;
  st.area_radius_px = impl_->area_r;
  st.intrinsics_adopted = impl_->adopted;
  st.intrinsics_stale = impl_->stale;
  st.area_centre_px = {impl_->area_cx, impl_->area_cy};
  st.intrinsics_external = impl_->external;
  st.frames_in_area = impl_->in_area;
  st.corners_in_area = impl_->corners_in;
  st.corners_beyond = impl_->corners_out;
  st.imu_pairs = impl_->support.pairs, st.imu_pairs_with_gap = impl_->support.with_gap;
  st.imu_support = impl_->support.share(), st.required_support = impl_->required_support;
  st.imu_stretches = impl_->stretches.pairs, st.imu_stretches_with_gap = impl_->stretches.with_gap;
  st.stretches_enough = st.imu_stretches_with_gap == 0 || st.imu_stretches - st.imu_stretches_with_gap >= 20;
  st.enough = st.excitation[0] >= st.required_rad_s && st.imu_support >= st.required_support && st.stretches_enough && st.frames_in_area >= 20 && st.overlap_s > 0;
  // What to do, in the user's terms.
  char b[320];
  if (st.frames_seen == 0) {
    st.hints.push_back("Play the recording: the target and the rotation are measured frame by frame.");
    return st;
  }
  if (!st.clocks_known) st.hints.push_back("The IMU file has no absolute times: camera and IMU cannot be matched in time.");
  else if (st.overlap_s <= 0) st.hints.push_back("Camera and IMU timestamps do not overlap: they are on different clocks or from different recordings.");
  // Area of use of the intrinsics: frames the run will not pose, and whether the result can be formal.
  if (st.area_source == "none" || st.area_source == "declared") {
    st.hints.push_back(st.intrinsics_external
                           ? "The task binds external intrinsics: they have no validated area of use, so the camera-IMU result will "
                             "be Inconclusive (never formally validated). Calibrate, validate and adopt the intrinsics with mscal."
                       : !st.intrinsics_adopted
                           ? "No intrinsics adopted for this camera yet: calibrate, validate and adopt them first (the camera-IMU "
                             "run needs them; their validated area of use decides which corners it uses)."
                       : st.intrinsics_stale
                           ? "The adopted intrinsics are no longer valid (see the status): calibrate or validate them again; "
                             "until then their area of use is not counted and the camera-IMU result will not be formal."
                           : "The adopted intrinsics carry no validated area of use (validated before validator 1.2): validate them "
                             "again, or the camera-IMU result will be Inconclusive.");
  }
  if (st.area_source != "none" && st.frames_detected > st.frames_in_area) {
    std::snprintf(b, sizeof(b), "%zu of %zu frames with the target keep fewer than 12 corners inside the intrinsics' area of use "
                  "(r <= %.0f px) and will not be used: keep the target nearer the image centre.",
                  st.frames_detected - st.frames_in_area, st.frames_detected, st.area_radius_px);
    st.hints.push_back(b);
  }
  if (st.imu_pairs_with_gap > 0) {
    std::snprintf(b, sizeof(b), "The IMU data has gaps in %.0f %% of the motion (at most %.0f %%): check the IMU's connection and driver.",
                  100 * (1 - st.imu_support), 100 * (1 - st.required_support));
    st.hints.push_back(b);
  }
  if (!st.stretches_enough) {
    std::snprintf(b, sizeof(b), "The IMU data has gaps so often that only %zu frames follow %.1f s without one (at least 20): check the IMU's connection and driver.",
                  st.imu_stretches - st.imu_stretches_with_gap, static_cast<double>(impl_->stretch_ns) * 1e-9);
    st.hints.push_back(b);
  }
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
