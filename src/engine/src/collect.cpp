#include "mscal/engine/collect.hpp"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdio>
#include <ctime>
#include <deque>
#include <future>
#include <map>
#include <mutex>
#include <numeric>
#include <optional>
#include <thread>

#include <opencv2/imgproc.hpp>

#include "mscal/devices/gates.hpp"
#include "mscal/devices/recorder.hpp"
#include "mscal/devices/ros2_device.hpp"
#include "mscal/devices/sources.hpp"
#include "mscal/engine/timing.hpp"
#include "sample_gray.hpp"

namespace mscal::engine {
namespace {

constexpr std::size_t kMinPictures = 15;      // min_views 10 after every 5th is held out, with a margin
constexpr double kMinCameraImuSeconds = 60;   // ADR-0006, the journey: 60 s of rotation about every axis
constexpr std::size_t kMaxCheckedFrames = 240;  // camera-IMU: frames searched when the recording is judged
constexpr int kPreviewWidth = 960;

std::string fmt(const char* f, double a, double b = 0) {
  char s[160];
  std::snprintf(s, sizeof(s), f, a, b);
  return s;
}

CollectBar bar(std::string id, std::string label, double progress, bool ok, std::string text) {
  return {std::move(id), std::move(label), std::move(text), std::clamp(progress, 0.0, 1.0), ok};
}

std::string local_time_name() {
  const std::time_t t = std::time(nullptr);
  std::tm tm{};
  localtime_r(&t, &tm);
  char s[32];
  std::strftime(s, sizeof(s), "%Y%m%d_%H%M%S", &tm);
  return s;
}

}  // namespace

const char* to_string(CollectKind k) { return k == CollectKind::CameraImu ? "camera_imu" : "camera_intrinsics"; }

IntrinsicsLimits limits_of(const Engine& engine) {
  IntrinsicsLimits l;
  if (auto algo = engine.registry().algorithm("camera_intrinsics.opencv")) {
    const auto read = [&](const char* id, double& v) {
      const auto* c = algorithms::find_check(algo->info(), id);
      if (c && c->default_threshold.is_number()) v = c->default_threshold.get<double>();
    };
    read("pose_diversity", l.tilt_deg);
    read("rms_px", l.rms_px);
    read("coverage_fraction", l.covered);
  }
  return l;
}

CollectVerdict judge_intrinsics(const CaptureCoverage& c, const RadialReach& r, const TrialFit& t, const IntrinsicsLimits& limits) {
  CollectVerdict v;
  const auto percent = [](double p) { return fmt("%.0f %%", std::floor(100 * p)); };
  v.bars.push_back(bar("x", "Left – right", c.x, c.x >= 1, percent(c.x)));
  v.bars.push_back(bar("y", "Up – down", c.y, c.y >= 1, percent(c.y)));
  v.bars.push_back(bar("size", "Near – far", c.size, c.size >= 1, percent(c.size)));
  for (auto& b : v.bars) b.required = false;
  const bool tilted = t.solved && t.tilt_deg >= limits.tilt_deg;
  v.bars.push_back(bar("tilt", "Tilt", t.tilt_deg / limits.tilt_deg, tilted,
                       t.solved ? fmt("%.1f of %.1f°", t.tilt_deg, limits.tilt_deg) : std::string("after a few pictures")));
  // radial_coverage: the data plus one grid cell must reach the edge of the lit image (or the declared area).
  const bool reached = r.state == RadialReach::State::Reached || r.state == RadialReach::State::Tolerated;
  const double need = r.area_px - r.cell_px;
  v.bars.push_back(bar("reach", "Corners", need > 0 ? r.supported_px / need : 0, reached,
                       need > 0 ? fmt("%.0f of %.0f px", r.supported_px, need) : std::string("–")));
  v.bars.push_back(bar("count", "Pictures", static_cast<double>(c.accepted) / kMinPictures, c.accepted >= kMinPictures,
                       std::to_string(c.accepted) + " of " + std::to_string(kMinPictures)));
  const bool fits = t.solved && t.rms_px <= limits.rms_px;
  const bool covered = r.covered >= limits.covered;
  v.enough = fits && covered && std::all_of(v.bars.begin(), v.bars.end(), [](const CollectBar& b) { return b.ok || !b.required; });
  if (t.solved && !fits) {
    v.notes.push_back(fmt("The board's corners fit only to %.1f px (at most %.1f): check the board in Settings, keep it flat and hold it still.",
                          t.rms_px, limits.rms_px));
  }
  const char* quarter[4] = {"top left", "top right", "bottom right", "bottom left"};
  const auto far = std::min_element(r.quarter_px.begin(), r.quarter_px.end()) - r.quarter_px.begin();
  std::string better;  // the position bar furthest from full
  if (!v.bars[2].ok) better = "Bring the board closer, until it nearly fills the picture.";
  else if (!v.bars[0].ok) better = std::string("Move the board to the far ") + (c.x_min > 1 - c.x_max ? "left" : "right") + " of the picture.";
  else if (!v.bars[1].ok) better = std::string("Move the board to the ") + (c.y_min > 1 - c.y_max ? "top" : "bottom") + " of the picture.";
  if (c.accepted == 0) v.next = "Show the whole board to the camera and hold it still for a moment.";
  else if (t.solved && !tilted) v.next = "Tilt the board more: turn its left side, then its top, 20 to 40 degrees away from you.";
  else if (c.accepted >= 8 && !reached) v.next = std::string("Bring the board right into the ") + quarter[far] + " corner of the picture.";
  else if (!v.enough && !better.empty()) v.next = better;
  else if (!covered || c.accepted < kMinPictures || !t.solved) v.next = "Keep going: show the board in a few more places.";
  else if (!fits) v.next = "The pictures do not fit together: check the board in Settings.";
  else v.next = "Press Compute.";
  if (v.enough && !better.empty()) v.notes.push_back("For an even better result: " + better);
  return v;
}

CollectVerdict judge_camera_imu(const CameraImuCaptureStatus& s, double duration_s) {
  CollectVerdict v;
  const char* axis[3] = {"x", "y", "z"};
  for (std::size_t a = 0; a < 3; ++a) {
    v.bars.push_back(bar(std::string("rate_") + axis[a], std::string("Turn about ") + axis[a], s.rate_rms[a] / s.required_rad_s,
                         s.rate_rms[a] >= s.required_rad_s, fmt("%.2f of %.2f rad/s", s.rate_rms[a], s.required_rad_s)));
  }
  v.bars.push_back(bar("weakest", "Each turn on its own", s.excitation[0] / s.required_rad_s, s.excitation[0] >= s.required_rad_s,
                       fmt("%.2f of %.2f rad/s", s.excitation[0], s.required_rad_s)));
  const double visible = s.frames_seen ? static_cast<double>(s.frames_in_area) / static_cast<double>(s.frames_seen) : 0;
  const bool in_view = visible >= 0.5 && s.frames_in_area >= 20;
  v.bars.push_back(bar("target", "Board in view", std::min(visible / 0.5, static_cast<double>(s.frames_in_area) / 20), in_view,
                       fmt("%.0f %% of the time", 100 * visible)));
  const std::size_t whole = s.imu_stretches - s.imu_stretches_with_gap;
  const bool unbroken = s.imu_support >= s.required_support && s.stretches_enough;
  // Hopeless rather than unlucky: going on collecting would not mend it.
  const bool breaking = (s.imu_pairs >= 20 && s.imu_support < s.required_support) || (!s.stretches_enough && s.imu_stretches >= 20 && s.imu_stretches_with_gap > whole);
  if (s.imu_pairs_with_gap + s.imu_stretches_with_gap > 0) {  // only when there is something to say
    const double share = static_cast<double>(whole) / static_cast<double>(std::max<std::size_t>(1, s.imu_stretches));
    v.bars.push_back(bar("imu_support", "IMU without gaps", std::min(s.imu_support / s.required_support, s.stretches_enough ? 1.0 : static_cast<double>(whole) / 20),
                         unbroken, fmt("%.0f %% of the time", std::floor(100 * std::min(s.imu_support, share)))));
  }
  v.bars.push_back(bar("time", "Time", duration_s / kMinCameraImuSeconds, duration_s >= kMinCameraImuSeconds,
                       fmt("%.0f of %.0f s", std::floor(duration_s), kMinCameraImuSeconds)));
  v.enough = s.enough && std::all_of(v.bars.begin(), v.bars.end(), [](const CollectBar& b) { return b.ok; });
  const auto weakest = std::min_element(s.rate_rms.begin(), s.rate_rms.end());
  if (s.frames_seen == 0) v.next = "Keep the board fixed and point the camera at it.";
  else if (breaking) v.next = "The IMU's data keeps breaking off. Stop, check its cable and driver, close other programs and collect again.";
  else if (visible < 0.5) v.next = "Keep the board in the middle of the picture while you turn the rig.";
  else if (*weakest < s.required_rad_s) {
    v.next = std::string("Turn the rig back and forth faster about the IMU's ") + axis[weakest - s.rate_rms.begin()] + " axis.";
  } else if (s.excitation[0] < s.required_rad_s) v.next = "Turn about one axis at a time: first one, then the next.";
  else if (duration_s < kMinCameraImuSeconds) v.next = "Good. Keep turning about every axis until the time is full.";
  else if (!v.enough && s.overlap_s <= 0) v.next = "Camera and IMU times do not overlap.";
  else if (!unbroken) v.next = "Keep going: the IMU's data broke off, more of it without a gap is needed.";
  else if (!v.enough) v.next = "Keep going: the board must be seen in more pictures.";
  else if (!s.intrinsics_adopted || s.intrinsics_stale) v.next = "The data is enough, but calibrate the camera first.";
  else v.next = "Press Compute.";
  if (!s.intrinsics_adopted) v.notes.push_back("Calibrate the camera first: this step needs its result.");
  else if (s.intrinsics_stale) v.notes.push_back("The camera calibration in use is out of date: calibrate the camera again first.");
  if (v.enough && s.accel_dynamic_rms < 0.2) {
    v.notes.push_back("The rig was turned but hardly moved: the rotation can be solved, the distance between camera and IMU only poorly.");
  }
  return v;
}

std::string collect_advice(const std::string& id) {
  static const std::map<std::string, std::string> advice = {
      {"min_views", "Collect more pictures of the board."},
      {"independent_frames", "Collect more pictures of the board in different places."},
      {"pose_diversity", "Tilt the board more, in every direction: the pictures show it too flat to the camera."},
      {"radial_coverage", "Bring the board right into the corners and edges of the picture."},
      {"coverage_fraction", "Move the board over more of the picture."},
      {"distortion_monotonic", "Bring the board right into the corners of the picture."},
      {"rms_px", "The corners do not fit well: check the board size in Settings, keep the board flat and hold it still."},
      {"holdout_rms_px", "Some pictures do not fit the rest: hold the board still and keep it flat."},
      {"rotational_excitation", "Turn the rig more, about every axis."},
      {"correlation_peak", "Camera and IMU do not show the same motion: turn the rig faster and keep the board in view."},
      {"residual_rms", "Camera and IMU motion do not match well: check the IMU's timestamps and use a fixed, short exposure."},
      {"gravity_magnitude", "The IMU's acceleration does not fit: check its timestamps and move the rig smoothly."},
      {"trajectory_scale", "Move the rig more along every axis as well as turning it."},
      {"segment_rotation_diff", "The two halves of the recording disagree: check the IMU's timestamps and record longer."},
      {"segment_timeshift_diff", "The time offset changed during the recording: check the IMU's timestamps."},
      {"segment_translation_diff", "Move the rig more along every axis as well as turning it, and record longer."},
      {"translation_std", "Move the rig more along every axis as well as turning it."},
      {"accel_residual_rms", "The IMU's acceleration does not fit the camera's motion: move smoothly and check the IMU's timestamps."},
      {"imu_support", "The IMU's data broke off again and again: check its cable and driver, close other programs and collect again."},
      {"inlier_fraction", "Many pictures do not fit: keep the board sharp and in view, and turn more smoothly."},
      {"timeshift_margin", "The camera and IMU clocks are too far apart: check the IMU's timestamps."},
  };
  const auto it = advice.find(id);
  return it == advice.end() ? std::string() : it->second;
}

std::string collect_advice(const model::CheckResult& c) {
  return c.status == model::CheckStatus::Skipped && !c.reason.empty() ? c.reason : collect_advice(c.id);
}

Result<std::string> find_collect_sensor(Engine& engine, model::SensorRole role) {
  std::string id, names;
  std::size_t n = 0;
  for (const auto& s : engine.store().workspace().sensors) {
    if (s.role != role) continue;
    if (n++ == 0) id = s.id;
    names += (names.empty() ? "" : ", ") + s.name;
  }
  if (n < 2) return id;
  return make_error("collect.sensor", "This folder has " + std::to_string(n) + (role == model::SensorRole::Imu ? " IMUs (" : " cameras (") + names +
                                          "), and this works with one. Use a folder of its own for each, or the Advanced view.");
}

Result<std::string> collect_sensor(Engine& engine, model::SensorRole role) {
  auto found = find_collect_sensor(engine, role);
  if (!found.ok() || !found.value().empty()) return found;
  auto s = engine.add_sensor(role == model::SensorRole::Imu ? "imu" : "camera", role);
  if (!s.ok()) return s.error();
  return s.value().id;
}

LiveGate live_gate() {
  LiveGate g;
  const auto adapters = devices::compiled_adapters();
  g.in_build = std::find(adapters.begin(), adapters.end(), "ros2") != adapters.end();
  g.policy_file = devices::default_policy_path();
  g.enabled = devices::read_hardware_policy(g.policy_file).hardware_enabled;
  return g;
}

Result<std::unique_ptr<devices::Device>> live_source(const RosSource& source, CollectKind kind) {
  devices::ros2::Options o;
  o.camera_topic = source.camera_topic;
  if (kind == CollectKind::CameraImu) o.imu_topic = source.imu_topic;
  o.domain_id = source.domain_id, o.localhost_only = source.localhost_only;
  if (o.camera_topic.empty() || (kind == CollectKind::CameraImu && o.imu_topic.empty())) {
    return make_error("collect.source", "Choose the topics in Settings.");
  }
  return devices::open_hardware("ros2", devices::ros2::to_selector(o), devices::read_hardware_policy());
}

Result<std::unique_ptr<devices::Device>> replay_source(const fs::path& dataset, CollectKind kind) {
  auto ds = inspect_dataset(dataset);
  if (!ds.ok()) return ds.error();
  devices::ReplayOptions ro;
  ro.speed = 1;
  const auto take = [&](const char* of) {
    for (const auto& s : ds.value().streams) {
      if (s.kind == of) return ro.streams.push_back(s.name), true;
    }
    return false;
  };
  if (!take("images")) return make_error("collect.source", "The recording has no pictures.");
  if (kind == CollectKind::CameraImu && !take("imu")) return make_error("collect.source", "The recording has no IMU data.");
  return devices::make_replay_device(dataset, "auto", ro);
}

// ---------------------------------------------------------------- Collector

struct Collector::Impl final : devices::StreamSink {
  Engine& engine;
  std::unique_ptr<devices::Device> device;
  CollectRequest req;
  std::unique_ptr<CaptureSession> camera;        // intrinsics
  std::unique_ptr<CameraImuCaptureSession> rig;  // camera-IMU
  std::unique_ptr<devices::Recorder> recorder;
  std::string camera_stream, imu_stream, stated_format;

  std::atomic<bool> stop_requested{false}, abandon{false}, recording_done{false};
  std::thread controller, analyser;

  mutable std::mutex mu;  // everything below
  std::condition_variable cv;
  CollectStatus st;
  CollectPreview shown;
  std::optional<devices::ImageSample> newest;
  std::deque<devices::ImuSample> imu_queue;
  std::chrono::steady_clock::time_point began;
  std::int64_t image_first = 0, image_last = 0, imu_first = 0, imu_last = 0;
  std::chrono::steady_clock::time_point image_at, imu_at;  // when the newest one arrived
  std::optional<std::int64_t> imu_device_last;
  std::size_t imu_device_stamps = 0, imu_device_stuck = 0;
  std::string analysis_error;
  std::size_t adopted_width = 0, adopted_height = 0;  // image size of the Active intrinsics (camera-IMU)

  // Analysis thread only.
  std::optional<CaptureFrame> last_with_board;
  IntrinsicsLimits limits;
  TrialFit trial;
  std::future<TrialFit> trial_run;
  std::size_t trial_of = 0;  // number of pictures it was started with
  std::chrono::steady_clock::time_point trial_next;

  // Keeps a trial calibration of the pictures taken so far up to date, one at a time and at most half of the time.
  void update_trial() {
    const auto now = std::chrono::steady_clock::now();
    if (trial_run.valid()) {
      if (trial_run.wait_for(std::chrono::seconds(0)) != std::future_status::ready) return;
      trial = trial_run.get();
      trial_next = now + (now - trial_next);  // as long a pause as it took
    }
    const std::size_t n = camera->accepted().size();
    if (n < 8 || n == trial_of || now < trial_next) return;
    trial_of = n;
    trial_next = now;
    trial_run = std::async(std::launch::async, camera->trial_job());
  }

  Impl(Engine& e, std::unique_ptr<devices::Device> d, CollectRequest r) : engine(e), device(std::move(d)), req(std::move(r)) {}
  ~Impl() override { shut_down(); }

  void shut_down() {
    abandon = true;
    stop_requested = true;
    cv.notify_all();
    if (controller.joinable()) controller.join();
  }

  // ---- device thread
  void image(devices::ImageSample s) override {
    if (s.stream != camera_stream) return;
    {
      std::lock_guard<std::mutex> lock(mu);
      if (++st.camera_frames == 1) image_first = s.stamp.host_ns;
      image_last = s.stamp.host_ns;
      image_at = std::chrono::steady_clock::now();
      newest = s;  // an older frame nobody looked at yet is skipped
    }
    cv.notify_all();
    if (req.kind == CollectKind::CameraImu) recorder->image(std::move(s));
  }
  void imu(devices::ImuSample s) override {
    if (s.stream != imu_stream || req.kind != CollectKind::CameraImu) return;
    {
      std::lock_guard<std::mutex> lock(mu);
      if (++st.imu_samples == 1) imu_first = s.stamp.host_ns;
      imu_last = s.stamp.host_ns;
      imu_at = std::chrono::steady_clock::now();
      const auto finite = [](double x) { return std::isfinite(x); };
      if (!std::all_of(s.gyro.begin(), s.gyro.end(), finite) || !std::all_of(s.accel.begin(), s.accel.end(), finite)) ++st.imu_unusable;
      if (s.stamp.device_ns) {
        ++imu_device_stamps;
        if (imu_device_last && *s.stamp.device_ns <= *imu_device_last) ++imu_device_stuck;
        imu_device_last = s.stamp.device_ns;
      }
      imu_queue.push_back(s);
    }
    recorder->imu(s);
  }
  void cloud(devices::CloudSample) override {}
  void lost(const std::string& stream, std::size_t total) override {
    if (req.kind != CollectKind::CameraImu) return;  // the intrinsics keep selected pictures: one lost is no loss
    {
      std::lock_guard<std::mutex> lock(mu);
      if (stream == camera_stream) st.camera_lost = total;
      if (stream == imu_stream) st.imu_lost = total;
    }
    recorder->lost(stream, total);
  }

  // ---- analysis thread
  bool held_still(const CaptureFrame& f) {
    const auto before = std::exchange(last_with_board, f);
    if (req.max_board_speed <= 0) return true;
    if (!before) return false;  // judged against the frame before it
    const double dt = static_cast<double>(f.timestamp_ns - before->timestamp_ns) * 1e-9;
    if (dt <= 0 || dt > 3.0) return false;
    std::array<double, 4> d{};
    for (std::size_t i = 0; i < 4; ++i) {
      d[i] = std::hypot(f.outline[i][0] - before->outline[i][0], f.outline[i][1] - before->outline[i][1]);
    }
    std::sort(d.begin(), d.end());
    // Over a long gap (a slow computer) the board could move and stop again unseen: no more than 0.3 s of movement.
    return 0.5 * (d[1] + d[2]) <= req.max_board_speed * std::min(dt, 0.3) * camera->width();
  }

  void show(const devices::ImageSample& s, const CaptureFrame& f, bool taken) {
    auto g = sample_gray(s, stated_format);
    if (!g.ok()) return;
    CollectPreview p;
    p.scale = std::min(1.0, static_cast<double>(kPreviewWidth) / g.value().cols);
    cv::Mat small;
    if (p.scale < 1) cv::resize(g.value(), small, {}, p.scale, p.scale, cv::INTER_AREA);
    else small = g.value();
    if (!small.isContinuous()) small = small.clone();
    p.width = small.cols, p.height = small.rows;
    p.gray.assign(small.data, small.data + small.total());
    for (const auto& c : f.corners) p.corners.push_back({static_cast<float>(c[0] * p.scale), static_cast<float>(c[1] * p.scale)});
    p.detected = f.detected, p.taken = taken;
    std::lock_guard<std::mutex> lock(mu);
    p.serial = shown.serial + 1;
    shown = std::move(p);
  }

  void analyse() {
    for (;;) {
      std::optional<devices::ImageSample> s;
      std::deque<devices::ImuSample> samples;
      double interval = 0;
      {
        std::unique_lock<std::mutex> lock(mu);
        cv.wait(lock, [&] { return newest || recording_done || abandon; });
        if (abandon || (!newest && recording_done)) return;
        s.swap(newest);
        samples.swap(imu_queue);
        if (st.camera_frames > 1) interval = static_cast<double>(image_last - image_first) * 1e-9 / static_cast<double>(st.camera_frames - 1);
      }
      Result<CaptureFrame> f = make_error("collect", "no frame");
      bool taken = false, too_fast = false;
      CollectVerdict v;
      if (rig) {
        for (const auto& x : samples) rig->push_imu(x);
        rig->set_frame_interval(interval);
        f = rig->push_frame(*s, stated_format);
        double seconds = 0;
        {
          std::lock_guard<std::mutex> lock(mu);
          seconds = static_cast<double>(image_last - image_first) * 1e-9;
        }
        v = judge_camera_imu(rig->status(), seconds);
      } else {
        f = camera->push(*s, stated_format);
        if (f.ok() && f.value().detected) {
          const bool still = held_still(f.value());
          if (f.value().novelty > CaptureOptions{}.min_novelty) {
            too_fast = !still;
            if (still && camera->accept(f.value().index).ok()) taken = true;
          }
        }
        update_trial();
        v = judge_intrinsics(camera->coverage(), camera->radial_reach(&trial), trial, limits);
      }
      if (!f.ok()) {
        std::lock_guard<std::mutex> lock(mu);
        analysis_error = f.error().message;
        return;
      }
      show(*s, f.value(), taken);
      if (taken) recorder->image(std::move(*s));
      std::lock_guard<std::mutex> lock(mu);
      ++st.analysed;
      st.with_target += f.value().detected ? 1 : 0;
      st.taken += taken ? 1 : 0;
      st.moving_too_fast = too_fast;
      if (st.state == CollectState::Recording) st.verdict = std::move(v);
    }
  }

  // ---- controller thread
  void fail(const std::string& why, bool kept = false) {
    std::lock_guard<std::mutex> lock(mu);
    st.state = CollectState::Failed;
    st.error = why;
    st.kept = kept;
  }

  void run() {
    if (auto o = device->open(); !o.ok()) return fail(o.error().message);
    for (const auto& s : device->streams()) {
      if (s.kind == "images" && camera_stream.empty()) camera_stream = s.name, stated_format = s.pixel_format;
      if (s.kind == "imu" && imu_stream.empty()) imu_stream = s.name;
    }
    if (camera_stream.empty()) return fail("The source has no camera.");
    if (req.kind == CollectKind::CameraImu && imu_stream.empty()) return fail("The source has no IMU.");
    devices::RecordOptions ro;
    ro.out_dir = req.out_dir;
    ro.min_free_bytes = req.min_free_bytes;
    auto rec = devices::Recorder::create(*device, ro);
    if (!rec.ok()) return fail(rec.error().message);
    recorder = std::move(rec).value();
    if (stop_requested) return give_up();
    {
      std::lock_guard<std::mutex> lock(mu);
      st.state = CollectState::Recording;
      st.folder = req.out_dir;
      began = std::chrono::steady_clock::now();
    }
    analyser = std::thread([this] { analyse(); });
    std::string why;
    if (auto s = device->start(*this); !s.ok()) {
      why = s.error().message;
    } else {
      while (!stop_requested) {
        if (device->wait_finished(0.05)) {
          if (const std::string ended = device->ended_by_itself(); !ended.empty()) recorder->ends_early(ended);
          break;
        }
        std::lock_guard<std::mutex> lock(mu);
        if (recorder->stopped() || !analysis_error.empty()) break;
        if (std::chrono::duration<double>(std::chrono::steady_clock::now() - began).count() >= req.max_duration_s) break;
      }
      device->stop();
    }
    {
      std::lock_guard<std::mutex> lock(mu);
      recording_done = true;
      if (why.empty()) why = analysis_error;
      st.elapsed_s = std::chrono::duration<double>(std::chrono::steady_clock::now() - began).count();
      if (why.empty() && !abandon) st.state = CollectState::Checking;
    }
    cv.notify_all();
    analyser.join();
    if (why.empty()) {  // a picture analysed after the recording ended
      std::lock_guard<std::mutex> lock(mu);
      why = analysis_error;
    }
    if (!why.empty()) recorder->ends_early(why);
    if (abandon) recorder->ends_early("closed before the recording was checked");
    auto sum = recorder->finish();
    if (abandon) return;
    if (!why.empty()) {
      std::size_t written = 0;
      if (sum.ok()) for (const auto& [name, c] : sum.value().streams) written += c.written;
      return fail(why, written > 0);
    }
    if (!sum.ok()) return fail(sum.error().message);
    note_recording(sum.value());
    check(sum.value());
  }

  void give_up() {
    (void)recorder->finish();
    fail("Stopped before the recording began.");
  }

  void note_recording(const devices::RecordSummary& sum) {
    std::lock_guard<std::mutex> lock(mu);
    if (sum.state == "stopped") st.warnings.push_back("The recording stopped early: " + sum.stop_reason);
    if (sum.dropped() > 0) {
      st.warnings.push_back(std::to_string(sum.dropped()) + " samples could not be written in time and are missing from the recording.");
    }
  }

  // What the files say about missing data (engine/timing.hpp), in plain words. Camera-IMU only: the pictures of the
  // intrinsics are a selection.
  void note_timing(const std::string& id) {
    const auto t = dataset_timing(engine, id);
    if (!t.ok()) return;
    std::vector<std::string> w;
    const StreamTiming* cam = nullptr;
    const StreamTiming* imu = nullptr;
    for (const auto& s : t.value().streams) {
      if (s.stream == camera_stream) cam = &s;
      if (s.stream == imu_stream) imu = &s;
    }
    if (cam && cam->gaps > 0) {
      w.push_back("The pictures have " + std::to_string(cam->gaps) + (cam->gaps == 1 ? " gap" : " gaps") +
                  fmt(", the longest %.2f s: that part is missing.", cam->largest_interval_s));
    }
    // Not `gaps` for the IMU: receive times come in bursts, and a late sample is not a missing one.
    if (imu && !imu->loss_note.empty()) w.push_back("IMU data is missing: " + imu->loss_note + ".");
    if (cam && imu) {  // silent at an end: no gap between two samples
      const double late = static_cast<double>(imu->first_ns - cam->first_ns) * 1e-9, early = static_cast<double>(cam->last_ns - imu->last_ns) * 1e-9;
      if (std::abs(late) > 1) w.push_back(std::string(late > 0 ? "The IMU data" : "The pictures") + fmt(" began %.1f s later than the rest.", std::abs(late)));
      if (std::abs(early) > 1) w.push_back(std::string(early > 0 ? "The IMU data" : "The pictures") + fmt(" ended %.1f s before the rest.", std::abs(early)));
    }
    std::lock_guard<std::mutex> lock(mu);
    st.warnings.insert(st.warnings.end(), w.begin(), w.end());
  }

  std::function<bool(std::size_t)> progress_of(std::size_t total) {
    return [this, total](std::size_t done) {
      std::lock_guard<std::mutex> lock(mu);
      st.check_progress = static_cast<double>(done) / static_cast<double>(total);
      return !abandon;
    };
  }

  // The recording as it is on the disk decides.
  void check(const devices::RecordSummary& sum) {
    const auto written = [&](const std::string& s) {
      const auto it = sum.streams.find(s);
      return it == sum.streams.end() ? std::size_t{0} : it->second.written;
    };
    if (written(camera_stream) == 0) {
      return fail(st.camera_frames == 0 ? "No pictures arrived from the camera."
                                        : "The board was never seen held still, so nothing was kept. Check the board in Settings.");
    }
    if (rig && written(imu_stream) < 10) return fail("No data arrived from the IMU.");
    DatasetImport imp;
    imp.path = req.out_dir;
    imp.reader = "euroc_asl";
    imp.name = req.out_dir.filename().string();
    imp.bindings[camera_stream] = req.camera_sensor;
    if (rig) imp.bindings[imu_stream] = req.imu_sensor;
    auto d = engine.import_dataset(imp);
    if (!d.ok()) return fail(d.error().message);
    const std::string id = d.value().id;
    if (rig) note_timing(id);
    CollectVerdict v;
    // The sessions below are given the board as the user stated it, not as the live view guessed its print from one
    // picture: they decide it from a sample of the recording, as every run does, and the task keeps their answer.
    if (rig) {
      auto s = CameraImuCaptureSession::open(engine, id, camera_stream, imu_stream, req.target);
      if (!s.ok()) return fail(s.error().message);
      const std::size_t n = s.value()->frame_count(), stride = std::max<std::size_t>(1, (n + kMaxCheckedFrames - 1) / kMaxCheckedFrames);
      std::int64_t first = 0, last = 0;
      std::vector<std::size_t> used;
      for (std::size_t i = 0; i < n; i += stride) used.push_back(i);
      if (auto p = s.value()->camera().preload(used, progress_of(used.size())); !p.ok()) return fail(p.error().message);
      for (std::size_t i : used) {
        if (abandon) return;
        auto f = s.value()->frame(i);
        if (!f.ok()) return fail(f.error().message);
        if (i == 0) first = f.value().timestamp_ns;
        last = f.value().timestamp_ns;
      }
      if (abandon) return;
      v = judge_camera_imu(s.value()->status(), static_cast<double>(last - first) * 1e-9 * (1 + 1.0 / static_cast<double>(std::max<std::size_t>(1, n / stride))));
      settings = s.value()->task_settings();
    } else {
      auto s = CaptureSession::open(engine, id, camera_stream, req.target);
      if (!s.ok()) return fail(s.error().message);
      std::vector<std::size_t> all(s.value()->frame_count());
      std::iota(all.begin(), all.end(), std::size_t{0});
      if (auto p = s.value()->preload(all, progress_of(all.size())); !p.ok()) return fail(p.error().message);
      for (std::size_t i : all) {
        if (abandon) return;
        auto f = s.value()->frame(i);
        if (!f.ok()) return fail(f.error().message);
        if (f.value().detected) (void)s.value()->accept(i);  // every frame written was taken by the live rule
      }
      if (abandon) return;
      const TrialFit fit = s.value()->trial_job()();
      v = judge_intrinsics(s.value()->coverage(), s.value()->radial_reach(&fit), fit, limits);
      settings = s.value()->task_settings();
    }
    std::lock_guard<std::mutex> lock(mu);
    st.verdict = std::move(v);
    st.dataset_id = id;
    st.check_progress = 1;
    st.state = CollectState::Ready;
  }
  Json settings = Json::object();  // of the task; set before state Ready

  std::vector<std::string> data_warnings() const {  // under mu
    std::vector<std::string> w;
    if (imu_device_stamps > 50 && imu_device_stuck * 2 > imu_device_stamps) {
      w.push_back("The IMU's own timestamps stand still, so the time its data arrived is used. The time offset between camera and IMU "
                  "will be inexact. A GNSS-timed IMU does this until it has satellite time.");
    }
    const auto missing = [&](std::size_t lost, std::size_t got, const char* what) {
      if (lost == 0) return;
      w.push_back(std::to_string(lost) + " of " + std::to_string(lost + got) + " " + what + " were lost between the driver and mscal (" +
                  fmt("%.1f %%", 100.0 * static_cast<double>(lost) / static_cast<double>(lost + got)) + "): that part is missing.");
    };
    missing(st.camera_lost, st.camera_frames, "pictures");
    missing(st.imu_lost, st.imu_samples, "IMU samples");
    if (st.imu_unusable > 0 && st.state != CollectState::Ready) {  // then the recording's own count says it
      w.push_back(std::to_string(st.imu_unusable) + " IMU samples hold a value that is not a number and are left out: check the IMU's driver.");
    }
    if (st.state == CollectState::Recording) {
      const auto now = std::chrono::steady_clock::now();
      const auto silent = [&](std::size_t n, std::chrono::steady_clock::time_point at, const char* what) {
        const double s = std::chrono::duration<double>(now - at).count();
        if (n > 0 && s > 1) w.push_back(what + fmt(" for %.0f s.", s));
      };
      silent(st.camera_frames, image_at, "No picture has arrived");
      silent(st.imu_samples, imu_at, "No IMU data has arrived");
      const double t = std::chrono::duration<double>(std::chrono::steady_clock::now() - began).count();
      if (t > 3 && st.camera_frames == 0) w.push_back("No pictures from the camera yet.");
      if (t > 3 && req.kind == CollectKind::CameraImu && st.imu_samples == 0) w.push_back("No data from the IMU yet.");
    }
    if (st.state == CollectState::Recording && st.with_target == 0 && st.analysed >= 30) {
      w.push_back("The board is not recognised in any picture. If it is fully in view, check the board in Settings.");
    }
    if (adopted_width && shown.serial && std::abs(shown.width / shown.scale - static_cast<double>(adopted_width)) > 2) {
      w.push_back("The camera now delivers another picture size than it was calibrated with: calibrate the camera again.");
    }
    return w;
  }
};

Collector::Collector(std::unique_ptr<Impl> impl) : impl_(std::move(impl)) {}
Collector::~Collector() = default;

Result<std::unique_ptr<Collector>> Collector::start(Engine& engine, std::unique_ptr<devices::Device> device, CollectRequest req) {
  if (!device) return make_error("collect.input", "no source");
  auto cam = engine.find_sensor(req.camera_sensor);
  if (!cam.ok()) return cam.error();
  req.camera_sensor = cam.value().id;
  if (req.kind == CollectKind::CameraImu) {
    auto imu = engine.find_sensor(req.imu_sensor);
    if (!imu.ok()) return imu.error();
    req.imu_sensor = imu.value().id;
  }
  if (req.out_dir.empty()) {
    const fs::path base = engine.store().root() / "recordings" / (local_time_name() + "_" + to_string(req.kind));
    req.out_dir = base;
    std::error_code ec;
    for (int i = 2; fs::exists(req.out_dir, ec); ++i) req.out_dir = base.string() + "_" + std::to_string(i);
  }
  auto impl = std::make_unique<Impl>(engine, std::move(device), std::move(req));
  if (impl->req.kind == CollectKind::CameraImu) {
    auto s = CameraImuCaptureSession::live(engine, impl->req.camera_sensor, impl->req.target);
    if (!s.ok()) return s.error();
    impl->rig = std::move(s).value();
    for (const auto& a : engine.active_slots(false)) {
      if (a.slot_key != model::slot_key("camera_intrinsics", {impl->req.camera_sensor})) continue;
      if (const auto& r = a.run.result; r.contains("intrinsics")) {
        impl->adopted_width = r["intrinsics"].value("width", std::size_t{0});
        impl->adopted_height = r["intrinsics"].value("height", std::size_t{0});
      }
    }
    impl->st.verdict = judge_camera_imu(impl->rig->status(), 0);
  } else {
    auto s = CaptureSession::live(impl->req.target);
    if (!s.ok()) return s.error();
    impl->camera = std::move(s).value();
    impl->limits = limits_of(engine);
    impl->st.verdict = judge_intrinsics({}, {}, {}, impl->limits);
  }
  auto* p = impl.get();
  impl->controller = std::thread([p] { p->run(); });
  return std::unique_ptr<Collector>(new Collector(std::move(impl)));
}

void Collector::stop() { impl_->stop_requested = true; }

CollectStatus Collector::status() const {
  std::lock_guard<std::mutex> lock(impl_->mu);
  CollectStatus s = impl_->st;
  if (s.state == CollectState::Recording) {
    s.elapsed_s = std::chrono::duration<double>(std::chrono::steady_clock::now() - impl_->began).count();
  }
  const auto hz = [](std::size_t n, std::int64_t a, std::int64_t b) {
    return n > 1 && b > a ? static_cast<double>(n - 1) / (static_cast<double>(b - a) * 1e-9) : 0.0;
  };
  s.camera_hz = hz(s.camera_frames, impl_->image_first, impl_->image_last);
  s.imu_hz = hz(s.imu_samples, impl_->imu_first, impl_->imu_last);
  for (auto& w : impl_->data_warnings()) s.warnings.push_back(std::move(w));
  return s;
}

bool Collector::preview(CollectPreview& out, std::size_t after) const {
  std::lock_guard<std::mutex> lock(impl_->mu);
  if (impl_->shown.serial <= after) return false;
  out = impl_->shown;
  return true;
}

Result<TaskSpec> Collector::task() const {
  std::lock_guard<std::mutex> lock(impl_->mu);
  if (impl_->st.state != CollectState::Ready) return make_error("collect.state", "the recording has not been checked yet");
  TaskSpec t;
  t.kind = to_string(impl_->req.kind);
  t.name = impl_->req.out_dir.filename().string();
  t.sensors = {impl_->req.camera_sensor};
  if (impl_->rig) t.sensors.push_back(impl_->req.imu_sensor);
  t.dataset_ids = {impl_->st.dataset_id};
  t.settings = impl_->settings;
  return t;
}

const CollectRequest& Collector::request() const { return impl_->req; }

}  // namespace mscal::engine
