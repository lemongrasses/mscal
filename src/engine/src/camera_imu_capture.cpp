#include "mscal/engine/camera_imu_capture.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <map>
#include <optional>
#include <set>
#include <utility>

#include <opencv2/core.hpp>

#include "camera_imu/imu_support.hpp"      // PairSupport: the share of pairs the check looks at (private)
#include "camera_imu/observations.hpp"     // target_pose: the pose the run takes from a picture (private)
#include "camera_imu/rotation_offset.hpp"  // GyroSeries: the gyro means the run uses (private)
#include "mscal/data/dataset_reader.hpp"
#include "mscal/engine/engine.hpp"
#include "mscal/engine/guide_circle.hpp"

namespace mscal::engine {

namespace {
// While collecting, the turning is given less this many standard errors, and less this share at least (measured in
// docs/evidence/camera_imu_live.md): only some pictures are looked at, and they are timed by arrival, the run by stamps.
constexpr double kLiveErrors = 2.0, kLiveLeast = 0.15;
constexpr double kAtRest = 0.05;  // rad/s; the rig held in the hand turns more
constexpr double kFastTurn = 0.52;  // rad/s, 30 deg/s: from there on the rig's camera lost the board more and more often
// A turn is named when the rotation between IMU and camera is known to kSureDeg, after turning about two axes at least (after one,
// the rotation about it is open), when the IMU axis lies within kNamedDeg of one of the camera's, and the camera within
// kUprightDeg of upright (else "up and down" is not what the user sees). Once named it stays until the rotation is less sure than
// kUnsureDeg, so that the picture does not come and go.
constexpr double kSureDeg = 5, kUnsureDeg = 10, kNamedDeg = 25, kUprightDeg = 35, kTwoAxes = 0.05;  // the last in rad/s

std::array<RigTurn, 3> name_turns(const cv::Matx33d& R_cam_imu, const cv::Vec3d& up_imu) {
  std::array<RigTurn, 3> out{};
  const auto within = [](double cosine, double deg) { return cosine >= std::cos(deg * M_PI / 180); };
  const cv::Vec3d up = R_cam_imu * up_imu;  // the picture's upwards is -y
  if (cv::norm(up) < 1e-6 || !within(-up[1] / cv::norm(up), kUprightDeg)) return out;
  constexpr RigTurn kOf[3] = {RigTurn::Nod, RigTurn::LeftRight, RigTurn::SidewaysTilt};  // about the camera's x, y, z
  for (int a = 0; a < 3; ++a) {
    for (int c = 0; c < 3; ++c) if (within(std::abs(R_cam_imu(c, a)), kNamedDeg)) out[static_cast<std::size_t>(a)] = kOf[c];
  }
  return out;
}
}  // namespace

struct CameraImuCaptureSession::Impl {
  std::unique_ptr<CaptureSession> camera;
  std::vector<std::int64_t> imu_t;  // absolute ns, as the run times them; live: as counted last
  std::vector<std::array<double, 3>> gyro, accel;
  std::unique_ptr<algorithms::camera_imu::GyroSeries> rate;  // seconds after the first IMU sample
  bool clocks_known = true;
  double gravity = 9.81;
  double required = 0.2, required_support = 0.5, required_correlation = 0.9;
  algorithms::camera_imu::PairSupport support, stretches;
  std::int64_t stretch_ns = 1'000'000'000;  // two windows of the lever-arm fit
  double frame_dt_ns = 5e7;
  std::set<std::size_t> seen;
  data::StreamClock imu_by;        // what times the IMU
  data::StreamTimes camera_times;  // as the run times it; live: from what has come so far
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
  // What the run counts: the turning over pairs of neighbouring pictures with a pose, without those that disagree with
  // the gyro, by the run's own functions. Needs the intrinsics; without them the turning around the frames in view stands.
  std::optional<algorithms::camera_intrinsics::CameraModel> lens;
  std::optional<PictureRoom> picture_room;  // through that lens
  std::array<double, 2> board_m{};
  CircleRoom circle_room;
  double max_view_rms_px = 3.0, max_gap_factor = 1.6, max_shift_s = 0.1;
  std::map<std::int64_t, cv::Matx33d> poses;  // by the picture's time; live: by its arrival
  model::Json posed_target;                   // the board as it was then
  double pair_dt_s = 0;                       // the usual interval between the camera's pictures
  struct Counted {
    std::size_t poses = 0, pairs = 0, kept = 0;
    std::array<double, 3> rate_rms{}, excitation{};
    std::array<RigTurn, 3> turn{};
    double turn_error_deg = -1;
    double correlation = -1;
  };
  mutable Counted counted;

  void add_pose(const CaptureFrame& f, std::int64_t t) {
    if (!lens || camera->width() != lens->width || camera->height() != lens->height) return;
    if (camera->resolved_target() != posed_target) posed_target = camera->resolved_target(), poses.clear(), counted = {};
    const auto target = targets::from_json(posed_target);
    if (!target.ok()) return;
    std::vector<std::array<double, 2>> points;
    for (const auto& c : f.corners) points.push_back({c[0], c[1]});
    algorithms::camera_imu::AreaOfUse area;
    if (area_source != "none") area = {area_source, area_r, area_cx, area_cy};
    const auto p = algorithms::camera_imu::target_pose(*lens, target.value(), camera->corner_ids(f.index), points, area, max_view_rms_px);
    if (p.outcome == algorithms::camera_imu::TargetPose::Outcome::Posed) poses[t] = p.pose.R_ct;
  }

  std::size_t arrived = 0;  // live: pictures that came, also those nobody looked at

  // Solved again when there are more poses; live: always, as the times of all of them move with the clock's line.
  const Counted& count_pairs() const {
    namespace cx = algorithms::camera_imu;
    if ((!live && counted.poses == poses.size()) || imu_t.size() < 2) return counted;
    const bool named = counted.turn != std::array<RigTurn, 3>{};
    counted = {};
    counted.poses = poses.size();
    const auto seconds = [&](std::int64_t ns) { return static_cast<double>(ns - imu_t.front()) * 1e-9; };
    std::vector<double> t;
    std::vector<cv::Matx33d> R;
    for (const auto& [at, r] : poses) t.push_back(seconds(live ? camera_times.at(at) : at)), R.push_back(r);
    const auto rates = cx::camera_rates(t, R, max_gap_factor * (pair_dt_s > 0 ? pair_dt_s : frame_dt_ns * 1e-9));
    counted.pairs = rates.size();
    const cx::GyroSeries& series = *rate;
    const auto shift = cx::estimate_shift(rates, series, max_shift_s);
    if (!shift.ok) return counted;
    counted.correlation = shift.peak;
    const auto rot = cx::estimate_rotation(rates, series, shift.shift_s);
    if (!rot.ok) return counted;
    counted.pairs = rot.pairs, counted.kept = rot.inliers;
    // Live, only some of the pairs the run will have were looked at, and what they say may be more than all of them do. How
    // much more is estimated by leaving out an eighth of them at a time.
    double sure = 1;
    if (live) {
      constexpr std::size_t kParts = 8;
      std::vector<double> e;
      double turned2 = 0;
      for (std::size_t part = 0; part < kParts; ++part) {
        std::vector<cx::CameraRate> others;
        for (std::size_t i = 0; i < rates.size(); ++i) if (i % kParts != part) others.push_back(rates[i]);
        const auto r = cx::estimate_rotation(others, series, shift.shift_s);
        e.push_back(r.ok ? r.excitation[0] : 0);
        const double off = r.ok ? cx::rotation_angle_deg(rot.R_cam_imu, r.R_cam_imu) : 180;
        turned2 += off * off;
      }
      counted.turn_error_deg = std::sqrt(static_cast<double>(kParts - 1) / static_cast<double>(kParts) * turned2);
      if (counted.turn_error_deg <= (named ? kUnsureDeg : kSureDeg) && counted.pairs >= CameraImuCaptureStatus::kMinPairs && rot.excitation[1] >= kTwoAxes) {
        cv::Vec3d up(0, 0, 0);  // at rest an accelerometer shows upwards; turned to and fro, it does so in the mean
        for (const auto& a : accel) up += cv::Vec3d(a[0], a[1], a[2]);
        counted.turn = name_turns(rot.R_cam_imu, up);
      }
      double mean = 0, spread = 0;
      for (const double x : e) mean += x / static_cast<double>(kParts);
      for (const double x : e) spread += (x - mean) * (x - mean);
      const double share = arrived == 0 ? 0 : std::min(1.0, static_cast<double>(seen.size()) / static_cast<double>(arrived));
      const double error = std::sqrt(static_cast<double>(kParts - 1) / static_cast<double>(kParts) * spread * (1 - share));
      sure = rot.excitation[0] > 0 ? std::max(0.0, 1 - std::max(kLiveErrors * error / rot.excitation[0], kLiveLeast)) : 0;
    }
    for (std::size_t i = 0; i < 3; ++i) {
      counted.excitation[i] = sure * rot.excitation[static_cast<int>(i)], counted.rate_rms[i] = sure * rot.rate_rms[static_cast<int>(i)];
    }
    return counted;
  }

  // What became of the pictures taken in fast turning, and whether the rig turns now (that one live only).
  std::size_t fast = 0, fast_lost = 0;
  bool resting() const {
    const auto& t = imu_arrived;
    if (t.empty() || t.back() - t.front() < 2'000'000'000) return false;
    double sum = 0, count = 0;
    for (std::size_t i = t.size(); i-- > 0 && t.back() - t[i] <= 2'000'000'000;) {
      sum += gyro[i][0] * gyro[i][0] + gyro[i][1] * gyro[i][1] + gyro[i][2] * gyro[i][2], count += 1;
    }
    return std::sqrt(sum / count) < kAtRest;
  }

  // Live only. What came is kept by its arrival, and all that depends on a time is counted anew from that (KI-21): the line from a
  // stream's own clock to the computer's moves a little while more comes, and a clock can turn out to be of no use.
  bool live = false;
  data::LiveStreamTimes camera_clock, imu_clock;
  std::vector<std::int64_t> imu_arrived;
  struct Looked {
    std::int64_t arrived = 0;
    bool detected = false, in_area = false;
  };
  std::vector<Looked> looked;
  std::vector<double> norms;

  void set_rate() {
    std::vector<double> ts(imu_t.size());
    std::vector<cv::Vec3d> w(imu_t.size());
    for (std::size_t i = 0; i < imu_t.size(); ++i) {
      ts[i] = static_cast<double>(imu_t[i] - imu_t[0]) * 1e-9;
      w[i] = {gyro[i][0], gyro[i][1], gyro[i][2]};
    }
    rate = std::make_unique<algorithms::camera_imu::GyroSeries>(std::move(ts), std::move(w));
  }

  // Times everything as the run would, had the recording ended here, and counts what a recording adds up picture by picture.
  void time_live() {
    if (imu_arrived.size() < 2) return;
    camera_times = camera_clock.count();
    const auto& own = imu_clock.count();
    imu_by = own.clock;
    imu_t.clear();
    for (const auto t : imu_arrived) imu_t.push_back(own.at(t));
    set_rate();
    auto v = norms;  // |a| at rest is mostly gravity: the median, as for a recording
    std::nth_element(v.begin(), v.begin() + static_cast<std::ptrdiff_t>(v.size() / 2), v.end());
    gravity = v[v.size() / 2];
    support = {}, stretches = {};
    M = cv::Matx33d::zeros(), n = acc_n = acc_dyn2 = 0;
    used_samples.clear();
    fast = fast_lost = 0;
    for (const auto& x : looked) {
      const std::int64_t t = camera_times.at(x.arrived);
      count_fast(t, x.detected);
      if (x.in_area) add_motion(t);
    }
  }

  std::int64_t half_ns() const { return static_cast<std::int64_t>(frame_dt_ns / 2); }

  // Mean rate and accelerometer dynamics over the frame interval around a frame in view at `t`.
  void add_motion(std::int64_t t) {
    if (imu_t.empty()) return;
    const std::int64_t half = half_ns();
    auto lo = std::lower_bound(imu_t.begin(), imu_t.end(), t - half);
    if (t - half >= imu_t.front() && t + half <= imu_t.back()) {
      // Converted as the sample times are, so that an end that falls on the last sample is still inside.
      const auto at = [&](std::int64_t ns) { return static_cast<double>(ns - imu_t.front()) * 1e-9; };
      const double t0 = at(t - half), t1 = at(t + half);
      stretches.add(*rate, at(t - stretch_ns), at(t));
      if (!support.add(*rate, t0, t1)) return;  // a straight line across a gap is not motion; the run leaves it out
      const cv::Vec3d w = rate->mean(t0, t1);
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

  void count_fast(std::int64_t t, bool found) {
    if (imu_t.empty()) return;
    const auto near = std::lower_bound(imu_t.begin(), imu_t.end() - 1, t);
    const auto& w = gyro[static_cast<std::size_t>(near - imu_t.begin())];
    const bool quick = std::hypot(w[0], w[1], w[2]) > kFastTurn;
    fast += quick ? 1 : 0, fast_lost += quick && !found ? 1 : 0;
  }

  // Counts a frame that was looked at (once).
  void look(const CaptureFrame& f) {
    if (!seen.insert(f.index).second) return;
    if (live) looked.push_back({f.timestamp_ns, f.detected, false});
    else count_fast(camera_times.at(f.timestamp_ns), f.detected);
    if (!f.detected) return;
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
    if (live) {
      looked.back().in_area = true;
      add_pose(f, f.timestamp_ns);
      return;
    }
    add_pose(f, camera_times.at(f.timestamp_ns));
    add_motion(camera_times.at(f.timestamp_ns));
  }

  void look_beside(const CaptureFrame& f) {
    if (!picture_room || camera->width() != picture_room->width() || camera->height() != picture_room->height()) return;
    const auto& b = f.board;
    if (!(board_m[0] > 0)) board_m = board_size_m(camera->resolved_target());
    circle_room.look(f.timestamp_ns, b.wide > 0 && b.high > 0 ? std::optional(picture_room->beside(b.wide, b.high)) : std::nullopt);
  }

  void bind_threshold(Engine& engine, const model::Task* task) {
    auto algo = engine.registry().algorithm("camera_imu.accel_lever_arm");
    if (!algo) return;
    const auto info = algo->info();
    required = algorithms::check_limit(info, "rotational_excitation", task, required);
    required_support = algorithms::check_limit(info, "imu_support", task, required_support);
    required_correlation = algorithms::check_limit(info, "correlation_peak", task, required_correlation);
    model::Json settings = info.default_settings();
    if (task) settings.update(task->settings);
    const auto number = [&](const char* key, double& v) { if (settings.contains(key) && settings[key].is_number()) v = settings[key].get<double>(); };
    number("max_view_rms_px", max_view_rms_px), number("max_gap_factor", max_gap_factor), number("max_shift_s", max_shift_s);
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
      if (auto m = algorithms::camera_intrinsics::CameraModel::from_json(p.value().values); m.ok()) lens = m.value(), picture_room = PictureRoom::through(p.value().values);
    }
  }
  double validated = 0;
  if (!external && !camera_sensor.empty()) {
    const std::string key = model::slot_key("camera_intrinsics", {camera_sensor});
    for (const auto& st : engine.active_slots(false)) {
      if (st.slot_key != key) continue;
      adopted = true;
      stale = !usable_as_input(st);
      if (auto m = algorithms::camera_intrinsics::CameraModel::from_json(st.run.result); !stale && m.ok()) lens = m.value(), picture_room = PictureRoom::through(st.run.result);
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

std::vector<std::size_t> neighbouring_pairs(std::size_t frames, std::size_t every) {
  std::vector<std::size_t> out;
  const std::size_t stretch = 2 * std::max<std::size_t>(1, every);  // of pictures, with one pair somewhere in it
  for (std::size_t start = 0; start < frames; start += stretch) {
    const std::size_t n = std::min(stretch, frames - start);
    auto x = static_cast<std::uint32_t>(start / stretch + 1);  // mixed up, the same every time
    for (int i = 0; i < 2; ++i) x = ((x >> 16) ^ x) * 0x45d9f3bU;
    x ^= x >> 16;
    const std::size_t at = start + (n > 2 ? x % (n - 1) : 0);
    out.push_back(at);
    if (at + 1 < frames) out.push_back(at + 1);
  }
  return out;
}

CameraImuCaptureSession::CameraImuCaptureSession(std::unique_ptr<Impl> impl) : impl_(std::move(impl)) {}
CameraImuCaptureSession::~CameraImuCaptureSession() = default;

Result<std::unique_ptr<CameraImuCaptureSession>> CameraImuCaptureSession::open(Engine& engine, const std::string& dataset_id,
                                                                               const std::string& camera_stream,
                                                                               const std::string& imu_stream,
                                                                               const model::Json& target, const model::Task* task,
                                                                               const CameraImuReviewOptions& options) {
  auto impl = std::make_unique<Impl>();
  CaptureOptions only_corners;
  only_corners.lit_area = false;
  auto cam = CaptureSession::open(engine, dataset_id, camera_stream, target, only_corners);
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
    const auto own = reader.value()->stream_times(imu_stream);
    own.apply(cols.value());
    impl->imu_by = own.clock;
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
  impl->set_rate();
  std::nth_element(norms.begin(), norms.begin() + static_cast<std::ptrdiff_t>(norms.size() / 2), norms.end());
  impl->gravity = norms[norms.size() / 2];
  if (impl->camera->frame_count() > 1) {
    const auto first = impl->camera->frame(0), last = impl->camera->frame(impl->camera->frame_count() - 1);
    if (first.ok() && last.ok()) {
      impl->frame_dt_ns = static_cast<double>(last.value().timestamp_ns - first.value().timestamp_ns) /
                          static_cast<double>(impl->camera->frame_count() - 1);
    }
  }
  if (auto frames = reader.value()->image_frames(impl->camera->stream()); frames.ok() && frames.value().size() > 1) {
    impl->camera_times.apply(frames.value());
    std::vector<double> dt;
    for (std::size_t i = 1; i < frames.value().size(); ++i) {
      dt.push_back(static_cast<double>(frames.value()[i].timestamp_ns - frames.value()[i - 1].timestamp_ns) * 1e-9);
    }
    std::nth_element(dt.begin(), dt.begin() + static_cast<std::ptrdiff_t>(dt.size() / 2), dt.end());
    impl->pair_dt_s = dt[dt.size() / 2];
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
  CaptureOptions only_corners;
  only_corners.lit_area = false;
  auto cam = CaptureSession::live(target, only_corners);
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

void CameraImuCaptureSession::set_frames_arrived(std::size_t n) { impl_->arrived = n; }

void CameraImuCaptureSession::frame_arrived(const devices::Stamp& s) {
  if (impl_->live) impl_->camera_clock.add(s.host_ns, s.device_ns);
}

void CameraImuCaptureSession::set_ros_stamps() { impl_->camera_clock = impl_->imu_clock = data::LiveStreamTimes(true); }

void CameraImuCaptureSession::push_imu(const devices::ImuSample& s) {
  if (!impl_->live) return;
  const auto finite = [](const std::array<double, 3>& v) { return std::isfinite(v[0]) && std::isfinite(v[1]) && std::isfinite(v[2]); };
  impl_->imu_clock.add(s.stamp.host_ns, s.stamp.device_ns);  // also of one that is of no use: the recording has its times
  if (!finite(s.gyro) || !finite(s.accel)) return;  // one would spoil every mean after it; readers leave them out too
  if (!impl_->imu_arrived.empty() && s.stamp.host_ns <= impl_->imu_arrived.back()) return;  // the Recorder drops and counts it
  impl_->imu_arrived.push_back(s.stamp.host_ns);
  impl_->gyro.push_back(s.gyro);
  impl_->accel.push_back(s.accel);
  if (impl_->imu_arrived.size() % 10 == 1) impl_->norms.push_back(std::sqrt(s.accel[0] * s.accel[0] + s.accel[1] * s.accel[1] + s.accel[2] * s.accel[2]));
}

Result<CaptureFrame> CameraImuCaptureSession::push_frame(const devices::ImageSample& image, const std::string& stated) {
  frame_arrived(image.stamp);  // for a caller that passes on only what it wants looked at; else it is known already
  auto f = impl_->camera->push(image, stated);
  if (!f.ok()) return f.error();
  if (impl_->area_source == "declared" && impl_->area_cx == 0) {  // the image size is known from the first frame on
    impl_->area_cx = impl_->camera->width() / 2.0, impl_->area_cy = impl_->camera->height() / 2.0;
  }
  impl_->look(f.value());
  impl_->look_beside(f.value());
  return f;
}

Instruction differing_motions(const CameraImuCaptureStatus& s) {
  if (s.correlation < CameraImuCaptureStatus::kBelongTogether) return {Ask::NotTheSameMotion};
  if (!s.clock_failed()) return {Ask::AgreeTooLittle};
  Instruction i{Ask::AgreeTooLittleByArrival};
  i.camera_clock = s.camera_clock.failure(), i.imu_clock = s.imu_clock.failure();
  return i;
}

CameraImuCaptureStatus CameraImuCaptureSession::status(bool count_again) const {
  if (impl_->live && count_again) impl_->time_live();
  CameraImuCaptureStatus st;
  st.frames_seen = impl_->seen.size();
  st.frames_detected = impl_->detected;
  st.required_rad_s = impl_->required;
  st.clocks_known = impl_->clocks_known;
  st.camera_clock = impl_->camera_times.clock, st.imu_clock = impl_->imu_by;
  st.camera_unsure = impl_->live && impl_->camera_clock.jump_suspected(), st.imu_unsure = impl_->live && impl_->imu_clock.jump_suspected();
  // Overlap of the camera and IMU time spans.
  const auto& imu = impl_->live ? impl_->imu_arrived : impl_->imu_t;  // live: of all that came, not only up to the last count
  const auto when = [&](const CaptureFrame& f) { return impl_->live ? f.timestamp_ns : impl_->camera_times.at(f.timestamp_ns); };
  if (impl_->camera->frame_count() > 0 && !imu.empty()) {
    auto first = impl_->camera->frame(0), last = impl_->camera->frame(impl_->camera->frame_count() - 1);
    if (first.ok() && last.ok()) {
      const double lo = static_cast<double>(std::max(when(first.value()), imu.front()));
      const double hi = static_cast<double>(std::min(when(last.value()), imu.back()));
      st.overlap_s = std::max(0.0, (hi - lo) * 1e-9);
    }
  }
  st.as_the_run = impl_->lens.has_value();
  st.collecting = impl_->live, st.required_correlation = impl_->required_correlation;
  st.resting = impl_->live && impl_->resting();
  st.fast_turns_lost = impl_->fast >= 20 && 3 * impl_->fast_lost >= impl_->fast;
  st.board = impl_->camera->board_lately();
  st.room_deg = impl_->circle_room.deg(), st.too_near = impl_->circle_room.too_near();
  if (st.room_deg) st.away_m = impl_->picture_room->distance_m(impl_->board_m, *st.room_deg);
  if (st.as_the_run) {
    const auto& c = count_again ? impl_->count_pairs() : impl_->counted;
    st.pairs_looked_at = c.pairs, st.pairs_kept = c.kept;
    st.rate_rms = c.rate_rms, st.excitation = c.excitation;
    st.turn = c.turn, st.turn_error_deg = c.turn_error_deg;
    st.correlation = c.correlation;
  } else if (impl_->n > 0) {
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
  st.enough = st.excitation[0] >= st.required_rad_s && (!st.as_the_run || st.pairs_looked_at >= CameraImuCaptureStatus::kMinPairs) && st.imu_support >= st.required_support && st.stretches_enough && st.frames_in_area >= 20 && st.overlap_s > 0 && !st.motions_differ();
  // What to do, in the user's terms.
  char b[320];
  const Instruction words_only;  // no picture: said on purpose, a hint without either does not compile
  const auto hint = [&](std::string text, const Instruction& ask) { st.hints.push_back(std::move(text)), st.asks.push_back(ask); };
  if (st.frames_seen == 0) {
    hint("Play the recording: the target and the rotation are measured frame by frame.", words_only);
    return st;
  }
  if (!st.clocks_known) hint("The IMU file has no absolute times: camera and IMU cannot be matched in time.", words_only);
  else if (st.overlap_s <= 0) hint("Camera and IMU timestamps do not overlap: they are on different clocks or from different recordings.", {Ask::TimesApart});
  // Area of use of the intrinsics: frames the run will not pose, and whether the result can be formal.
  if (st.area_source == "none" || st.area_source == "declared") {
    hint(st.intrinsics_external
                           ? "The task binds external intrinsics: they have no validated area of use, so the camera-IMU result will "
                             "be Inconclusive (never formally validated). Calibrate, validate and adopt the intrinsics with mscal."
                       : !st.intrinsics_adopted
                           ? "No intrinsics adopted for this camera yet: calibrate, validate and adopt them first (the camera-IMU "
                             "run needs them; their validated area of use decides which corners it uses)."
                       : st.intrinsics_stale
                           ? "The adopted intrinsics are no longer valid (see the status): calibrate or validate them again; "
                             "until then their area of use is not counted and the camera-IMU result will not be formal."
                           : "The adopted intrinsics carry no validated area of use (validated before validator 1.2): validate them "
                             "again, or the camera-IMU result will be Inconclusive.",
         words_only);
  }
  if (st.area_source != "none" && st.frames_detected > st.frames_in_area) {
    std::snprintf(b, sizeof(b), "%zu of %zu frames with the target keep fewer than 12 corners inside the intrinsics' area of use "
                  "(r <= %.0f px) and will not be used: keep the target nearer the image centre.",
                  st.frames_detected - st.frames_in_area, st.frames_detected, st.area_radius_px);
    hint(b, words_only);
  }
  if (st.imu_pairs_with_gap > 0) {
    std::snprintf(b, sizeof(b), "The IMU data has gaps in %.0f %% of the motion (at most %.0f %%): check the IMU's connection and driver.",
                  100 * (1 - st.imu_support), 100 * (1 - st.required_support));
    hint(b, words_only);
  }
  if (!st.stretches_enough) {
    std::snprintf(b, sizeof(b), "The IMU data has gaps so often that only %zu frames follow %.1f s without one (at least 20): check the IMU's connection and driver.",
                  st.imu_stretches - st.imu_stretches_with_gap, static_cast<double>(impl_->stretch_ns) * 1e-9);
    hint(b, words_only);
  }
  const double visible = static_cast<double>(st.frames_detected) / static_cast<double>(st.frames_seen);
  if (visible < 0.5) {
    std::snprintf(b, sizeof(b), "The target is in view in %.0f %% of the frames: keep it in view (and sharp) while moving.", visible * 100);
    hint(b, {Ask::KeepBoardInMiddle});
  }
  if (st.motions_differ()) {
    const Instruction ask = differing_motions(st);
    std::snprintf(b, sizeof(b), ask.ask == Ask::NotTheSameMotion
                                    ? "Camera and IMU do not show the same motion (correlation %.2f, needs %.2f): are both on the same rig, and are these the right two streams?"
                                : ask.ask == Ask::AgreeTooLittleByArrival
                                    ? "(Correlation %.2f, needs %.2f.)"
                                    : "The target's motion and the IMU's agree too little (correlation %.2f, needs %.2f). Keep the whole target in the picture all the time: turn less far, or step back.",
                  st.correlation, st.least_correlation());
    hint(ask.ask == Ask::AgreeTooLittleByArrival ? sentence(ask) + " " + b : std::string(b), ask);
  }
  if (st.as_the_run && !impl_->live && st.pairs_looked_at < CameraImuCaptureStatus::kMinPairs) {
    std::snprintf(b, sizeof(b), "The rotation is counted between neighbouring frames, and %zu such pairs were looked at (at least %zu): play the "
                  "recording instead of jumping through it.", st.pairs_looked_at, CameraImuCaptureStatus::kMinPairs);
    hint(b, words_only);
  }
  const char* axis[3] = {"x", "y", "z"};
  for (int a = 0; a < 3; ++a) {
    if (st.rate_rms[static_cast<std::size_t>(a)] < st.required_rad_s) {
      std::snprintf(b, sizeof(b), "Rotation about the IMU %s axis is %.2f rad/s (needs %.2f): rotate more about %s.", axis[a],
                    st.rate_rms[static_cast<std::size_t>(a)], st.required_rad_s, axis[a]);
      hint(b, {Ask::TurnMore, {}, {}, a, st.turn[static_cast<std::size_t>(a)]});
    }
  }
  if (st.excitation[0] >= st.required_rad_s) {
    std::snprintf(b, sizeof(b), "The weakest rotation direction has %.2f rad/s: meets the %.2f of the excitation check.", st.excitation[0],
                  st.required_rad_s);
    hint(b, words_only);
    if (st.excitation[0] < 1.15 * st.required_rad_s) {
      hint("Close to the check: the run leaves out frame pairs whose camera rotation disagrees with the gyro and "
                         "may measure less. More rotation in the weakest direction gives a margin.", words_only);
    }
  } else if (st.rate_rms[0] >= st.required_rad_s && st.rate_rms[1] >= st.required_rad_s && st.rate_rms[2] >= st.required_rad_s) {
    std::snprintf(b, sizeof(b), "Every axis rotates, but always together (weakest direction %.2f rad/s): rotate about each axis separately too.",
                  st.excitation[0]);
    hint(b, {Ask::OneAxisAtATime});
  }
  if (st.accel_dynamic_rms < 0.2) {
    hint("Little translation (accelerometer barely changes): move the rig along every axis too, for the lever arm.", {Ask::MoveAlongAxes});
  }
  return st;
}

model::Json CameraImuCaptureSession::task_settings(const model::Json& base) const {
  model::Json s = base.is_object() ? base : model::Json::object();
  s["target"] = impl_->camera->resolved_target();
  return s;
}

}  // namespace mscal::engine
