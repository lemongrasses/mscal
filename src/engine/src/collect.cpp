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
#include <iterator>
#include <map>
#include <mutex>
#include <numeric>
#include <optional>
#include <sstream>
#include <thread>
#include <tuple>

#include <opencv2/imgproc.hpp>

#include "mscal/core/fs.hpp"
#include "mscal/data/dataset_reader.hpp"
#include "mscal/data/stamp_gaps.hpp"
#include "mscal/devices/gates.hpp"
#include "mscal/devices/recording_check.hpp"
#include "mscal/devices/native_camera.hpp"
#include "mscal/devices/ros2_device.hpp"
#include "mscal/devices/sources.hpp"
#include "mscal/engine/evidence.hpp"
#include "mscal/engine/recording.hpp"
#include "mscal/engine/sensor_pose.hpp"
#include "mscal/engine/timing.hpp"
#include "mscal/targets/target.hpp"
#include "sample_gray.hpp"

namespace mscal::engine {
namespace {

constexpr std::size_t kMinPictures = 15;      // min_views 10 after every 5th is held out, with a margin
constexpr double kMinCameraImuSeconds = 60;   // ADR-0006, the journey: 60 s of rotation about every axis
// camera-IMU: the judgement of a recording looks at about this many pictures, in neighbouring pairs, and then at all of them
// unless the turning is far too little (docs/evidence/camera_imu_live.md) or the camera is not calibrated: never enough then.
constexpr std::size_t kFirstLookFrames = 240;
constexpr int kPreviewWidth = 960;
constexpr double kDiskWarningSeconds = 120;
// "Pictures are being lost": in the last seconds by the camera's own stamps, so much of them, at so many places (KI-54).
constexpr double kLosingWithinS = 10, kLosingRatio = 0.03;
constexpr std::size_t kLosingGaps = 3;

std::string fmt(const char* f, double a, double b = 0) {
  char s[160];
  std::snprintf(s, sizeof(s), f, a, b);
  return s;
}

// The name and the sentence together, so that they cannot drift apart.
void tell(CollectVerdict& v, const Instruction& i) { v.ask = i, v.next = sentence(i); }

// The board set is not the one in the pictures. Never enough then, also where a piece of the board was taken for a board with fewer corners.
void say_other_board(CollectVerdict& v, const CaptureSession& camera) {
  if (const auto other = camera.other_board()) v.enough = false, tell(v, *other);
}

CollectBar bar(std::string id, std::string label, double progress, bool ok, std::string text) {
  CollectBar b;
  b.id = std::move(id), b.label = std::move(label), b.text = std::move(text);
  b.progress = std::clamp(progress, 0.0, 1.0), b.ok = ok;
  return b;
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

const char* to_string(CollectKind k) {
  switch (k) {
    case CollectKind::CameraIntrinsics: return "camera_intrinsics";
    case CollectKind::CameraImu: return "camera_imu";
    case CollectKind::LidarImu: return "lidar_imu";
  }
  return "";
}

IntrinsicsLimits limits_of(const Engine& engine) {
  IntrinsicsLimits l;
  if (auto algo = engine.registry().algorithm("camera_intrinsics.opencv")) {
    const auto info = algo->info();
    const auto read = [&](const char* id, double& v) { v = algorithms::check_limit(info, id, nullptr, v); };  // no task yet
    read("pose_diversity", l.tilt_deg);
    read("rms_px", l.rms_px);
    read("coverage_fraction", l.covered);
  }
  return l;
}

CollectVerdict judge_intrinsics(const CaptureCoverage& c, const RadialReach& r, const TrialFit& t, const IntrinsicsLimits& at,
                                const IntrinsicsMargin& margin) {
  CollectVerdict v;
  const IntrinsicsLimits limits{at.tilt_deg * margin.tilt, at.rms_px * margin.rms, at.covered * margin.covered};
  const std::size_t pictures = kMinPictures + margin.pictures;
  const auto percent = [](double p) { return fmt("%.0f %%", std::floor(100 * p)); };
  v.bars.push_back(bar("x", "Left – right", c.x, c.x >= 1, percent(c.x)));
  v.bars.push_back(bar("y", "Up – down", c.y, c.y >= 1, percent(c.y)));
  v.bars.push_back(bar("size", "Near – far", c.size, c.size >= 1, percent(c.size)));
  for (auto& b : v.bars) b.required = false;
  const bool tilted = t.solved && t.tilt_deg >= limits.tilt_deg;
  v.bars.push_back(bar("tilt", "Tilt", t.tilt_deg / limits.tilt_deg, tilted,
                       t.solved ? fmt("%.1f of %.1f°", t.tilt_deg, limits.tilt_deg) : std::string("after a few pictures")));
  // radial_coverage: the data plus one grid cell must reach the edge of the lit image (or the declared area).
  const double need = r.area_px - r.cell_px * (1 - margin.reach_cells), reach_px = margin.spare_picture ? r.spare_px : r.supported_px;
  const bool reached = (r.state == RadialReach::State::Reached || r.state == RadialReach::State::Tolerated) && reach_px >= need;
  const bool visited = r.support_visits >= margin.visits;  // else all of the reach comes from one visit
  const bool once = reached && !visited;  // the bar is then nearly full: far enough, not met
  v.bars.push_back(bar("reach", "Corners", once ? 0.9 : need > 0 ? reach_px / need : 0, reached && visited,
                       (need > 0 ? fmt("%.0f of %.0f px", reach_px, need) : std::string("–")) +
                           (once ? ", " + std::to_string(r.support_visits) + " of " + std::to_string(margin.visits) + " visits" : "")));
  const bool covered = r.covered >= limits.covered;
  v.bars.push_back(bar("area", "Area", limits.covered > 0 ? r.covered / limits.covered : 1, covered,
                       fmt("%.0f of %.0f %%", std::floor(100 * r.covered), 100 * limits.covered)));
  v.bars.push_back(bar("count", "Pictures taken", static_cast<double>(c.accepted) / static_cast<double>(pictures), c.accepted >= pictures,
                       std::to_string(c.accepted) + " of " + std::to_string(pictures)));
  const bool fits = t.solved && t.rms_px <= limits.rms_px;
  v.enough = fits && covered && std::all_of(v.bars.begin(), v.bars.end(), [](const CollectBar& b) { return b.ok || !b.required; });
  if (t.solved && !fits) {
    v.notes.push_back(fmt("The board's corners fit only to %.2f px (at most %.2f): check the board in Settings, keep it flat and hold it still.",
                          t.rms_px, limits.rms_px));
  }
  const auto far = std::min_element(r.quarter_px.begin(), r.quarter_px.end()) - r.quarter_px.begin();
  CollectMap& m = v.map;
  m.width = r.width, m.height = r.height;
  m.centre_x = r.centre_x, m.centre_y = r.centre_y;
  m.reached_px = reach_px, m.needed_px = std::max(0.0, need);
  m.columns = r.columns, m.rows = r.rows, m.cells = r.cells;
  std::optional<Instruction> better;  // the position bar furthest from full
  std::optional<std::array<double, 2>> better_at;
  if (!v.bars[2].ok) {
    better = Instruction{Ask::Closer};
  } else if (!v.bars[0].ok) {
    const bool left = c.x_min > 1 - c.x_max;
    better = Instruction{Ask::ToSide, {}, left ? Side::Left : Side::Right};
    better_at = {(left ? 0.1 : 0.9) * r.width, 0.5 * r.height};
  } else if (!v.bars[1].ok) {
    const bool top = c.y_min > 1 - c.y_max;
    better = Instruction{Ask::ToSide, {}, top ? Side::Top : Side::Bottom};
    better_at = {0.5 * r.width, (top ? 0.1 : 0.9) * r.height};
  }
  // Towards that corner of the picture, on the circle to reach.
  const auto point_to = [&](std::size_t q) {
    const double dx = (q == 1 || q == 2 ? r.width : 0) - r.centre_x, dy = (q >= 2 ? r.height : 0) - r.centre_y;
    const double k = std::min(1.0, m.needed_px / std::max(1.0, std::hypot(dx, dy)));
    v.corner = static_cast<int>(q);
    m.go_to = {r.centre_x + k * dx, r.centre_y + k * dy};
  };
  // Far enough out, but some corner was visited less than twice (KI-15): advice; only that all of the reach comes from one visit
  // decides, while collecting. The one visited least; of several the one visited longest ago, so that it is not the corner the
  // board is in.
  std::optional<Instruction> again;
  std::size_t again_in = 0;
  const std::size_t visits = std::accumulate(r.visits.begin(), r.visits.end(), std::size_t{0});  // 0: not counted
  if (reached && (visits > 0 || once)) {
    for (std::size_t q = 1; q < 4; ++q) {
      if (std::tie(r.visits[q], r.last_visit_ns[q]) < std::tie(r.visits[again_in], r.last_visit_ns[again_in])) again_in = q;
    }
    if (r.visits[again_in] == 0 && visits > 0) again = Instruction{Ask::IntoCornerToo, static_cast<int>(again_in)};
    else if (r.visits[again_in] == 1 || once) again = Instruction{Ask::CornerOnceMore, static_cast<int>(again_in)};
  }
  const bool one_visit = again && (once || r.support_visits == 1);  // all of the reach rests on it
  if (c.accepted == 0) tell(v, {Ask::ShowBoard});
  else if (t.solved && !tilted) tell(v, {Ask::TiltMore});
  else if (c.accepted >= 8 && !reached) {
    tell(v, {Ask::IntoCorner, static_cast<int>(far)});
    point_to(static_cast<std::size_t>(far));
  } else if (!v.enough && one_visit) tell(v, *again), point_to(again_in);
  else if (!v.enough && better) tell(v, *better), m.go_to = better_at;
  else if ((!covered || c.accepted < pictures) && again) tell(v, *again), point_to(again_in);
  else if (!covered || c.accepted < pictures || !t.solved) tell(v, {Ask::MorePlaces});
  else if (!fits) tell(v, {Ask::CheckBoard});
  else tell(v, {Ask::PressCompute});
  if (m.width == 0) m.go_to.reset();  // no picture yet
  if (v.enough && (one_visit || !better) && again) better = again;
  if (v.enough && better) v.notes.push_back("For an even better result: " + sentence(*better));
  return v;
}

bool ask_for_another_pose(CollectVerdict& v, const CaptureFrame& f) {
  if (v.enough || !v.corner || !f.detected) return false;
  double far = 0;
  for (const auto& c : f.corners) {
    const double dx = c[0] - v.map.centre_x, dy = c[1] - v.map.centre_y;
    if ((dy >= 0 ? (dx >= 0 ? 2 : 3) : (dx >= 0 ? 1 : 0)) == *v.corner) far = std::max(far, std::hypot(dx, dy));
  }
  if (far >= v.map.needed_px) {
    v.map.go_to.reset();  // the board is there
    tell(v, {Ask::TiltHere});
    return true;
  }
  // Nearly there. Further away, asking for the corner says it all.
  const double short_px = v.map.needed_px - far;
  if (far <= 0 || short_px > std::min(v.map.width / 8.0, v.map.height / 6.0)) return false;
  tell(v, {Ask::FurtherInCorner, v.corner, {}, {}, RigTurn::Unknown, static_cast<int>(std::ceil(100 * short_px / v.map.width))});
  return true;
}

CollectVerdict judge_intrinsics_live(const CaptureCoverage& coverage, const RadialReach& reach, const RadialReach& fitted,
                                     const TrialFit& trial, const IntrinsicsLimits& limits, bool board_settled, bool said) {
  if (said) {
    if (auto v = judge_intrinsics(coverage, reach, trial, limits); v.enough) return v;
  }
  auto v = judge_intrinsics(coverage, reach, trial, limits, kLiveMargin);
  if (v.enough && !(board_settled && judge_intrinsics(coverage, fitted, trial, limits, kLiveMargin).enough)) {
    v.enough = false;
    tell(v, {Ask::HoldOn});
    v.notes.clear();
  }
  return v;
}

static std::vector<std::string> timed_lines(const CameraImuCaptureStatus& s) {
  std::vector<std::string> out;
  for (const auto& [name, clock] : {std::pair("Camera", &s.camera_clock), std::pair("IMU", &s.imu_clock)}) {
    if (const std::string how = data::timed_by_text(*clock); !how.empty()) out.push_back(std::string(name) + ": timed " + how);
  }
  return out;
}

CollectVerdict judge_camera_imu(const CameraImuCaptureStatus& s, double duration_s, bool said_enough) {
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
  if (s.motions_differ()) {  // the same
    v.bars.push_back(bar("correlation", "Same motion seen", std::max(0.0, s.correlation) / s.least_correlation(), false,
                         fmt("%.2f of %.2f", s.correlation, s.least_correlation())));
  }
  v.too_short = duration_s < kMinCameraImuSeconds;
  v.bars.push_back(bar("time", "Time", duration_s / kMinCameraImuSeconds, duration_s >= kMinCameraImuSeconds,
                       fmt("%.0f of %.0f s", std::floor(duration_s), kMinCameraImuSeconds)));
  // Without the camera's calibration there are no poses, and what the run will count of the turning is not known.
  const bool calibrated = s.intrinsics_adopted && !s.intrinsics_stale;
  const bool full = s.enough && std::all_of(v.bars.begin(), v.bars.end(), [](const CollectBar& b) { return b.ok; });
  const bool unsure = s.camera_unsure || s.imu_unsure, wait = full && unsure && !said_enough;
  v.enough = full && calibrated && !wait;
  const auto weakest = std::min_element(s.rate_rms.begin(), s.rate_rms.end());
  CollectTurns turns;
  for (std::size_t a = 0; a < 3; ++a) turns.share[a] = v.bars[a].progress, turns.ok[a] = v.bars[a].ok;
  turns.turn = s.turn;
  turns.apart = v.bars[3].progress, turns.apart_ok = v.bars[3].ok;
  if (s.frames_seen == 0) tell(v, {Ask::PointAtBoard});
  else if (breaking) tell(v, {Ask::ImuBreaksOff});
  else if (visible < 0.5 || (s.board.often && !full)) tell(v, {Ask::KeepBoardInMiddle});
  else if (*weakest < s.required_rad_s) {
    turns.next = static_cast<int>(weakest - s.rate_rms.begin());
    // A smaller turn at the same pace keeps the board in the picture and blurs it less; a slower one is too weak. Not a sideways tilt: that hardly moves the picture.
    const RigTurn turn = s.turn[static_cast<std::size_t>(turns.next)];
    tell(v, {s.fast_turns_lost && turn != RigTurn::SidewaysTilt ? Ask::TurnLessFar : Ask::TurnMore, {}, {}, turns.next, turn});
  } else if (s.excitation[0] < s.required_rad_s) {
    tell(v, {Ask::OneAxisAtATime});
    turns.one_at_a_time = true;
  }
  else if (s.motions_differ()) tell(v, differing_motions(s));
  else if (v.too_short) tell(v, {Ask::KeepTurning});
  else if (!full && s.overlap_s <= 0) tell(v, {Ask::TimesApart});
  else if (!unbroken) tell(v, {Ask::MoreWithoutGaps});
  else if (!full) tell(v, {Ask::SeeBoardMore});
  else if (!calibrated) tell(v, {Ask::CameraFirst});
  else if (wait) tell(v, {s.camera_unsure ? Ask::CameraClockChecked : Ask::ImuClockChecked});
  // ENOUGH stays, but the page does not send the user on yet: if the clock did jump, the check after Stop times that stream by arrival.
  else if (unsure) tell(v, {s.camera_unsure ? Ask::CameraClockCheckedStill : Ask::ImuClockCheckedStill});
  else tell(v, {Ask::PressCompute});
  if (s.frames_seen > 0) v.turns = turns;
  if (s.resting && s.pairs_looked_at > 0) v.notes.push_back("Keep turning until you press Stop: standing still lowers what has been measured.");
  if (!s.intrinsics_adopted) v.notes.push_back("Calibrate the camera first: this step needs its result.");
  else if (s.intrinsics_stale) v.notes.push_back("The camera calibration in use is out of date: calibrate the camera again first.");
  if (v.enough && s.agree_only_partly() && s.clock_failed()) {
    v.notes.push_back(by_arrival(s.camera_clock.failure(), s.imu_clock.failure(), true) + ", and the board's motion and the IMU's agree only partly so far (" +
                      fmt("%.2f; the result needs %.2f", s.correlation, s.required_correlation) + "). The check after Stop decides.");
  } else if (v.enough && s.agree_only_partly()) {
    v.notes.push_back("The board's motion and the IMU's agree only partly so far (" + fmt("%.2f; the result needs %.2f", s.correlation, s.required_correlation) +
                      "). Keep the whole board in the picture all the time: turn less far, or step back. The check after Stop decides.");
  }
  if (v.enough && s.accel_dynamic_rms < 0.2) {
    v.notes.push_back("The rig was turned but hardly moved: the rotation can be solved, the distance between camera and IMU only poorly.");
    v.short_of = Missing::Pushing;
  }
  return v;
}

void ClockWatch::watch(const CameraImuCaptureStatus& s, bool said_enough, CollectVerdict& v) {
  const bool camera_failed = camera_ran_ && !s.camera_clock.by_stamps(), imu_failed = imu_ran_ && !s.imu_clock.by_stamps();
  camera_ran_ = s.camera_clock.by_stamps(), imu_ran_ = s.imu_clock.by_stamps();
  if (v.enough) why_ = Ask::Other;
  else if (said_enough && (camera_failed || imu_failed)) why_ = camera_failed ? Ask::CameraClockFailed : Ask::ImuClockFailed;
  if (why_ != Ask::Other) tell(v, {why_});
}

CollectVerdict judge_lidar_imu(const LidarImuCaptureStatus& s) {
  CollectVerdict v;
  const char* axis[3] = {"x", "y", "z"};
  // The first four as for camera + IMU: an axis's rate is never below the weakest direction, so the axis bars are met
  // whenever "Each turn on its own", which the check uses, is.
  for (std::size_t a = 0; a < 3; ++a) {
    v.bars.push_back(bar(std::string("rate_") + axis[a], std::string("Turn about ") + axis[a], s.rate_rms[a] / s.required_rad_s,
                         s.rate_rms[a] >= s.required_rad_s, fmt("%.2f of %.2f rad/s", s.rate_rms[a], s.required_rad_s)));
  }
  v.bars.push_back(bar("weakest", "Each turn on its own", s.excitation[0] / s.required_rad_s, s.excitation[0] >= s.required_rad_s,
                       fmt("%.2f of %.2f rad/s", s.excitation[0], s.required_rad_s)));
  v.bars.push_back(bar("speed_change", "Change of speed", s.angular_acceleration[0] / s.required_rad_s2,
                       s.angular_acceleration[0] >= s.required_rad_s2, fmt("%.2f of %.2f rad/s²", s.angular_acceleration[0], s.required_rad_s2)));
  const double support = s.pairs + s.gap_pairs ? static_cast<double>(s.pairs) / static_cast<double>(s.pairs + s.gap_pairs) : 1.0;
  if (s.gap_pairs > 0) {  // only when there is something to say
    v.bars.push_back(bar("imu_support", "IMU without gaps", support / s.required_support, support >= s.required_support,
                         fmt("%.0f %% of the scans", std::floor(100 * support))));
  }
  v.bars.push_back(bar("scans", "Scans", static_cast<double>(s.pairs) / static_cast<double>(std::max<std::size_t>(1, s.required_pairs)),
                       s.pairs >= s.required_pairs, fmt("%.0f of %.0f", static_cast<double>(s.pairs), static_cast<double>(s.required_pairs))));
  v.enough = s.enough && std::all_of(v.bars.begin(), v.bars.end(), [](const CollectBar& b) { return b.ok; });
  const auto weakest = std::min_element(s.rate_rms.begin(), s.rate_rms.end());
  CollectTurns turns;
  for (std::size_t a = 0; a < 3; ++a) turns.share[a] = v.bars[a].progress, turns.ok[a] = v.bars[a].ok;
  turns.apart = v.bars[3].progress, turns.apart_ok = v.bars[3].ok;
  const bool breaking = s.pairs + s.gap_pairs >= 20 && support < s.required_support;
  if (s.scans == 0) tell(v, {Ask::PointAtWalls});
  else if (!s.clocks_known) tell(v, {Ask::NoTimes});
  else if (s.pairs + s.gap_pairs > 0 && s.overlap_s <= 0) tell(v, {Ask::LidarTimesApart});
  else if (breaking) tell(v, {Ask::ImuBreaksOff});
  else if (s.pairs == 0) tell(v, {Ask::KeepMoving});
  else if (*weakest < s.required_rad_s) {
    turns.next = static_cast<int>(weakest - s.rate_rms.begin());
    tell(v, {Ask::TurnFaster, {}, {}, turns.next});
  } else if (s.excitation[0] < s.required_rad_s) {
    tell(v, {Ask::OneAxisAtATime});
    turns.one_at_a_time = true;
  } else if (s.angular_acceleration[0] < s.required_rad_s2) {
    tell(v, {Ask::ChangeSpeed});
  } else if (s.pairs < s.required_pairs) {
    tell(v, {Ask::KeepTurningForScans});
  } else if (!v.enough) {
    tell(v, {Ask::MoreScansWithoutGaps});
  } else {
    tell(v, {Ask::PressCompute});
  }
  if (s.scans > 0) v.turns = turns;
  v.notes.push_back("Whether the LiDAR can follow its scans (walls and corners in view) shows only after Compute.");
  v.notes.push_back("A LiDAR + IMU result is a candidate: its checks can pass, its accuracy is not formally accepted.");
  return v;
}

// So low that camera and IMU did not make the same motion; above it they nearly agree.
static bool another_motion(const model::CheckResult& c) {
  return c.id == "correlation_peak" && c.value.is_number() && c.value.get<double>() < CameraImuCaptureStatus::kBelongTogether;
}

std::string collect_advice(CollectKind kind, const model::CheckResult& c, bool too_short) {
  if (c.status == model::CheckStatus::Skipped && !c.reason.empty()) return c.reason;
  const CheckAdvice a = check_advice(to_string(kind), c.id, {too_short, another_motion(c)});
  // LiDAR + IMU has no short wording of its own yet: its full advice is already one sentence.
  return a.brief.empty() && kind == CollectKind::LidarImu ? a.full : a.brief;
}

std::vector<std::string> collect_result_notes(CollectKind kind, const model::Run& run, const model::Validation& validation) {
  std::vector<std::string> notes;
  if (const std::string by_hand = chosen_by_hand(run.settings); !by_hand.empty()) notes.push_back("Pictures chosen by hand: " + by_hand + ".");
  if (const std::string p = targets::print_note(run.diagnostics); !p.empty()) notes.push_back(p + ".");
  if (const std::string t = data::stream_times_note(run.diagnostics); !t.empty()) notes.push_back(t + ".");
  if (const std::string n = position_note(to_string(kind), validation, true); !n.empty()) notes.push_back(n);
  if (kind == CollectKind::LidarImu) {  // the first of them that is over its limit: they mostly come together
    const auto off = std::find_if(validation.checks.begin(), validation.checks.end(), [](const auto& c) {
      return c.check_class == model::CheckClass::Advisory && c.id.rfind("gyro_", 0) == 0 && c.enabled && c.status == model::CheckStatus::Failed && !c.reason.empty();
    });
    if (off != validation.checks.end()) notes.push_back("About the LiDAR's path: " + off->reason + ".");
  }
  return notes;
}

namespace {

// How a check is said to the user. `shown`: also when it passed.
struct PlainCheck {
  const char* label;
  const char* number;  // format of value and limit
  const char* unit;
  bool shown = false;
  double times = 1;
  const char* same_as = "";  // the bar of the recording that says the same
};
const PlainCheck* plain_check(const std::string& id) {
  static const std::map<std::string, PlainCheck> all = {
      // camera
      {"result_valid", {"Usable camera", "", ""}},
      {"min_views", {"Pictures used", "%.0f", "", false, 1, "count"}},
      {"independent_frames", {"Different pictures", "%.0f", ""}},
      {"pose_diversity", {"Tilt", "%.1f", "°", false, 1, "tilt"}},
      {"radial_coverage", {"Corners", "%.0f", " px", false, 1, "reach"}},
      {"distortion_monotonic", {"Lens shape at the edge", "", ""}},
      {"coverage_fraction", {"Area", "%.0f", " %", false, 100, "area"}},
      {"rms_px", {"Error", "%.2f", " px", true}},
      {"holdout_rms_px", {"Error, test pictures", "%.2f", " px", true}},
      {"max_view_rms_px", {"Error, worst picture", "%.2f", " px"}},
      // with an IMU
      {"rotational_excitation", {"Turning speed", "%.2f", " rad/s", true}},
      {"correlation_peak", {"Same motion seen", "%.2f", "", true}},
      {"residual_rms", {"Error, turning", "%.3f", " rad/s", true}},
      {"gravity_magnitude", {"Error, gravity", "%.2f", " m/s²"}},
      {"trajectory_scale", {"Error, distance", "%.1f", " %", false, 100}},
      {"segment_rotation_diff", {"Halves differ, turn", "%.2f", "°"}},
      {"segment_timeshift_diff", {"Halves differ, time", "%.1f", " ms"}},
      {"segment_translation_diff", {"Halves differ, place", "%.0f", " mm", false, 1000}},
      {"accel_residual_rms", {"Error, moving", "%.2f", " m/s"}},
      {"refined_reprojection_rms", {"Error, pictures", "%.2f", " px", true}},
      {"imu_support", {"IMU without gaps", "%.0f", " %", false, 100}},
      {"inlier_fraction", {"Pictures that fit", "%.0f", " %", false, 100}},
      // with a LiDAR
      {"angular_acceleration_excitation", {"Change of speed", "%.2f", " rad/s²", true}},
      {"odometry_failed_pairs", {"Scans not followed", "%.0f", ""}},
  };
  const auto it = all.find(id);
  return it == all.end() ? nullptr : &it->second;
}

double number_of(const Json& j, const char* key) {
  return j.is_object() && j.contains(key) && j[key].is_number() ? j[key].get<double>() : 0.0;
}

}  // namespace

// What a check that failed says is missing. One that was skipped measured nothing, so nothing is known to be missing.
static Missing missing_of(CollectKind kind, const model::CheckResult& c) {
  if (c.status != model::CheckStatus::Failed) return Missing::Nothing;
  static const std::map<std::string, Missing> camera = {
      {"pose_diversity", Missing::Tilt}, {"radial_coverage", Missing::Corners}, {"distortion_monotonic", Missing::Corners}, {"coverage_fraction", Missing::Area},
      {"rms_px", Missing::BoardThatFits}, {"holdout_rms_px", Missing::FlatBoard}, {"max_view_rms_px", Missing::FlatBoard}};
  static const std::map<std::string, Missing> with_imu = {
      {"rotational_excitation", Missing::Turning}, {"segment_translation_diff", Missing::Pushing}, {"imu_support", Missing::ImuWithoutGaps}};
  // With a LiDAR the scale is off for a reason of its own (KI-4), which pushing does not mend.
  if (kind == CollectKind::CameraImu && c.id == "trajectory_scale") return Missing::Pushing;
  // Where it is another motion the board is not the matter.
  if (kind == CollectKind::CameraImu && c.id == "correlation_peak") return c.value.is_number() && !another_motion(c) ? Missing::WholeBoard : Missing::Nothing;
  const auto& names = kind == CollectKind::CameraIntrinsics ? camera : with_imu;
  const auto it = names.find(c.id);
  return it == names.end() ? Missing::Nothing : it->second;
}

// Whether `a` says all that `b` says: word for word, but for the full stop where `b` ends and `a` may go on.
static bool says_all_of(const std::string& a, const std::string& b) {
  return a.find(!b.empty() && b.back() == '.' ? b.substr(0, b.size() - 1) : b) != std::string::npos;
}

CollectResult collect_result(CollectKind kind, const model::Run& run, const model::Validation& validation, bool too_short) {
  CollectResult r;
  r.passed = validation.outcome == model::Outcome::Passed;
  const Json area = validation.data.is_object() ? validation.data.value("area_of_use", Json::object()) : Json::object();
  const double any_two = number_of(area, "supported_radius_any_two_px");
  const double reached = number_of(area, "supported_radius_px");
  std::vector<Missing> about;  // of each advice
  for (const auto& c : validation.checks) {
    if (c.check_class == model::CheckClass::Advisory || !c.enabled) continue;
    const bool ok = c.status == model::CheckStatus::Passed;
    const PlainCheck* p = plain_check(c.id);
    if (!ok) {
      std::string a = collect_advice(kind, c, too_short);
      Missing missing = missing_of(kind, c);
      if (c.id == "radial_coverage" && c.value.is_number() && c.threshold.is_number() && any_two > reached &&
          c.value.get<double>() + any_two - reached >= c.threshold.get<double>()) {
        a = "Bring the board into the corners of the picture more than once: the pictures that reach far enough are all from one moment.";
      }
      if (kind == CollectKind::CameraImu && c.id == "correlation_peak" && c.status == model::CheckStatus::Failed && c.value.is_number()) {
        CameraImuCaptureStatus s;  // as the page after Stop says it, when a clock failed
        s.correlation = c.value.get<double>();
        s.camera_clock = data::recorded_clock(run.diagnostics, "camera"), s.imu_clock = data::recorded_clock(run.diagnostics, "IMU");
        if (const Instruction i = differing_motions(s); i.ask == Ask::AgreeTooLittleByArrival) a = sentence(i), missing = Missing::Nothing;
      }
      if (!r.passed && !a.empty() && std::none_of(r.advice.begin(), r.advice.end(), [&](const std::string& said) { return says_all_of(said, a); })) {
        // It stands where the first it says all of stood.
        const auto at = std::find_if(r.advice.begin(), r.advice.end(), [&](const std::string& said) { return says_all_of(a, said); });
        if (at == r.advice.end()) {
          r.advice.push_back(a), about.push_back(missing);
        } else {
          const auto k = static_cast<std::size_t>(at - r.advice.begin());
          r.advice[k] = a, about[k] = missing;
          for (std::size_t i = r.advice.size() - 1; i > k; --i) {
            if (says_all_of(a, r.advice[i])) r.advice.erase(r.advice.begin() + static_cast<std::ptrdiff_t>(i)), about.erase(about.begin() + static_cast<std::ptrdiff_t>(i));
          }
        }
      }
      r.details.push_back((c.title.empty() ? c.id : c.title) + (c.reason.empty() ? "" : ": " + c.reason));
    } else if (!p || !p->shown) {
      continue;
    }
    CollectBar b = bar(c.id, p ? p->label : c.title.empty() ? c.id : c.title, ok ? 1 : 0, ok, ok ? "yes" : "no");
    if (p) b.same_as = p->same_as;
    if (c.status != model::CheckStatus::Passed && c.status != model::CheckStatus::Failed) {
      b.text = "not measured";
    } else if (c.value.is_number() && c.threshold.is_number() && (c.comparator == ">=" || c.comparator == "<=")) {
      const double k = p ? p->times : 1;
      double value = k * c.value.get<double>(), limit = k * c.threshold.get<double>();
      // Said as while collecting: how far pictures from two holds reach, against what that has to be.
      if (c.id == "radial_coverage" && reached > 0) limit -= value - reached, value = reached;
      // Rounded away from the limit: one that failed never reads as if it had met it.
      const char* number = p && *p->number ? p->number : "%.3g";
      std::string v = fmt(number, value);
      const std::string l = fmt(number, limit), unit = p ? p->unit : c.unit.empty() ? "" : " " + c.unit;
      if (!ok && v == l) v = (c.comparator == ">=" ? "just under " : "just over ") + l;
      if (c.comparator == ">=") {
        b.text = v + ", needs " + l + unit;
        b.progress = limit > 0 ? std::clamp(value / limit, 0.0, 1.0) : (ok ? 1 : 0);
      } else {
        b.text = v + ", at most " + l + unit;
        b.limit_at = 2.0 / 3;
        b.progress = limit > 0 ? std::clamp(b.limit_at * value / limit, 0.0, 1.0) : (ok ? 0 : 1);
      }
    }
    r.bars.push_back(std::move(b));
  }
  if (!about.empty()) r.missing = about[0];
  if (about.size() > 1) r.also = about[1];
  if (const std::string shape = board_shape_text(&validation); !shape.empty()) r.details.push_back("Board shape: " + shape);
  std::stable_partition(r.bars.begin(), r.bars.end(), [](const CollectBar& b) { return !b.ok; });
  r.notes = collect_result_notes(kind, run, validation);
  const Json centre = area.is_object() ? area.value("principal_point", Json()) : Json();
  if (kind == CollectKind::CameraIntrinsics && run.result.is_object() && centre.is_array() && centre.size() == 2 && centre[0].is_number() && centre[1].is_number()) {
    CollectMap& m = r.map;
    m.width = static_cast<int>(number_of(run.result, "width")), m.height = static_cast<int>(number_of(run.result, "height"));
    m.centre_x = centre[0].get<double>(), m.centre_y = centre[1].get<double>();
    m.reached_px = reached, m.area_px = number_of(area, "radius_px");
    for (const auto& c : validation.checks) {
      if (c.id == "radial_coverage" && c.status == model::CheckStatus::Failed && c.value.is_number()) m.needed_px = m.area_px - (c.value.get<double>() - reached);
    }
  }
  return r;
}

namespace {
constexpr const char* kLeftKey = "collect_left";  // workspace settings: folder names of collections not to offer again
}

std::vector<UnfinishedCollection> unfinished_collections(Engine& engine) {
  std::vector<UnfinishedCollection> out;
  const auto ws = engine.store().workspace();
  const Json left = ws.settings.is_object() ? ws.settings.value(kLeftKey, Json::array()) : Json::array();
  const auto datasets = engine.store().datasets();
  std::error_code ec;
  for (const auto& e : fs::directory_iterator(engine.store().root() / "recordings", ec)) {
    const std::string name = e.path().filename().string();
    UnfinishedCollection u;
    u.folder = e.path();
    // Named by start(): <time>_<kind>, and a number when there were two in one second.
    bool known = false;
    for (const auto k : {CollectKind::CameraIntrinsics, CollectKind::CameraImu, CollectKind::LidarImu}) {
      if (name.find(std::string("_") + to_string(k)) != std::string::npos) u.kind = k, known = true;
    }
    if (!known) continue;
    const std::string state = devices::capture_state(e.path());
    if (state.empty() || state == "unreadable" || devices::recording_in_progress(e.path())) continue;
    if (left.is_array() && std::find(left.begin(), left.end(), Json(name)) != left.end()) continue;
    if (std::any_of(datasets.begin(), datasets.end(), [&](const model::Dataset& d) { return fs::path(d.path).filename() == name; })) continue;
    u.cut_off = devices::needs_recovery(e.path());
    u.when = name.size() >= 15 ? name.substr(0, 4) + "-" + name.substr(4, 2) + "-" + name.substr(6, 2) + " " + name.substr(9, 2) + ":" + name.substr(11, 2) : name;
    out.push_back(std::move(u));
  }
  std::sort(out.begin(), out.end(), [](const auto& a, const auto& b) { return a.folder.filename() > b.folder.filename(); });
  return out;
}

Status leave_collection(Engine& engine, const fs::path& folder) {
  auto ws = engine.store().workspace();
  if (!ws.settings.is_object()) ws.settings = Json::object();
  Json& left = ws.settings[kLeftKey];
  if (!left.is_array()) left = Json::array();
  left.push_back(folder.filename().string());
  return engine.store().save_workspace(ws);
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
  const char* what = role == model::SensorRole::Imu ? " IMUs (" : role == model::SensorRole::Lidar ? " LiDARs (" : " cameras (";
  return make_error("collect.sensor", "This folder has " + std::to_string(n) + what + names +
                                          "), and this works with one. Use a folder of its own for each, or the Advanced view.");
}

Result<std::string> collect_sensor(Engine& engine, model::SensorRole role) {
  auto found = find_collect_sensor(engine, role);
  if (!found.ok() || !found.value().empty()) return found;
  auto s = engine.add_sensor(role == model::SensorRole::Imu ? "imu" : role == model::SensorRole::Lidar ? "lidar" : "camera", role);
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
  if (uses_lidar(kind)) {  // the ROS 2 listener has no point clouds yet
    return make_error("collect.source", "LiDAR from live sensors is not available yet. Choose a recording in Settings.");
  }
  devices::ros2::Options o;
  o.camera_topic = source.camera_topic;
  if (uses_imu(kind)) o.imu_topic = source.imu_topic;
  o.domain_id = source.domain_id, o.localhost_only = source.localhost_only;
  if (o.camera_topic.empty() || (uses_imu(kind) && o.imu_topic.empty())) {
    return make_error("collect.source", "Choose the topics in Settings.");
  }
  return devices::open_hardware("ros2", devices::ros2::to_selector(o), devices::read_hardware_policy());
}

Result<std::unique_ptr<devices::Device>> direct_camera_source(const std::string& serial, CollectKind kind) {
  if (uses_imu(kind) || uses_lidar(kind)) {
    return make_error("collect.source", "Only the camera can be read directly so far, so only the camera calibration can be collected this way.");
  }
  return devices::open_hardware("pylon", serial, devices::read_hardware_policy());
}

Result<std::unique_ptr<devices::Device>> replay_source(const fs::path& dataset, CollectKind kind) {
  auto ds = inspect_dataset(dataset);
  if (!ds.ok()) return ds.error();
  devices::ReplayOptions ro;
  ro.speed = 1;
  ro.recorded_stamps = true;
  const auto take = [&](const char* of) {
    for (const auto& s : ds.value().streams) {
      if (s.kind == of) return ro.streams.push_back(s.name), true;
    }
    return false;
  };
  if (uses_camera(kind) && !take("images")) return make_error("collect.source", "The recording has no pictures.");
  if (uses_lidar(kind) && !take("lidar")) return make_error("collect.source", "The recording has no LiDAR scans.");
  if (uses_imu(kind) && !take("imu")) return make_error("collect.source", "The recording has no IMU data.");
  return devices::make_replay_device(dataset, "auto", ro);
}

// ---------------------------------------------------------------- Collector

struct Collector::Impl final : RecordObserver {
  Engine& engine;
  std::unique_ptr<devices::Device> device;
  CollectRequest req;
  std::unique_ptr<CaptureSession> camera;        // intrinsics
  std::unique_ptr<CameraImuCaptureSession> rig;  // camera-IMU
  std::unique_ptr<LidarImuCaptureSession> scans;  // LiDAR-IMU
  std::string camera_stream, imu_stream, lidar_stream, stated_format;

  std::atomic<bool> stop_requested{false}, abandon{false}, recording_done{false};
  std::thread controller, analyser;

  mutable std::mutex mu;  // everything below
  std::condition_variable cv;
  CollectStatus st;
  CollectPreview shown;
  std::optional<devices::ImageSample> newest;
  // camera-IMU: the picture after the one that is looked at. The run counts the turning between two neighbours.
  std::optional<devices::ImageSample> follower;
  bool wants_follower = false;
  std::optional<devices::CloudSample> newest_cloud;
  std::deque<std::int64_t> scan_queue;  // times of the scans not analysed yet
  std::deque<devices::ImuSample> imu_queue;
  std::vector<devices::Stamp> picture_stamps;  // camera-IMU: of every picture, also those nobody looks at
  std::chrono::steady_clock::time_point began;
  std::int64_t image_first = 0, image_last = 0, imu_first = 0, imu_last = 0, lidar_first = 0, lidar_last = 0;
  std::chrono::steady_clock::time_point image_at, imu_at, lidar_at;  // when the newest one arrived
  std::optional<std::int64_t> imu_device_last;
  data::StampGaps picture_gaps, scan_gaps;  // under mu
  std::size_t imu_device_stamps = 0, imu_device_stuck = 0;
  std::string analysis_error;
  bool looked_enough = false;  // ENOUGH was shown while collecting
  std::size_t adopted_width = 0, adopted_height = 0;  // image size of the Active intrinsics (camera-IMU)

  // Analysis thread only.
  std::optional<CaptureFrame> last_with_board;
  IntrinsicsLimits limits;
  TrialFit trial;
  bool said_enough = false;
  ClockWatch clocks;
  std::future<TrialFit> trial_run;
  std::size_t trial_of = 0;  // number of pictures it was started with
  Json trial_board;          // the board as it was then
  bool trial_stale = false;  // it changed since the running one was started
  bool awaited = false;      // the newest pictures are enough, once they are in the fit
  std::chrono::steady_clock::time_point trial_next;

  // Keeps a trial calibration of the pictures taken so far up to date, one at a time and at most half of the time; without
  // the pauses while ENOUGH waits for it.
  void update_trial() {
    const auto now = std::chrono::steady_clock::now();
    if (camera->resolved_target() != trial_board) {  // the corners are others now
      trial_board = camera->resolved_target();
      trial = {}, trial_of = 0;
      trial_stale = trial_run.valid();
    }
    if (trial_run.valid()) {
      if (trial_run.wait_for(std::chrono::seconds(0)) != std::future_status::ready) return;
      auto done = trial_run.get();
      if (!std::exchange(trial_stale, false)) trial = std::move(done);
      trial_next = awaited ? now : now + (now - trial_next);  // as long a pause as it took, unless ENOUGH waits for it
    }
    const std::size_t n = camera->accepted().size();
    if (n < 8 || n == trial_of || now < trial_next) return;
    trial_of = n;
    trial_next = now;
    // The fast way (KI-16), up to the error ENOUGH allows here. The check after Stop solves its own, in full.
    trial_run = std::async(std::launch::async, camera->trial_job(limits.rms_px * kLiveMargin.rms));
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
  void image(const devices::ImageSample& s) override {
    if (s.stream != camera_stream) return;
    {
      std::lock_guard<std::mutex> lock(mu);
      if (++st.camera_frames == 1) image_first = s.stamp.host_ns;
      image_last = s.stamp.host_ns;
      image_at = std::chrono::steady_clock::now();
      picture_gaps.add(s.stamp.device_ns);
      if (rig) picture_stamps.push_back(s.stamp);
      if (std::exchange(wants_follower, false)) follower = s;
      newest = s;  // an older frame nobody looked at yet is skipped
    }
    cv.notify_all();
  }
  void imu(const devices::ImuSample& s) override {
    if (s.stream != imu_stream || !uses_imu(req.kind)) return;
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
  void cloud(const devices::CloudSample& s) override {
    if (s.stream != lidar_stream || !scans) return;
    {
      std::lock_guard<std::mutex> lock(mu);
      if (++st.lidar_scans == 1) lidar_first = s.stamp.host_ns;
      lidar_last = s.stamp.host_ns;
      lidar_at = std::chrono::steady_clock::now();
      scan_gaps.add(s.stamp.device_ns);
      scan_queue.push_back(s.stamp.host_ns);
      newest_cloud = s;  // an older scan nobody looked at yet is not drawn
    }
    cv.notify_all();
  }
  void lost(const std::string& stream, std::size_t total) override {
    std::lock_guard<std::mutex> lock(mu);
    if (stream == camera_stream) st.camera_lost = total;
    if (stream == imu_stream) st.imu_lost = total;
  }

  // ---- analysis thread
  bool held_still(const CaptureFrame& f) {
    const auto before = std::exchange(last_with_board, f);
    if (req.max_board_speed <= 0) return true;
    return before && CaptureSession::held_still(*before, f, req.max_board_speed, camera->width());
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
    p.detected = f.detected, p.taken = taken, p.board = f.board;
    std::lock_guard<std::mutex> lock(mu);
    p.serial = shown.serial + 1;
    shown = std::move(p);
  }

  // The scan from above: LiDAR x to the right, y up, out to where most of it lies. Only for the eye: the check uses
  // the scan times, and the run whether the odometry follows the scans.
  void show_cloud(const devices::CloudSample& c) {
    constexpr int kSide = 480;
    std::vector<float> reach;
    for (const auto& p : c.points) {
      const float r = std::hypot(p[0], p[1]);
      if (std::isfinite(r) && r >= 1.0f && r <= 60.0f) reach.push_back(r);
    }
    double far = 10;
    if (!reach.empty()) {
      auto mid = reach.begin() + static_cast<std::ptrdiff_t>(reach.size() * 9 / 10);
      std::nth_element(reach.begin(), mid, reach.end());
      far = std::clamp(5.0 * std::ceil(*mid / 5.0), 5.0, 60.0);
    }
    CollectPreview p;
    p.width = p.height = kSide;
    p.gray.assign(static_cast<std::size_t>(kSide) * kSide, 24);
    const double k = 0.48 * kSide / far;
    for (const auto& q : c.points) {
      const float r = std::hypot(q[0], q[1]);
      if (!std::isfinite(r) || r < 1.0f || r > 60.0f) continue;
      const int x = static_cast<int>(kSide / 2 + k * q[0]), y = static_cast<int>(kSide / 2 - k * q[1]);
      if (x >= 0 && y >= 0 && x < kSide && y < kSide) p.gray[static_cast<std::size_t>(y) * kSide + x] = 235;
    }
    for (int d = -6; d <= 6; ++d) {  // where the LiDAR is
      p.gray[static_cast<std::size_t>(kSide / 2) * kSide + kSide / 2 + d] = 140;
      p.gray[static_cast<std::size_t>(kSide / 2 + d) * kSide + kSide / 2] = 140;
    }
    std::lock_guard<std::mutex> lock(mu);
    p.serial = shown.serial + 1;
    shown = std::move(p);
  }

  void show_live(CollectVerdict v) {  // under mu
    if (st.state != CollectState::Recording) return;
    looked_enough = looked_enough || v.enough;
    st.verdict = std::move(v);
  }
  // The verdict on the whole recording, for every kind: it decides, and when it takes back what was said, it says so first.
  void decide(CollectVerdict v, const std::string& dataset) {
    std::lock_guard<std::mutex> lock(mu);
    if (looked_enough && !v.enough) {
      v.notes.insert(v.notes.begin(), "While collecting it looked like enough; the check of the whole recording says it is not yet.");
    }
    st.verdict = std::move(v);
    st.dataset_id = dataset;
    st.check_progress = 1;
    st.state = CollectState::Ready;
  }

  void analyse_scans() {
    for (;;) {
      std::optional<devices::CloudSample> c;
      std::deque<std::int64_t> times;
      std::deque<devices::ImuSample> samples;
      {
        std::unique_lock<std::mutex> lock(mu);
        cv.wait(lock, [&] { return newest_cloud || recording_done || abandon; });
        if (abandon || (!newest_cloud && recording_done)) return;
        c.swap(newest_cloud);
        times.swap(scan_queue);
        samples.swap(imu_queue);
      }
      for (const auto& x : samples) scans->push_gyro(x.stamp.host_ns, x.gyro);
      for (const auto t : times) scans->push_scan(t);
      CollectVerdict v = judge_lidar_imu(scans->status());
      show_cloud(*c);
      std::lock_guard<std::mutex> lock(mu);
      ++st.analysed;
      show_live(std::move(v));
    }
  }

  void analyse() {
    if (scans) return analyse_scans();
    bool second = false;  // of two neighbours
    std::optional<std::int64_t> counted_at;  // by the pictures' time, not the clock on the wall: the same for a recording played fast or slow
    for (;;) {
      std::optional<devices::ImageSample> s;
      std::deque<devices::ImuSample> samples;
      std::vector<devices::Stamp> stamps;
      std::size_t arrived = 0;
      std::vector<std::string> timed;
      double interval = 0;
      {
        std::unique_lock<std::mutex> lock(mu);
        auto& due = second ? follower : newest;
        cv.wait(lock, [&] { return due || recording_done || abandon; });
        if (abandon || (!due && recording_done)) return;
        s.swap(due);
        if (second && newest && newest->stamp.host_ns == s->stamp.host_ns) newest.reset();  // nothing came since
        second = rig && !second;
        wants_follower = second;
        arrived = st.camera_frames;
        samples.swap(imu_queue);
        stamps.swap(picture_stamps);
        if (st.camera_frames > 1) interval = static_cast<double>(image_last - image_first) * 1e-9 / static_cast<double>(st.camera_frames - 1);
      }
      Result<CaptureFrame> f = make_error("collect", "no frame");
      bool taken = false, too_fast = false, like_another = false, too_similar = false;
      BoardLately lately;
      std::optional<double> room_deg, away_m;
      bool too_near = false;
      CollectVerdict v;
      if (rig) {
        for (const auto& x : samples) rig->push_imu(x);
        for (const auto& x : stamps) rig->frame_arrived(x);
        rig->set_frame_interval(interval);
        rig->set_frames_arrived(arrived);
        f = rig->push_frame(*s, stated_format);
        double seconds = 0;
        {
          std::lock_guard<std::mutex> lock(mu);
          seconds = static_cast<double>(image_last - image_first) * 1e-9;
        }
        const std::int64_t now = s->stamp.host_ns;
        const bool again = !counted_at || now - *counted_at >= 1'000'000'000;
        if (again) counted_at = now;
        const auto now_measured = rig->status(again);
        lately = now_measured.board, room_deg = now_measured.room_deg, away_m = now_measured.away_m, too_near = now_measured.too_near;
        v = judge_camera_imu(now_measured, seconds, said_enough);
        clocks.watch(now_measured, said_enough, v);
        timed = timed_lines(now_measured);
      } else {
        f = camera->push(*s, stated_format);
        lately = camera->board_lately();
        if (f.ok() && f.value().detected) {
          const bool still = held_still(f.value());
          if (f.value().novelty > CaptureOptions{}.min_novelty) {
            too_fast = !still;
            if (still && camera->accept(f.value().index).ok()) taken = true;
          } else {
            like_another = still;
          }
        }
        update_trial();
        v = judge_intrinsics_live(camera->coverage(), camera->radial_reach(&trial), camera->radial_reach(&trial, true), trial, limits,
                                  camera->board_settled(), said_enough);
        awaited = !v.enough && judge_intrinsics(camera->coverage(), camera->radial_reach(&trial), trial, limits, kLiveMargin).enough;
        if (awaited) trial_next = std::min(trial_next, std::chrono::steady_clock::now());
        if (like_another) too_similar = ask_for_another_pose(v, f.value());
      }
      say_other_board(v, rig ? rig->camera() : *camera);
      if (!f.ok()) {
        std::lock_guard<std::mutex> lock(mu);
        analysis_error = f.error().message;
        return;
      }
      show(*s, f.value(), taken);
      std::lock_guard<std::mutex> lock(mu);
      ++st.analysed;
      st.with_target += f.value().detected ? 1 : 0;
      if (camera) st.taken = camera->accepted().size(), st.trial = trial.how;
      st.board = lately, st.room_deg = room_deg, st.away_m = away_m, st.too_near = too_near;
      st.moving_too_fast = too_fast;
      st.too_similar = too_similar;
      said_enough = v.enough;
      st.timed = std::move(timed);
      show_live(std::move(v));
    }
  }

  // ---- controller thread
  void fail(const std::string& why, bool kept = false) {
    std::error_code ec;
    if (kept && fs::equivalent(req.out_dir.parent_path(), engine.store().root() / "recordings", ec)) (void)leave_collection(engine, req.out_dir);  // said once
    std::lock_guard<std::mutex> lock(mu);
    st.state = CollectState::Failed;
    st.error = why;
    st.kept = kept;
  }

  // ---- RecordObserver, on the controller thread
  Status opened(const devices::Device& d) override {
    if (rig && d.identity().adapter == "ros2") rig->set_ros_stamps();
    if (d.identity().adapter == "pylon") {
      std::lock_guard<std::mutex> lock(mu);
      st.camera_settings = devices::camera_settings_lines(d.settings_snapshot());
    }
    for (const auto& s : d.streams()) {
      if (s.kind == "images" && camera_stream.empty()) camera_stream = s.name, stated_format = s.pixel_format;
      if (s.kind == "imu" && imu_stream.empty()) imu_stream = s.name;
      if (s.kind == "lidar" && lidar_stream.empty()) lidar_stream = s.name;
    }
    if (uses_camera(req.kind) && camera_stream.empty()) return make_error("collect.source", "The source has no camera.");
    if (uses_lidar(req.kind) && lidar_stream.empty()) return make_error("collect.source", "The source has no LiDAR.");
    if (uses_imu(req.kind) && imu_stream.empty()) return make_error("collect.source", "The source has no IMU.");
    if (stop_requested) return make_error("collect.source", "Stopped before the recording began.");
    return ok_status();
  }
  void recording() override {
    {
      std::lock_guard<std::mutex> lock(mu);
      st.state = CollectState::Recording;
      st.folder = req.out_dir;
      began = std::chrono::steady_clock::now();
    }
    analyser = std::thread([this] { analyse(); });
  }
  bool goes_on() override {
    watch_disk();
    std::lock_guard<std::mutex> lock(mu);
    return analysis_error.empty();
  }
  std::string ended() override {
    {
      std::lock_guard<std::mutex> lock(mu);
      recording_done = true;
      st.elapsed_s = std::chrono::duration<double>(std::chrono::steady_clock::now() - began).count();
      if (analysis_error.empty() && !abandon) st.state = CollectState::Checking;
    }
    cv.notify_all();
    analyser.join();
    std::lock_guard<std::mutex> lock(mu);
    if (!analysis_error.empty()) return analysis_error;  // also from a picture analysed after the recording ended
    return abandon ? "closed before the recording was checked" : "";
  }

  void run() {
    RecordRequest rr;
    rr.options.out_dir = req.out_dir;
    rr.options.min_free_bytes = req.min_free_bytes;
    rr.options.free_space = req.free_space;
    rr.max_duration_s = req.max_duration_s;
    const auto sum = record(*device, rr, &stop_requested, this);
    if (abandon) return;
    if (!analysis_error.empty()) {  // the analysis thread has ended
      std::size_t written = 0;
      if (sum.ok()) for (const auto& [name, c] : sum.value().streams) written += c.written;
      return fail(analysis_error, written > 0);
    }
    if (!sum.ok()) return fail(sum.error().message);
    {
      std::lock_guard<std::mutex> lock(mu);
      st.device_report = sum.value().device_report;
    }
    note_recording(sum.value());
    check(sum.value());
  }

  // Collector::judge: the recording is there; what stop() would have handed over is read from its manifest.
  void run_existing() {
    const std::string was = devices::capture_state(req.out_dir);
    if (was.empty() || was == "unreadable") return fail(req.out_dir.string() + " is not a recording made by mscal.");
    if (devices::recording_in_progress(req.out_dir)) return fail("This recording is still being made.");
    const bool repair = devices::needs_recovery(req.out_dir);
    auto files = repair ? devices::recover_recording(req.out_dir) : devices::check_recording(req.out_dir);
    if (abandon) return;
    if (!files.ok()) return fail(files.error().message, true);
    devices::RecordSummary sum;
    sum.out_dir = req.out_dir;
    sum.state = files.value().state;
    auto text = read_file(req.out_dir / "capture.json");
    const Json man = text.ok() ? Json::parse(text.value(), nullptr, false) : Json();
    if (man.is_object() && man.contains("stop_reason") && man["stop_reason"].is_string()) sum.stop_reason = man["stop_reason"];
    for (const auto& [name, s] : files.value().streams) {
      if (s.kind == "images" && camera_stream.empty()) camera_stream = name;
      if (s.kind == "imu" && imu_stream.empty()) imu_stream = name;
      if (s.kind == "lidar" && lidar_stream.empty()) lidar_stream = name;
      devices::StreamCounts c;
      c.written = c.received = s.rows;
      for (const auto& m : man.is_object() ? man.value("streams", Json::array()) : Json::array()) {
        const auto count = [&](const char* key) { return m.contains(key) && m[key].is_number_unsigned() ? m[key].get<std::size_t>() : std::size_t{0}; };
        if (!m.is_object() || m.value("name", Json()) != name) continue;
        c.received = std::max(c.received, count("received"));
        c.dropped_queue = count("dropped_queue"), c.dropped_time = count("dropped_time");
        std::lock_guard<std::mutex> lock(mu);
        const auto lost = [&] {  // before mscal.capture/5 the stamps were kept but not counted
          const bool counted = m.contains("missing_by_stamps");
          return std::max(count("lost_transport"), counted ? count("missing_by_stamps") : missing_in_file(name, c));
        };
        if (name == camera_stream) st.camera_lost = lost(), st.camera_frames = c.received;
        if (name == imu_stream) st.imu_lost = count("lost_transport"), st.imu_samples = c.received;
        if (name == lidar_stream) st.lidar_lost = lost(), st.lidar_scans = c.received;
      }
      sum.streams[name] = c;
    }
    if (uses_imu(req.kind)) count_stuck_stamps();
    if (repair) note_repair(man);
    note_recording(sum);
    check(sum);
  }

  // Recovering rewrote files of the user's: said, with what it took out of them.
  void note_repair(const Json& man) {
    std::size_t n = 0;
    const Json rec = man.is_object() ? man.value("recovered", Json::object()) : Json::object();
    const Json streams = rec.value("streams", Json::object());  // named: items() of a temporary would dangle
    for (const auto& [name, s] : streams.items()) {
      for (const auto& [key, v] : s.items()) {
        if (key.rfind("rows_dropped_", 0) == 0 && v.is_number_unsigned()) n += v.get<std::size_t>();
      }
    }
    std::lock_guard<std::mutex> lock(mu);
    st.warnings.push_back("The files of this recording were repaired: " +
                          (n == 0 ? std::string("nothing had to be removed.")
                                  : std::to_string(n) + (n == 1 ? " incomplete entry was removed." : " incomplete entries were removed.")));
  }

  // The device's own stamps of what was written; nothing for a row without one.
  std::vector<std::optional<std::int64_t>> device_stamps(const std::string& stream) const {
    std::vector<std::optional<std::int64_t>> out;
    auto text = read_file(req.out_dir / "mav0" / stream / "device_stamps.csv");
    if (!text.ok()) return out;
    std::istringstream in(text.value());
    std::string line;
    while (std::getline(in, line)) {
      const auto a = line.find(','), b = a == std::string::npos ? a : line.find(',', a + 1);
      if (line.empty() || line[0] == '#' || b == std::string::npos) continue;
      out.push_back(b == a + 1 ? std::optional<std::int64_t>() : std::atoll(line.c_str() + a + 1));
    }
    return out;
  }

  // As the recorder counts them, less what mscal itself did not write.
  std::size_t missing_in_file(const std::string& stream, const devices::StreamCounts& c) const {
    data::StampGaps gaps;
    for (const auto& t : device_stamps(stream)) gaps.add(t);
    const auto m = gaps.count();
    const std::size_t ours = c.dropped_queue + c.dropped_time;
    return m && m->missing > ours ? m->missing - ours : 0;
  }

  void count_stuck_stamps() {  // as imu() does while it records
    const auto stamps = device_stamps(imu_stream);
    std::lock_guard<std::mutex> lock(mu);
    for (const auto& stamp : stamps) {
      if (!stamp) continue;
      const std::int64_t t = *stamp;
      ++imu_device_stamps;
      if (imu_device_last && t <= *imu_device_last) ++imu_device_stuck;
      imu_device_last = t;
    }
  }

  // How long the disk lasts at the pace it has filled up so far.
  void watch_disk() {
    const auto now = std::chrono::steady_clock::now();
    if (now < disk_next) return;
    disk_next = now + std::chrono::seconds(1);
    std::error_code ec;
    std::uint64_t free = 0;
    if (req.free_space) free = req.free_space(req.out_dir);
    else if (const auto space = fs::space(req.out_dir, ec); ec) return;
    else free = space.available;
    if (!disk_first) disk_first = {now, free};
    const double t = std::chrono::duration<double>(now - disk_first->first).count();
    const double used = static_cast<double>(disk_first->second) - static_cast<double>(free);
    const double left = static_cast<double>(free) - static_cast<double>(req.min_free_bytes);
    std::lock_guard<std::mutex> lock(mu);
    st.disk_left_s = t >= 3 && used > 0 ? std::max(0.0, left) * t / used : -1;
  }
  std::chrono::steady_clock::time_point disk_next;  // controller thread only
  std::optional<std::pair<std::chrono::steady_clock::time_point, std::uint64_t>> disk_first;

  void note_recording(const devices::RecordSummary& sum) {
    std::lock_guard<std::mutex> lock(mu);
    if (sum.state == "interrupted") st.warnings.push_back("The recording was cut off. What was complete until then is used.");
    if (sum.state == "stopped") st.warnings.push_back("The recording stopped early: " + sum.stop_reason);
    for (const auto& [name, c] : sum.streams) {
      const std::size_t n = c.dropped_queue + c.dropped_time;
      if (n == 0) continue;
      st.warnings.push_back(std::to_string(n) + " of " + std::to_string(c.received) +
                            (name == imu_stream ? " IMU samples" : name == lidar_stream ? " scans" : " pictures") +
                            " could not be written in time and are missing from the recording." +
                            (uses_imu(req.kind) ? "" : " That does no harm if the result passes."));
    }
  }

  // What the files say about missing data (engine/timing.hpp), in plain words. Camera-IMU only: each picture of the
  // intrinsics counts for itself, so a gap between two does no harm.
  void note_timing(const std::string& id) {
    const auto t = dataset_timing(engine, id);
    if (!t.ok()) return;
    std::vector<std::string> w;
    const StreamTiming* cam = nullptr;
    const StreamTiming* imu = nullptr;
    const std::string main = uses_lidar(req.kind) ? lidar_stream : camera_stream;  // what the IMU is matched with
    const std::string things = uses_lidar(req.kind) ? "scans" : "pictures";
    for (const auto& s : t.value().streams) {
      if (s.stream == main) cam = &s;
      if (s.stream == imu_stream) imu = &s;
    }
    if (cam && cam->gaps > 0) {
      w.push_back("The " + things + " have " + std::to_string(cam->gaps) + (cam->gaps == 1 ? " gap" : " gaps") +
                  fmt(", the longest %.2f s: that part is missing.", cam->largest_interval_s));
    }
    // Not `gaps` for the IMU: receive times come in bursts, and a late sample is not a missing one.
    if (imu && !imu->loss_note.empty()) w.push_back("IMU data is missing: " + imu->loss_note + ".");
    if (cam && imu) {  // silent at an end: no gap between two samples
      const double late = static_cast<double>(imu->first_ns - cam->first_ns) * 1e-9, early = static_cast<double>(cam->last_ns - imu->last_ns) * 1e-9;
      if (std::abs(late) > 1) w.push_back((late > 0 ? std::string("The IMU data") : "The " + things) + fmt(" began %.1f s later than the rest.", std::abs(late)));
      if (std::abs(early) > 1) w.push_back((early > 0 ? std::string("The IMU data") : "The " + things) + fmt(" ended %.1f s before the rest.", std::abs(early)));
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

  // LiDAR-IMU: the recording as it is on the disk decides, as for the others.
  void check_scans(const devices::RecordSummary& sum) {
    const auto written = [&](const std::string& s) {
      const auto it = sum.streams.find(s);
      return it == sum.streams.end() ? std::size_t{0} : it->second.written;
    };
    if (written(lidar_stream) == 0) return fail(st.lidar_scans == 0 ? "No scans arrived from the LiDAR." : "No scan could be written to the disk.");
    if (written(imu_stream) < 10) return fail("No data arrived from the IMU.");
    DatasetImport imp;
    imp.path = req.out_dir;
    imp.reader = "euroc_asl";
    imp.name = req.out_dir.filename().string();
    imp.bindings[lidar_stream] = req.lidar_sensor;
    imp.bindings[imu_stream] = req.imu_sensor;
    std::string id;
    for (const auto& d : engine.store().datasets()) {  // judge(): it may be in the workspace already
      const auto bound = [&](const std::string& stream, const std::string& sensor) {
        return std::any_of(d.streams.begin(), d.streams.end(), [&](const auto& b) { return b.stream == stream && b.sensor_id == sensor; });
      };
      if (d.path == req.out_dir.string() && bound(lidar_stream, req.lidar_sensor) && bound(imu_stream, req.imu_sensor)) id = d.id;
    }
    if (id.empty()) {
      auto d = engine.import_dataset(imp);
      if (!d.ok()) return fail(d.error().message);
      id = d.value().id;
    }
    note_timing(id);
    if (abandon) return;
    auto s = LidarImuCaptureSession::open(engine, id, lidar_stream, imu_stream);
    if (!s.ok()) return fail(s.error().message);
    CollectVerdict v = judge_lidar_imu(s.value()->status(s.value()->scan_count() - 1));
    settings = Json::object();  // the kind's defaults, as a new task in the Advanced view
    decide(std::move(v), id);
  }

  // The recording as it is on the disk decides.
  void check(const devices::RecordSummary& sum) {
    if (uses_lidar(req.kind)) return check_scans(sum);
    const auto written = [&](const std::string& s) {
      const auto it = sum.streams.find(s);
      return it == sum.streams.end() ? std::size_t{0} : it->second.written;
    };
    if (written(camera_stream) == 0) {
      return fail(st.camera_frames == 0 ? "No pictures arrived from the camera." : "No picture could be written to the disk.");
    }
    if (rig && written(imu_stream) < 10) return fail("No data arrived from the IMU.");
    DatasetImport imp;
    imp.path = req.out_dir;
    imp.reader = "euroc_asl";
    imp.name = req.out_dir.filename().string();
    imp.bindings[camera_stream] = req.camera_sensor;
    if (rig) imp.bindings[imu_stream] = req.imu_sensor;
    std::string id;
    for (const auto& d : engine.store().datasets()) {  // judge(): it may be in the workspace already
      const auto bound = [&](const std::string& stream, const std::string& sensor) {
        return std::any_of(d.streams.begin(), d.streams.end(), [&](const auto& b) { return b.stream == stream && b.sensor_id == sensor; });
      };
      if (d.path == req.out_dir.string() && bound(camera_stream, req.camera_sensor) && (!rig || bound(imu_stream, req.imu_sensor))) id = d.id;
    }
    if (id.empty()) {
      auto d = engine.import_dataset(imp);
      if (!d.ok()) return fail(d.error().message);
      id = d.value().id;
    }
    if (rig) note_timing(id);
    CollectVerdict v;
    // The sessions below are given the board as the user stated it, not as the live view guessed its print from one
    // picture: they decide it from a sample of the recording, as every run does, and the task keeps their answer.
    if (rig) {
      auto s = CameraImuCaptureSession::open(engine, id, camera_stream, imu_stream, req.target);
      if (!s.ok()) return fail(s.error().message);
      const std::size_t n = s.value()->frame_count();
      const auto used = neighbouring_pairs(n, n / kFirstLookFrames);
      std::vector<std::size_t> all(n), rest;
      std::iota(all.begin(), all.end(), std::size_t{0});
      std::set_difference(all.begin(), all.end(), used.begin(), used.end(), std::back_inserter(rest));
      std::optional<Error> wrong;
      const auto look = [&](const std::vector<std::size_t>& at, std::size_t before) {
        const auto report = progress_of(n);
        if (auto p = s.value()->camera().preload(at, [&](std::size_t done) { return report(before + done); }); !p.ok()) return wrong = p.error(), false;
        for (std::size_t i : at) {
          if (abandon) return false;
          if (auto f = s.value()->frame(i); !f.ok()) return wrong = f.error(), false;
        }
        return true;
      };
      bool looked = look(used, 0);
      if (looked) {
        if (s.value()->status().others_can_decide()) looked = look(rest, used.size());
      }
      if (wrong) return fail(wrong->message);
      if (!looked || abandon) return;
      const auto first = s.value()->frame(0), last = s.value()->frame(n - 1);
      if (!last.ok()) return fail(last.error().message);
      const auto measured = s.value()->status();
      {
        std::lock_guard<std::mutex> lock(mu);
        st.timed = timed_lines(measured);
      }
      v = judge_camera_imu(measured, static_cast<double>(last.value().timestamp_ns - first.value().timestamp_ns) * 1e-9 * (1 + 1.0 / static_cast<double>(std::max<std::size_t>(1, n))));
      say_other_board(v, s.value()->camera());
      settings = s.value()->task_settings();
    } else {
      auto s = CaptureSession::open(engine, id, camera_stream, req.target);
      if (!s.ok()) return fail(s.error().message);
      ChooseRule rule;
      rule.max_board_speed = req.max_board_speed;
      const Status chosen = s.value()->choose(rule, [this, share = ChooseProgress()](std::size_t done, std::size_t total) mutable {
        std::lock_guard<std::mutex> lock(mu);
        st.check_progress = share.at(done, total);
        return !abandon;
      });
      if (abandon) return;
      if (!chosen.ok()) return fail(chosen.error().message);
      settings = s.value()->task_settings();
      if (s.value()->accepted().empty()) {  // a task without pictures would let the run pick any
        if (const auto other = s.value()->other_board()) return fail(sentence(*other), true);
        bool seen = false;
        for (const auto& f : settings["selection"]["frames"]) seen = seen || f["status"] != "no_board";
        return fail(seen ? "The board was never held still, so there is no sharp picture to use. Hold it still for a moment at each place."
                         : "The board was not found in any picture. Check the board in Settings.", true);
      }
      const TrialFit fit = s.value()->trial_job()();  // in full: this one decides
      v = judge_intrinsics(s.value()->coverage(), s.value()->radial_reach(&fit), fit, limits);
      say_other_board(v, *s.value());
      std::lock_guard<std::mutex> lock(mu);
      st.taken = s.value()->accepted().size();
      st.trial = fit.how;
    }
    decide(std::move(v), id);
  }
  Json settings = Json::object();  // of the task; set before state Ready

  // Both under mu. The source's count is not known to hold every loss (KI-54).
  static std::size_t lost_in_all(std::size_t as_counted, const data::StampGaps& gaps) {
    const auto m = gaps.count();
    return m ? std::max(as_counted, m->missing) : as_counted;
  }
  CollectStatus::Losing losing_pictures() const {
    const auto all = picture_gaps.count();
    if (st.state != CollectState::Recording || !all) return {};
    const auto lately = picture_gaps.count(static_cast<std::size_t>(std::ceil(kLosingWithinS * 1e9 / static_cast<double>(all->period_ns))));
    if (lately->gaps < kLosingGaps || lately->ratio() < kLosingRatio) return {};
    return {lately->missing, lately->of};
  }

  std::vector<std::string> data_warnings() const {  // under mu
    std::vector<std::string> w;
    if (imu_device_stamps > 50 && imu_device_stuck * 2 > imu_device_stamps) {
      w.push_back(std::string("The IMU's own timestamps stand still, so the time its data arrived is used. The time offset between ") +
                  (uses_lidar(req.kind) ? "LiDAR" : "camera") + " and IMU will be inexact. A GNSS-timed IMU does this until it has satellite time.");
    }
    const auto missing = [&](std::size_t lost, std::size_t got, const char* what, const char* from) {
      if (lost == 0) return;
      w.push_back(std::to_string(lost) + " of " + std::to_string(lost + got) + " " + what + " were lost between the " + from + " and mscal (" +
                  fmt("%.1f %%", 100.0 * static_cast<double>(lost) / static_cast<double>(lost + got)) + "): that part is missing.");
    };
    if (const auto now = losing_pictures(); now.missing > 0) {
      w.push_back("Pictures are being lost between the camera and mscal: " + std::to_string(now.missing) + " of the last " + std::to_string(now.of) + ".");
    } else {
      missing(lost_in_all(st.camera_lost, picture_gaps), st.camera_frames, "pictures", "camera");
    }
    missing(lost_in_all(st.lidar_lost, scan_gaps), st.lidar_scans, "scans", "LiDAR");
    missing(st.imu_lost, st.imu_samples, "IMU samples", "driver");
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
      silent(st.lidar_scans, lidar_at, "No LiDAR scan has arrived");
      const double t = std::chrono::duration<double>(std::chrono::steady_clock::now() - began).count();
      if (t > 3 && uses_camera(req.kind) && st.camera_frames == 0) w.push_back("No pictures from the camera yet.");
      if (t > 3 && uses_lidar(req.kind) && st.lidar_scans == 0) w.push_back("No scans from the LiDAR yet.");
      if (t > 3 && uses_imu(req.kind) && st.imu_samples == 0) w.push_back("No data from the IMU yet.");
    }
    if (st.state == CollectState::Recording && st.disk_left_s >= 0 && st.disk_left_s < kDiskWarningSeconds) {
      w.push_back(fmt("The disk is almost full: the recording ends by itself in about %.0f s.", st.disk_left_s));
    }
    if (st.state == CollectState::Recording && uses_camera(req.kind) && 20 * st.with_target < st.analysed && st.analysed >= 30 && st.verdict.ask.ask != Ask::OtherBoard) {
      w.push_back((st.with_target == 0 ? std::string("The board is not recognised in any picture.") : "The board is recognised in only " + std::to_string(st.with_target) + " of " + std::to_string(st.analysed) + " pictures.") +
                  " If it is fully in view, check the board in Settings.");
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
  return make(engine, std::move(device), std::move(req));
}

Result<std::unique_ptr<Collector>> Collector::judge(Engine& engine, CollectRequest req) {
  std::error_code ec;
  req.out_dir = fs::canonical(req.out_dir, ec);
  if (ec || !fs::is_directory(req.out_dir)) return make_error("collect.input", "there is no such recording folder");
  return make(engine, nullptr, std::move(req));
}

Result<std::unique_ptr<Collector>> Collector::make(Engine& engine, std::unique_ptr<devices::Device> device, CollectRequest req) {
  if (uses_camera(req.kind)) {
    auto cam = engine.find_sensor(req.camera_sensor);
    if (!cam.ok()) return cam.error();
    req.camera_sensor = cam.value().id;
  }
  if (uses_imu(req.kind)) {
    auto imu = engine.find_sensor(req.imu_sensor);
    if (!imu.ok()) return imu.error();
    req.imu_sensor = imu.value().id;
  }
  if (uses_lidar(req.kind)) {
    auto lidar = engine.find_sensor(req.lidar_sensor);
    if (!lidar.ok()) return lidar.error();
    req.lidar_sensor = lidar.value().id;
  }
  if (req.out_dir.empty()) {
    const fs::path base = engine.store().root() / "recordings" / (local_time_name() + "_" + to_string(req.kind));
    req.out_dir = base;
    std::error_code ec;
    for (int i = 2; fs::exists(req.out_dir, ec); ++i) req.out_dir = base.string() + "_" + std::to_string(i);
  }
  auto impl = std::make_unique<Impl>(engine, std::move(device), std::move(req));
  if (impl->req.kind == CollectKind::LidarImu) {
    auto s = LidarImuCaptureSession::live(engine);
    if (!s.ok()) return s.error();
    impl->scans = std::move(s).value();
    impl->st.verdict = judge_lidar_imu(impl->scans->status());
  } else if (impl->req.kind == CollectKind::CameraImu) {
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
  if (p->device) {
    impl->controller = std::thread([p] { p->run(); });
  } else {
    p->st.state = CollectState::Checking;
    p->st.folder = p->req.out_dir;
    impl->controller = std::thread([p] { p->run_existing(); });
  }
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
  s.lidar_hz = hz(s.lidar_scans, impl_->lidar_first, impl_->lidar_last);
  s.camera_lost = Impl::lost_in_all(s.camera_lost, impl_->picture_gaps), s.lidar_lost = Impl::lost_in_all(s.lidar_lost, impl_->scan_gaps);
  s.losing = impl_->losing_pictures();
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
  switch (impl_->req.kind) {
    case CollectKind::CameraIntrinsics: t.sensors = {impl_->req.camera_sensor}; break;
    case CollectKind::CameraImu: t.sensors = {impl_->req.camera_sensor, impl_->req.imu_sensor}; break;
    case CollectKind::LidarImu: t.sensors = {impl_->req.lidar_sensor, impl_->req.imu_sensor}; break;
  }
  t.dataset_ids = {impl_->st.dataset_id};
  t.settings = impl_->settings;
  return t;
}

const CollectRequest& Collector::request() const { return impl_->req; }

}  // namespace mscal::engine
